// InputController (Plan 30, docs/plans/30_input_controller.md): a USB HID input
// device whose inputs, processing and USB identity come from a config stored
// in NVS and edited from the SimHub plugin over the CDC port.
//
//   USB / 1200 baud bootloader entry  firmware_libs/DiyUsb
//   COBS + CRC framing                firmware_libs/DiyFraming
//   sources -> processors -> outputs  firmware_libs/InputElements
//   this file                         boot order, safe mode, config apply,
//                                     protocol, 4 ms tick
//
// The one rule everything here serves: a config must never take USB away
// (Plan 30 §6). The board is often sealed inside a grip with no reachable BOOT
// button, so the CDC port (and with it the plugin and the 1200 baud flasher)
// has to come up no matter what the stored config says.

#include <Arduino.h>
#include <DiyFrameStream.h>
#include <DiyUsb.h>
#include <InputElements.h>
#include <Joystick_ESP32S2.h>

#include "Board.h"
#include "BootGuard.h"
#include "ConfigCodec.h"
#include "ConfigStore.h"
#include "DefaultConfig.h"
#include "Version.h"
#include "esp_mac.h"

namespace {

// ---- Timing ----------------------------------------------------------------------
constexpr uint32_t kTickMs = 4;                 // ~250 Hz HID reports, as the grip firmware
constexpr uint32_t kStreamDefaultMs = 40;       // 25 Hz live view
constexpr uint32_t kStreamMinMs = 20;
constexpr uint32_t kStreamMaxMs = 1000;
constexpr uint32_t kStreamKeepAliveMs = 5000;   // plugin resends START_STREAM within this
constexpr uint32_t kRestartDelayMs = 250;       // let the last reply leave before a restart
// CDC TX waiting/stall handling lives in DiyFraming::FrameStream::send.

constexpr size_t kMaxFrame = codec::kMaxFramePayload;

// ---- HID ---------------------------------------------------------------------------
// Fixed superset descriptor on every controller (Plan 30 §4): 128 buttons,
// 2 hats, 8 axes = X Y Z Rx Ry Rz (Generic Desktop) + Rudder Throttle
// (Simulation Controls) -- the first eight 16-bit axes Joystick_ESP32S2 can
// emit. Games bind by index, so this must not change with the config.
// Constructed at static init: the constructor registers the HID interface,
// which has to happen before USB.begin().
Joystick_ joystick(JOYSTICK_DEFAULT_REPORT_ID, JOYSTICK_TYPE_GAMEPAD, ie::kButtonCount, ie::kHatCount,
                   true, true, true,     // X, Y, Z
                   true, true, true,     // Rx, Ry, Rz
                   true, true,           // rudder, throttle
                   false, false, false); // accelerator, brake, steering

DiyFraming::FrameStreamWithBuffers<kMaxFrame> frame_link;

// ---- State -------------------------------------------------------------------------
// Everything sized in KB is static: the loop task has an 8 KB stack.
ie::ArduinoHal hal;
ie::Engine engine;
// Translated form of a config under validation. Engine::begin() copies it, so
// it is only scratch: a rejected config never reaches the running engine.
ie::Config candidate;
InputControllerConfig config;     // what get_config returns (not running in safe mode)
InputControllerConfig work;       // scratch for save_calibration / clear_config
InputControllerMessage rx_msg;
InputControllerMessage tx_msg;
uint8_t tx_frame[kMaxFrame];

InputControllerIdentity running_identity;  // what USB enumerated with this boot
InputControllerConfigSource config_source = INPUT_CONTROLLER_CONFIG_SOURCE_DEFAULT;
bool safe_mode = false;
InputControllerSafeModeReason safe_reason = INPUT_CONTROLLER_SAFE_MODE_NONE;
char safe_detail[128] = {};
uint32_t boot_count = 0;
bool boot_guard_cleared = false;

// Info-on-open bookkeeping (see loop()). Set by on_frame once anything valid
// arrives from the host after the current DTR edge.
bool host_frame_seen = false;

bool streaming = false;
uint32_t stream_interval_ms = kStreamDefaultMs;
uint32_t stream_keepalive_ms = 0;
uint32_t last_stream_ms = 0;
uint32_t tick_overruns = 0;

enum class PendingRestart { NONE, APP, BOOTLOADER };
PendingRestart pending_restart = PendingRestart::NONE;
uint32_t restart_at_ms = 0;

// ---- Sending -----------------------------------------------------------------------

bool send(const InputControllerMessage &msg) {
    // DTR only -- NOT `(bool)DiyUsb::cdc()`, which also needs RTS, and the
    // plugin never raises RTS on its own (see DiyUsb.h).
    if (!DiyUsb::host_connected()) return false;  // nobody listening
    size_t len = codec::encode_frame(msg, tx_frame, sizeof(tx_frame));
    if (len == 0) return false;
    return frame_link.send(tx_frame, len, pdMS_TO_TICKS(5));
}

void send_log(InputControllerLogLevel level, const char *fmt, ...) {
    tx_msg = InputControllerMessage_init_zero;
    tx_msg.which_payload = InputControllerMessage_log_tag;
    tx_msg.payload.log.level = level;
    va_list args;
    va_start(args, fmt);
    vsnprintf(tx_msg.payload.log.text, sizeof(tx_msg.payload.log.text), fmt, args);
    va_end(args);
    send(tx_msg);
}

void usb_serial(char *out, size_t cap) {
    // Same string the USB descriptor reports (DiyUsb, index 3): lowercase hex
    // of the eFuse MAC.
    uint8_t mac[6] = {};
    esp_efuse_mac_get_default(mac);
    snprintf(out, cap, "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void send_info() {
    tx_msg = InputControllerMessage_init_zero;
    tx_msg.which_payload = InputControllerMessage_info_tag;
    InputControllerInfo &info = tx_msg.payload.info;
    strncpy(info.firmware_version, VERSION, sizeof(info.firmware_version) - 1);
    strncpy(info.board, board::kBoardName, sizeof(info.board) - 1);
    usb_serial(info.serial, sizeof(info.serial));
    info.schema_version = INPUT_CONTROLLER_SCHEMA_CURRENT;
    info.safe_mode = safe_mode;
    info.safe_mode_reason = safe_reason;
    strncpy(info.safe_mode_detail, safe_detail, sizeof(info.safe_mode_detail) - 1);
    info.has_limits = true;
    InputControllerLimits &l = info.limits;
    l.max_i2c_buses = ie::kMaxI2cBuses;
    l.max_digital_pins = ie::kMaxDigitalPins;
    l.max_as5600 = ie::kMaxAs5600;
    l.max_shift_chains = ie::kMaxShiftChains;
    l.max_axis_procs = ie::kMaxAxisProcs;
    l.max_threshold_buttons = ie::kMaxThresholdButtons;
    l.max_button_maps = ie::kMaxButtonMaps;
    l.max_hat_maps = ie::kMaxHatMaps;
    l.button_count = ie::kButtonCount;
    l.hat_count = ie::kHatCount;
    l.axis_count = ie::kAxisCount;
    for (uint32_t pin = 0; pin < 64 && l.allowed_pins_count < sizeof(l.allowed_pins) / sizeof(l.allowed_pins[0]); pin++) {
        if (board::kPolicy.pin_allowed(pin)) l.allowed_pins[l.allowed_pins_count++] = pin;
    }
    l.pid_min = ie::kPidMin;
    l.pid_max = ie::kPidMax;
    l.product_name_max_len = ie::kProductNameMaxLen;
    info.has_active_identity = true;
    info.active_identity = running_identity;
    info.config_source = config_source;
    info.boot_count = boot_count;
    send(tx_msg);
}

void send_config() {
    tx_msg = InputControllerMessage_init_zero;
    tx_msg.which_payload = InputControllerMessage_config_tag;
    tx_msg.payload.config = config;
    send(tx_msg);
}

void send_result(ie::Error error, const char *field, const char *reason, bool reboot_pending = false) {
    tx_msg = InputControllerMessage_init_zero;
    tx_msg.which_payload = InputControllerMessage_apply_result_tag;
    InputControllerApplyResult &r = tx_msg.payload.apply_result;
    r.ok = (error == ie::Error::OK);
    r.error = (InputControllerApplyError)error;
    strncpy(r.field, field ? field : "", sizeof(r.field) - 1);
    strncpy(r.reason, reason ? reason : "", sizeof(r.reason) - 1);
    r.reboot_pending = reboot_pending;
    send(tx_msg);
}

void send_result(const ie::ValidationResult &v) { send_result(v.error, v.field, v.reason); }

void send_state() {
    tx_msg = InputControllerMessage_init_zero;
    tx_msg.which_payload = InputControllerMessage_state_tag;
    InputControllerState &s = tx_msg.payload.state;
    s.uptime_ms = millis();
    s.digital_raw = engine.digital_raw_mask();
    s.digital_stable = engine.digital_stable_mask();
    const ie::Config &c = engine.config();
    if (engine.running()) {
        s.as5600_count = c.as5600_count;
        for (size_t i = 0; i < c.as5600_count; i++) {
            const ie::As5600State &a = engine.as5600_state(i);
            s.as5600[i].raw_angle = a.raw_angle;
            s.as5600[i].read_ok = a.read_ok;
            s.as5600[i].agc = a.agc;
            s.as5600[i].status = a.status;
        }
        // Shift chains: both values are kept by every tick anyway (no extra
        // bus traffic), so unlike the AS5600 diagnostics nothing extra is read.
        s.shift_chain_bits_count = c.shift_chain_count;
        s.shift_chain_raw_count = c.shift_chain_count;
        for (size_t i = 0; i < c.shift_chain_count; i++) {
            const ie::ShiftChainState &sc = engine.shift_chain_state(i);
            s.shift_chain_bits[i] = ie::shift_chain_mask(sc.stable, c.shift_chains[i].bytes);
            s.shift_chain_raw[i] = ie::shift_chain_mask(sc.bus, c.shift_chains[i].bytes);
        }
        s.axis_procs_count = c.axis_proc_count;
        for (size_t i = 0; i < c.axis_proc_count; i++) {
            const ie::AxisProcState &a = engine.axis_proc_state(i);
            InputControllerAxisProcState &o = s.axis_procs[i];
            o.travel = a.last_travel;
            o.position = a.accumulated;
            o.calibrated = a.have_sample && a.observed_max > a.observed_min;
            o.range_min = o.calibrated ? a.observed_min : 0;
            o.range_max = o.calibrated ? a.observed_max : 0;
            o.auto_calibrating = !a.stored;
        }
        s.threshold_buttons = engine.threshold_mask();
    }
    const ie::Outputs &out = engine.outputs();
    s.buttons.size = ie::kButtonBytes;
    memcpy(s.buttons.bytes, out.buttons, ie::kButtonBytes);
    s.hats_count = ie::kHatCount;
    for (size_t i = 0; i < ie::kHatCount; i++) s.hats[i] = out.hats[i];
    s.axes_count = ie::kAxisCount;
    for (size_t i = 0; i < ie::kAxisCount; i++) s.axes[i] = out.axes[i];
    s.tick_overruns = tick_overruns;
    send(tx_msg);
}

// ---- Config apply ----------------------------------------------------------------

void schedule_restart(PendingRestart kind) {
    pending_restart = kind;
    restart_at_ms = millis() + kRestartDelayMs;
}

// Puts a validated config live. `candidate` must hold its translated form.
// An identity change can't be applied to a running USB device: the reply says
// so and the app restarts (not the bootloader) to re-enumerate.
void go_live(InputControllerConfigSource source) {
    config_source = source;
    safe_mode = false;  // a valid config, or a clear, leaves safe mode (§6.2)
    safe_reason = INPUT_CONTROLLER_SAFE_MODE_NONE;
    safe_detail[0] = '\0';
    if (!codec::same_identity(config.identity, running_identity)) {
        engine.end();
        send_result(ie::Error::OK, "", "identity changed: restarting to re-enumerate", true);
        schedule_restart(PendingRestart::APP);
        return;
    }
    // Stop the tick (same task: it isn't running right now), tear the old
    // sources down, bring the new ones up. No reboot.
    engine.begin(candidate, hal);
    send_result(ie::Error::OK, "", "");
}

void handle_set_config(const InputControllerConfig &incoming) {
    ie::ValidationResult v;
    // Order (§5.2): validate -> store -> apply. A rejected config never
    // touches NVS or the running engine.
    if (!codec::validate(incoming, board::kPolicy, candidate, v)) {
        send_result(v);
        return;
    }
    if (!config_store::save(incoming)) {
        send_result(ie::Error::STORAGE_FAILED, "", "NVS write failed; old config kept");
        return;
    }
    config = incoming;
    go_live(INPUT_CONTROLLER_CONFIG_SOURCE_STORED);
}

// Calibration lives inside the config (§5.2): the measured ranges are written
// into the AxisProcs as stored calibrations, persisted, then pushed to the
// plugin so its copy stays the same as the device's.
void handle_save_calibration() {
    work = config;
    int32_t min_abs[ie::kMaxAxisProcs];
    int32_t span[ie::kMaxAxisProcs];
    bool have[ie::kMaxAxisProcs] = {};
    size_t count = 0;
    if (engine.running()) {
        for (size_t i = 0; i < work.axis_procs_count && i < ie::kMaxAxisProcs; i++) {
            if (!engine.measured_calibration(i, min_abs[i], span[i])) continue;
            work.axis_procs[i].calibration = INPUT_CONTROLLER_CALIBRATION_STORED;
            work.axis_procs[i].stored_min = min_abs[i];
            work.axis_procs[i].stored_span = span[i];
            have[i] = true;
            count++;
        }
    }
    if (count == 0) {
        send_result(ie::Error::NOTHING_TO_DO, "", "no auto-calibrating axis has seen travel (sweep it first)");
        return;
    }
    ie::ValidationResult v;
    if (!codec::validate(work, board::kPolicy, candidate, v)) {
        send_result(v);
        return;
    }
    if (!config_store::save(work)) {
        send_result(ie::Error::STORAGE_FAILED, "", "NVS write failed; calibration not saved");
        return;
    }
    config = work;
    config_source = INPUT_CONTROLLER_CONFIG_SOURCE_STORED;
    for (size_t i = 0; i < ie::kMaxAxisProcs; i++) {
        if (have[i]) engine.adopt_stored_calibration(i, min_abs[i], span[i]);
    }
    send_result(ie::Error::OK, "", "");
    send_config();
}

void handle_clear_config() {
    if (!config_store::erase()) {
        send_result(ie::Error::STORAGE_FAILED, "", "NVS erase failed");
        return;
    }
    defaults::board_default(board::kBuiltinConfig, work);
    ie::ValidationResult v;
    if (!codec::validate(work, board::kPolicy, candidate, v)) {
        // Can't happen for the compiled-in default (native-tested); don't run it.
        send_result(v);
        return;
    }
    config = work;
    go_live(INPUT_CONTROLLER_CONFIG_SOURCE_DEFAULT);
}

void handle_command(const InputControllerCommand &cmd) {
    switch (cmd.type) {
        case INPUT_CONTROLLER_COMMAND_GET_INFO:
            send_info();
            break;
        case INPUT_CONTROLLER_COMMAND_START_STREAM: {
            uint32_t interval = cmd.stream_interval_ms == 0 ? kStreamDefaultMs : cmd.stream_interval_ms;
            if (interval < kStreamMinMs) interval = kStreamMinMs;
            if (interval > kStreamMaxMs) interval = kStreamMaxMs;
            stream_interval_ms = interval;
            // Stream diagnostics (live-view gap hunt): log (re)starts with the age of
            // the previous keep-alive, so the host log shows whether keep-alives
            // arrived late or the stream had been stopped for another reason.
            if (!streaming) {
                send_log(INPUT_CONTROLLER_LOG_INFO, "stream started (previous keep-alive %lu ms ago)",
                         (unsigned long)(millis() - stream_keepalive_ms));
            }
            stream_keepalive_ms = millis();
            streaming = true;
            break;
        }
        case INPUT_CONTROLLER_COMMAND_STOP_STREAM:
            if (streaming) send_log(INPUT_CONTROLLER_LOG_INFO, "stream stopped by host");
            streaming = false;
            break;
        case INPUT_CONTROLLER_COMMAND_RESET_CALIBRATION:
            if (!engine.reset_calibration(cmd.target)) {
                send_log(INPUT_CONTROLLER_LOG_WARNING, "reset_calibration: no axis_proc with id %u", (unsigned)cmd.target);
            }
            break;
        case INPUT_CONTROLLER_COMMAND_SAVE_CALIBRATION:
            handle_save_calibration();
            break;
        case INPUT_CONTROLLER_COMMAND_CLEAR_CONFIG:
            handle_clear_config();
            break;
        case INPUT_CONTROLLER_COMMAND_REBOOT:
            engine.end();
            schedule_restart(PendingRestart::APP);
            break;
        case INPUT_CONTROLLER_COMMAND_ENTER_BOOTLOADER:
            // Second path next to the 1200 baud touch (§6.4).
            engine.end();
            schedule_restart(PendingRestart::BOOTLOADER);
            break;
        default:
            break;
    }
}

// Called from frame_link.poll() in loop(): same task as the tick, so the engine is
// never touched concurrently. Bytes that aren't a valid frame (a serial
// monitor, stray typing) fail COBS/CRC/decode and are dropped silently.
void on_frame(void *, const uint8_t *frame, size_t len) {
    if (!codec::decode_frame(frame, len, rx_msg)) return;
    host_frame_seen = true;  // the host is reading: stop re-sending Info
    switch (rx_msg.which_payload) {
        case InputControllerMessage_get_config_tag:
            send_config();
            break;
        case InputControllerMessage_config_tag:
            handle_set_config(rx_msg.payload.config);
            break;
        case InputControllerMessage_command_tag:
            handle_command(rx_msg.payload.command);
            break;
        default:
            break;  // device -> plugin messages: ignore
    }
}

// ---- Boot ----------------------------------------------------------------------------

void enter_safe_mode(InputControllerSafeModeReason reason, const char *detail) {
    safe_mode = true;
    safe_reason = reason;
    snprintf(safe_detail, sizeof(safe_detail), "%s", detail);
    config_source = INPUT_CONTROLLER_CONFIG_SOURCE_NONE;
}

// Decides what runs this boot. Only NVS reads and validation: nothing in the
// config is touched until USB is up (§6.3).
void load_config() {
    config_store::LoadStatus st = config_store::load(config);
    ie::ValidationResult v;

    if (boot_guard::is_boot_loop(boot_count)) {
        // The previous boots all died young; whatever we'd run is suspect,
        // including the default (it may be the wrong config for this board).
        // `config` keeps the stored config if it decodes, so the plugin can
        // read it back and fix it.
        if (st != config_store::LoadStatus::OK) defaults::board_default(board::kBuiltinConfig, config);
        enter_safe_mode(INPUT_CONTROLLER_SAFE_MODE_BOOT_LOOP, "3 boots in a row ended within 10 s");
        return;
    }

    switch (st) {
        case config_store::LoadStatus::OK:
            if (codec::validate(config, board::kPolicy, candidate, v)) {
                config_source = INPUT_CONTROLLER_CONFIG_SOURCE_STORED;
            } else {
                char detail[sizeof(safe_detail)];
                snprintf(detail, sizeof(detail), "stored config invalid: %s: %s", v.field, v.reason);
                enter_safe_mode(INPUT_CONTROLLER_SAFE_MODE_CONFIG_INVALID, detail);
            }
            return;
        case config_store::LoadStatus::DECODE_FAILED:
            config = InputControllerConfig_init_zero;
            enter_safe_mode(INPUT_CONTROLLER_SAFE_MODE_CONFIG_INVALID, "stored config does not decode");
            return;
        case config_store::LoadStatus::SCHEMA_MISMATCH:
            config = InputControllerConfig_init_zero;
            enter_safe_mode(INPUT_CONTROLLER_SAFE_MODE_SCHEMA_MISMATCH, "stored config is from another schema version");
            return;
        case config_store::LoadStatus::NONE:
            break;
    }

    // Nothing stored: the board's built-in config (MD500 on the S3-Zero, the
    // Warthog on the DevKitC). On the MD500 the old grip firmware's
    // calibration is carried over if there is one (§5.2). Not written back: it
    // is re-derived each boot until the plugin (or save_calibration) stores a
    // config, and the old keys stay so a downgrade still finds them. Other
    // boards never ran the grip firmware and have no AxisProc to put it in, so
    // they don't even look.
    defaults::board_default(board::kBuiltinConfig, config);
    config_source = INPUT_CONTROLLER_CONFIG_SOURCE_DEFAULT;
    int32_t min_abs = 0, span = 0;
    if (defaults::board_default_migrates_grip(board::kBuiltinConfig) &&
        config_store::load_grip_calibration(min_abs, span) && defaults::apply_grip_calibration(config, min_abs, span)) {
        if (codec::validate(config, board::kPolicy, candidate, v)) {
            config_source = INPUT_CONTROLLER_CONFIG_SOURCE_DEFAULT_MIGRATED;
            return;
        }
        defaults::board_default(board::kBuiltinConfig, config);  // implausible old values: ignore them
    }
    if (!codec::validate(config, board::kPolicy, candidate, v)) {
        enter_safe_mode(INPUT_CONTROLLER_SAFE_MODE_CONFIG_INVALID, "built-in config invalid");
    }
}

void write_joystick(const ie::Outputs &out) {
    for (uint8_t n = 0; n < ie::kButtonCount; n++) joystick.setButton(n, out.button(n) ? 1 : 0);
    for (uint8_t h = 0; h < ie::kHatCount; h++) joystick.setHatSwitch(h, out.hats[h]);
    joystick.setXAxis(out.axes[0]);
    joystick.setYAxis(out.axes[1]);
    joystick.setZAxis(out.axes[2]);
    joystick.setRxAxis(out.axes[3]);
    joystick.setRyAxis(out.axes[4]);
    joystick.setRzAxis(out.axes[5]);
    joystick.setRudder(out.axes[6]);
    joystick.setThrottle(out.axes[7]);
}

}  // namespace

void setup() {
    // 1. Count this boot before anything that could crash (§6.2), and put the
    //    loop task under the task watchdog (5 s, panics) so a hang -- e.g. a
    //    source that never returns -- also ends the boot and is counted.
    boot_count = boot_guard::begin();
    enableLoopWDT();

    // 2. Config: NVS read + validation, nothing configured touched yet.
    load_config();
    if (safe_mode) {
        defaults::board_default_identity(board::kBuiltinConfig, running_identity);  // default identity in safe mode
    } else {
        running_identity = config.identity;
    }

    // 3. USB before any configured source (§6.3): a hanging sensor or bus can
    //    cost inputs, never the serial port.
    joystick.setXAxisRange(ie::kAxisMin, ie::kAxisMax);
    joystick.setYAxisRange(ie::kAxisMin, ie::kAxisMax);
    joystick.setZAxisRange(ie::kAxisMin, ie::kAxisMax);
    joystick.setRxAxisRange(ie::kAxisMin, ie::kAxisMax);
    joystick.setRyAxisRange(ie::kAxisMin, ie::kAxisMax);
    joystick.setRzAxisRange(ie::kAxisMin, ie::kAxisMax);
    joystick.setRudderRange(ie::kAxisMin, ie::kAxisMax);
    joystick.setThrottleRange(ie::kAxisMin, ie::kAxisMax);
    write_joystick(engine.outputs());  // everything at rest before the first report
    joystick.begin(false);             // HID interface; reports via sendState()

    // 1200 baud -> ROM bootloader is registered here, unconditionally and
    // before the CDC interface comes up (§6.4). RX buffer: two full frames, so
    // a config upload is never dropped by the core's RX queue.
    DiyUsb::begin_cdc(2 * kMaxFrame, 5);
    DiyUsb::start(board::kUsbVid, (uint16_t)running_identity.pid, running_identity.product_name,
                  board::kUsbManufacturer);
    frame_link.begin(&DiyUsb::cdc(), on_frame, nullptr);

    // 4. Only now the configured hardware.
    if (!safe_mode) engine.begin(candidate, hal);
}

void loop() {
    const uint32_t now = millis();

    // Protocol first: commands and config uploads are handled synchronously
    // here, between ticks.
    frame_link.poll();

    // Info on every port open, so the plugin learns safe mode etc. at once.
    // Host detection is DTR only (DiyUsb::host_connected): the plugin raises
    // DTR but not RTS, so the core's `(bool)cdc()` would never see it.
    //
    // A frame sent right on the DTR edge can still be lost: the host side
    // (pyserial, .NET SerialPort) purges its RX buffer during/after open, and
    // the reader may not be running yet. So Info is repeated at kInfoResendMs
    // after the edge until the host has sent us anything (from then on it can
    // simply ask with GET_INFO and gets an answer, see send()).
    static constexpr uint32_t kInfoResendMs[] = {250, 1000, 2500};
    static bool was_connected = false;
    static uint32_t connected_at_ms = 0;
    static uint8_t info_resends_done = 0;
    bool connected = DiyUsb::host_connected();
    if (connected && !was_connected) {
        connected_at_ms = now;
        info_resends_done = 0;
        host_frame_seen = false;
        send_info();
    } else if (connected && !host_frame_seen &&
               info_resends_done < sizeof(kInfoResendMs) / sizeof(kInfoResendMs[0]) &&
               now - connected_at_ms >= kInfoResendMs[info_resends_done]) {
        info_resends_done++;
        send_info();
    }
    if (!connected) streaming = false;
    was_connected = connected;

    static uint32_t last_tick_ms = 0;
    if (now - last_tick_ms >= kTickMs) {
        last_tick_ms = now;
        uint32_t t0 = micros();
        engine.tick();
        write_joystick(engine.outputs());
        joystick.sendState();
        if (micros() - t0 > kTickMs * 1000) tick_overruns++;
    }

    // Live view, only while asked for (§7): never flood the link by default.
    if (streaming) {
        // Age from a FRESH millis(), not `now`: `now` is taken at the top of loop(),
        // before frame_link.poll() handles a START_STREAM keep-alive that stamps
        // stream_keepalive_ms = millis(). Whenever the millisecond ticked over in
        // between, `now - stamp` wrapped to 4294967295 > kStreamKeepAliveMs and the
        // keep-alive itself stopped the stream -- the live view then froze until the
        // next keep-alive 2-3 s later (hardware log, 2026-12-19).
        const uint32_t keepalive_age = millis() - stream_keepalive_ms;
        if (keepalive_age > kStreamKeepAliveMs) {
            streaming = false;
            send_log(INPUT_CONTROLLER_LOG_WARNING, "stream stopped: no keep-alive for %lu ms",
                     (unsigned long)keepalive_age);
        } else if (now - last_stream_ms >= stream_interval_ms) {
            last_stream_ms = now;
            engine.read_diagnostics();
            send_state();
        }
    }

    // TX diagnostics: frames the link could not deliver (host not reading -> cut
    // after the 20 ms stall, or not sent at all). Reported at most once a second,
    // and only once frames go out again, so the line itself can reach the host.
    {
        static uint32_t reported_cut = 0, reported_dropped = 0, last_tx_report_ms = 0;
        uint32_t cut = frame_link.cut_frames(), dropped = frame_link.dropped_frames();
        if ((cut != reported_cut || dropped != reported_dropped) && now - last_tx_report_ms >= 1000 &&
            DiyUsb::host_connected()) {
            last_tx_report_ms = now;
            uint32_t dc = cut - reported_cut, dd = dropped - reported_dropped;
            reported_cut = cut;
            reported_dropped = dropped;
            send_log(INPUT_CONTROLLER_LOG_WARNING, "USB TX: %lu frames cut, %lu not sent since last report",
                     (unsigned long)dc, (unsigned long)dd);
        }
    }

    if (!boot_guard_cleared && now >= boot_guard::kStableMs) {
        boot_guard::clear();
        boot_guard_cleared = true;
    }

    if (pending_restart != PendingRestart::NONE && (int32_t)(now - restart_at_ms) >= 0) {
        // Deliberate restarts are not crashes: clear the counter first.
        boot_guard::clear();
        if (pending_restart == PendingRestart::BOOTLOADER) {
            DiyUsb::restart_to_bootloader();
        } else {
            ESP.restart();
        }
    }
}
