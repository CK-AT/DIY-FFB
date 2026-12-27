
/* Todo*/
// https://github.com/espressif/arduino-esp32/issues/7779

#define DEBUG_INFO_0_CYCLE_TIMER 1
#define DEBUG_INFO_0_STEPPER_POS 2
#define DEBUG_INFO_0_LOADCELL_READING 4
#define DEBUG_INFO_0_SERVO_READINGS 8
#define DEBUG_INFO_0_PRINT_ALL_SERVO_REGISTERS 16
#define DEBUG_INFO_0_STATE_BASIC_INFO_STRUCT 32
#define DEBUG_INFO_0_STATE_EXTENDED_INFO_STRUCT 64
#define DEBUG_INFO_0_CONTROL_LOOP_ALGO 128

#include "Main.h"

#include "Arduino.h"
#include "esp_ota_ops.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "ConfigManager.h"
#include "IFunction.h"
#include "Physics.h"
#include "OscillationGuard.h"
#include "OtaRollback.h"
#include "StaticBalancer.h"
#include "Version.h"
#include "Version_Board.h"

/**********************************************************************************************/
/*                                                                                            */
/*                         function declarations                                              */
/*                                                                                            */
/**********************************************************************************************/
void physics_task_func(void *pv_parameters);

#include "AutomotivePedalFunction.h"
#include "FlightControlFunction.h"
#include "RudderBrake.h"
#include "ShifterDetect.h"
#include "ShifterFunction.h"
#include "GripReader.h"

AutomotivePedalFunction automotive_pedal_function = {};
FlightControlFunction flight_control_function = {};
RudderBrake rudder_brake = {};
ShifterDetect shifter_detect = {};
ShifterFunction shifter_function = {};

#include "CycleTimer.h"
#include "LogOutput.h"
#include "RTDebugOutput.h"

uint8_t debug_flags = 0;
// AxisAction.report_loop_timing: set from on_axis_action (CAN/USB handling runs
// inside the physics task via comm_manager.process()), consumed by the loop report.
static volatile bool loop_report_requested = false;

/**********************************************************************************************/
/*                                                                                            */
/*                         multitasking  definitions                                          */
/*                                                                                            */
/**********************************************************************************************/
#ifndef CONFIG_IDF_TARGET_ESP32S3
    #include "soc/rtc_wdt.h"
#endif

TaskHandle_t physics_task_handle;

/**********************************************************************************************/
/*                                                                                            */
/*                         target-specific  definitions                                       */
/*                                                                                            */
/**********************************************************************************************/

/**********************************************************************************************/
/*                                                                                            */
/*                         Kalman filter definitions                                          */
/*                                                                                            */
/**********************************************************************************************/

#include "SignalFilter.h"
KalmanFilter *kalman_filter = nullptr;


/**********************************************************************************************/
/*                                                                                            */
/*                         load_cell definitions                                               */
/*                                                                                            */
/**********************************************************************************************/

#include "LoadCell.h"
LoadCellAds1256 *load_cell = nullptr;

/**********************************************************************************************/
/*                                                                                            */
/*                         servo motor definitions                                          */
/*                                                                                            */
/**********************************************************************************************/

#ifdef A6SERVO
    #include "A6Servo.h"
#endif
Servo *servo = nullptr;

static Servo::HomingDirection to_homing_direction(const AxisConfig *axis_cfg) {
    if (!axis_cfg) return A6Servo::HomingDirection::Negative;
    if (axis_cfg->homing_direction == HomingDirection_HOMING_DIR_POSITIVE) {
        return Servo::HomingDirection::Positive;
    }
    return Servo::HomingDirection::Negative;
}

// Native USB (composite HID + CDC, runtime identity, 1200 baud bootloader entry)
// lives in the shared DiyUsb library (firmware_libs/DiyUsb).
#include <DiyUsb.h>

/**********************************************************************************************/
/**********************************************************************************************/
/*                                                                                            */
/*                         RGB LED                                                            */
/*                                                                                            */
/**********************************************************************************************/
#ifdef RGB_LED
// NeoPixelBus is gone: it calls gpio_hal_iomux_func_sel, which IDF 5.5 removed,
// and upstream master still does so -- there is no compatible release. This
// board drives exactly one status pixel, which the core's own neopixelWrite
// (esp32-hal-rgb-led) handles identically on both core 2.x and 3.x. The shim
// keeps the old call shape so the call sites below are unchanged.
struct RgbColor {
    uint8_t R, G, B;
    constexpr RgbColor(uint8_t r, uint8_t g, uint8_t b) : R(r), G(g), B(b) {}
};

class StatusPixel {
  public:
    explicit StatusPixel(uint8_t pin) : _pin(pin) {}
    void Begin() {}
    void SetPixelColor(uint16_t, const RgbColor &color) { _color = color; }
    void Show() { neopixelWrite(_pin, _color.R, _color.G, _color.B); }

  private:
    uint8_t _pin;
    RgbColor _color{0, 0, 0};
};

StatusPixel pixels(RGB_LED);
const RgbColor k_yellow = RgbColor(46, 34, 0);
const RgbColor k_green = RgbColor(0, 46, 0);
const RgbColor k_red = RgbColor(46, 0, 0);
const RgbColor k_purple = RgbColor(36, 0, 46);
#endif

Sim sim = Sim(1.0, 0.0, 0.0);
StaticBalancer static_balancer = StaticBalancer();
CompoundElement function_elements = CompoundElement();
Friction friction = Friction(2.0);
OscillationGuard oscillation_guard = OscillationGuard();

#include "CommManager.h"
#include "ConfigManager.h"
#include "MessageTools.h"

CommManager comm_manager;

ConfigManager config_manager;

void IRAM_ATTR adc_isr(void) {
    if (physics_task_handle) {
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        vTaskNotifyGiveFromISR(physics_task_handle, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

void on_ffb_action(const FFBAction &ffb_action);
void on_axis_action(const AxisAction &axis_action, CommChannel comm_channel);
void on_dds_sync(uint8_t dds_index, float phase, float hz);
void on_ota_state_change(bool ota_active);

static void apply_oscillation_guard_config(const AxisConfig *axis_cfg) {
    constexpr float k_default_k_max = 0.5f;
    constexpr float k_default_min_amplitude = 0.2f;
    constexpr float k_default_min_velocity = 0.5f;
    constexpr float k_default_min_frequency_hz = 2.0f;
    constexpr float k_default_max_frequency_hz = 100.0f;
    constexpr uint32_t k_default_hold_time_ms = 150;
    constexpr uint32_t k_default_ramp_time_ms = 80;
    constexpr uint8_t k_default_required_hits = 2;

    float k_max = k_default_k_max;
    float min_amplitude = k_default_min_amplitude;
    float min_velocity = k_default_min_velocity;
    float min_frequency_hz = k_default_min_frequency_hz;
    float max_frequency_hz = k_default_max_frequency_hz;
    uint32_t hold_time_ms = k_default_hold_time_ms;
    uint32_t ramp_time_ms = k_default_ramp_time_ms;
    uint8_t required_hits = k_default_required_hits;

    if (axis_cfg && axis_cfg->has_oscillation_guard) {
        const AxisConfig_OscillationGuard &guard_cfg = axis_cfg->oscillation_guard;
        k_max = guard_cfg.k_max;
        min_amplitude = guard_cfg.min_amplitude;
        min_velocity = guard_cfg.min_velocity;
        min_frequency_hz = guard_cfg.min_frequency_hz;
        max_frequency_hz = guard_cfg.max_frequency_hz;
        hold_time_ms = guard_cfg.hold_time_ms;
        ramp_time_ms = guard_cfg.ramp_time_ms;
        required_hits = static_cast<uint8_t>(guard_cfg.required_hits);
    }

    if (min_frequency_hz <= 0.0f) {
        min_frequency_hz = k_default_min_frequency_hz;
    }
    if (max_frequency_hz <= 0.0f) {
        max_frequency_hz = k_default_max_frequency_hz;
    }

    float freq_low = min(min_frequency_hz, max_frequency_hz);
    float freq_high = max(min_frequency_hz, max_frequency_hz);

    uint32_t min_half_period_us = static_cast<uint32_t>(1000000.0f / (2.0f * freq_high));
    uint32_t max_half_period_us = static_cast<uint32_t>(1000000.0f / (2.0f * freq_low));
    uint64_t hold_time_us = static_cast<uint64_t>(hold_time_ms) * 1000ULL;
    uint64_t ramp_time_us = static_cast<uint64_t>(ramp_time_ms) * 1000ULL;
    if (hold_time_us > UINT32_MAX) {
        hold_time_us = UINT32_MAX;
    }
    if (ramp_time_us > UINT32_MAX) {
        ramp_time_us = UINT32_MAX;
    }

    oscillation_guard.set_damping_gain(k_max);
    oscillation_guard.set_detection(max(min_amplitude, 0.0f), max(min_velocity, 0.0f),
                                    min_half_period_us, max_half_period_us);
    oscillation_guard.set_timing(static_cast<uint32_t>(hold_time_us), static_cast<uint32_t>(ramp_time_us));
    oscillation_guard.set_required_hits(required_hits < 1 ? 1 : required_hits);
}

IAuxFunction *get_aux_function(const FunctionConfig *func_cfg) {
    if (!func_cfg->has_aux_function) return nullptr;
    switch (func_cfg->aux_function.which_specific) {
        case AuxFunctionConfig_rudder_brake_tag:
            return &rudder_brake;
            break;
        case AuxFunctionConfig_shifter_detect_tag:
            return &shifter_detect;
            break;
        default:
            break;
    }
    return nullptr;
}

// One log line whenever the load cell filter setting changes (and once at boot).
static void log_load_cell_filter(const AxisConfig *axis_cfg) {
    if (!axis_cfg || !kalman_filter) return;
    static pb_size_t last_tag = 0xFFFF;
    static float last_bw = -1.0f;
    const pb_size_t tag = axis_cfg->which_load_cell_filter_config;
    const float bw = (tag == AxisConfig_kf_const_vel_tag) ? axis_cfg->load_cell_filter_config.kf_const_vel.bandwidth_hz : 0.0f;
    if (tag == last_tag && bw == last_bw) return;
    last_tag = tag;
    last_bw = bw;
    if (tag == AxisConfig_filter_none_tag) {
        LogOutput::printf("Load cell filter: none");
    } else {
        LogOutput::printf("Load cell filter: Kalman %.1f Hz%s (R %.4f)", KalmanFilter::effective_bandwidth_hz(bw),
                          tag != AxisConfig_kf_const_vel_tag ? ", default (no/unknown filter in config)" : (bw > 0.0f ? "" : ", default"),
                          kalman_filter->variance_estimate());
    }
}

IFunction *on_config_update(IFunction *active_function, const FunctionConfig *function_cfg) {
    const AxisConfig *axis_cfg = config_manager.get_axis_config();
    if (servo) {
        servo->pause(1000);
        servo->set_reversed(axis_cfg->b_motor_inverted);
        servo->set_homing_direction(to_homing_direction(axis_cfg));
        servo->set_cmd_filter(axis_cfg ? axis_cfg->servo_cmd_filter_01ms : 0);
        servo->set_continuous_steps(axis_cfg && axis_cfg->servo_continuous_steps);
    }
    apply_oscillation_guard_config(axis_cfg);
    log_load_cell_filter(axis_cfg);
    sim.set_min_damping(axis_cfg ? max(axis_cfg->min_damping, 0.0f) : 0.0f);
    // 0 = default (150 mm/s, 300 ms), see Sim::set_transition_params.
    sim.set_transition_params(axis_cfg ? (float)axis_cfg->transition_v_max : 0.0f,
                              axis_cfg ? (float)axis_cfg->transition_ramp_ms : 0.0f);

    if (active_function) {
        active_function->disable();
    }
    active_function = nullptr;
    if (function_cfg->base.function_id != FunctionID_FUNCTION_ID_UNDEFINED) {
        switch (function_cfg->which_specific) {
            case FunctionConfig_automotive_pedal_tag:
                automotive_pedal_function.update_config(function_cfg->specific.automotive_pedal);
                active_function = &automotive_pedal_function;
                break;
            case FunctionConfig_flight_control_tag:
                flight_control_function.update_config(function_cfg->specific.flight_control);
                active_function = &flight_control_function;
                break;
            case FunctionConfig_shifter_tag:
                shifter_function.update_config(function_cfg->specific.shifter, function_cfg->aux_function.specific.shifter_detect, comm_manager, function_cfg->base.linked_axes);
                active_function = &shifter_function;
                break;
            default:
                break;
        }
    }
    const AxisConfig_StaticBalanceConfig *static_balance_cfg =
        (axis_cfg && axis_cfg->has_static_balance_config) ? &axis_cfg->static_balance_config : nullptr;
    const FunctionConfig_StaticBalanceTuning *static_balance_tuning =
        (function_cfg && function_cfg->has_static_balance_tuning) ? &function_cfg->static_balance_tuning : nullptr;
    static_balancer.update_config(static_balance_cfg, static_balance_tuning);
    if (active_function) {
        float x_curr;
        if (comm_manager.get_position(comm_manager.get_axis_id(), x_curr)) {
            sim.sync_position(x_curr);
        }
        friction.set_f(max(function_cfg->friction, 0.0f));
        sim.set_m(max(function_cfg->simulated_mass, 0.05f));
        // The new function's elements may differ completely from the old
        // one's (springs, forces, rest points) and would otherwise throw the
        // plunger around. This used to clamp the limits to the current
        // position and let them open at the 20 mm/s limit slew -- safe, but a
        // 200 mm collective took ~10 s to reach its new rest. Now the new
        // limits go straight in as targets and Sim caps the plunger speed
        // (soft-started from the current speed) until it has settled. This
        // runs under the config semaphore, so the physics task sees the new
        // elements, limits and transition request together.
        sim.set_x_min(active_function->get_x_contact_point_min());
        sim.set_x_max(active_function->get_x_contact_point_max());
        sim.start_transition();
        comm_manager.update_position_limits(sim.get_x_min(), sim.get_x_max());
        comm_manager.update_function_id(function_cfg->base.function_id);
        active_function->enable();
    }
    return active_function;
}

/**********************************************************************************************/
/*                                                                                            */
/*                         setup function                                                     */
/*                                                                                            */
/**********************************************************************************************/
void setup() {
#ifdef RGB_LED
    pixels.Begin();
    pixels.SetPixelColor(0, k_purple);
    pixels.Show();
#endif

    // UART0 -> CH343 is now the diagnostic/panic console only. 115200 is not a
    // free choice: the shipped sdkconfig fixes the IDF console at
    // CONFIG_ESP_CONSOLE_UART_NUM=0 / CONFIG_ESP_CONSOLE_UART_BAUDRATE=115200,
    // which is the rate the bootloader and the panic handler emit at. Matching
    // it keeps the boot line and a crash backtrace readable in one terminal
    // session. (CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG is moot -- that
    // peripheral shares the PHY with the USB-OTG core TinyUSB owns, so UART0 is
    // the only crash channel left.) The old 3 Mbaud served protocol bandwidth,
    // which this port no longer carries.
    Serial.begin(115200);

    // The protocol runs on the DiyUsb CDC port. It is brought up here, but USB.begin() is
    // deliberately NOT called yet -- that happens in CommManager::setup_joystick(),
    // once the config manager knows whether this board is a gateway or an axis,
    // because the VID/PID/product name derive from that ID and ESPUSB's setters
    // are no-ops once USB has started.
    //
    // That is exactly why ARDUINO_USB_CDC_ON_BOOT must stay 0: with it set, the
    // core calls USB.begin() from app_main before setup() runs, silently freezing
    // the identity at the compile-time defaults -- every board then enumerates as
    // gateway 1 / "DiyFfbPedal" regardless of its configured ID.
    //
    // DiyUsb::begin_cdc: non-blocking TX, the core's DTR/RTS reboot trigger off,
    // 1200 baud -> ROM bootloader. RX buffer matches SerialManager's frame size.
    DiyUsb::begin_cdc(1024, 5);

    // OTA boot diagnostic: which slot booted, its otadata state, why we last
    // reset, and the rollback self-test (Plan 31 phase 0, OtaRollback.cpp).
    // An OTA'd image boots PENDING_VERIFY and stays so until the self-test in
    // CommManagerTask confirms it (selftest=pending here; the outcome follows
    // as its own "OTA self-test: ..." line). If it resets before that, the
    // bootloader boots the previous slot: rolled_back=1 names the rejected
    // slot. USB/serial-flashed images show UNDEFINED and selftest=n/a.
    OtaRollback::init();
    {
        const esp_partition_t *running = esp_ota_get_running_partition();
        esp_reset_reason_t rr = esp_reset_reason();
        const char *rr_str = CommManager::reset_reason_name();
        // Serial is UART0 -> CH343, the diagnostic/panic console, so this line is
        // readable even when the USB side never came up.
        Serial.printf("Boot: v%s part=%s ota_state=%s reset_reason=%s(%d) selftest=%s rolled_back=%d%s%s\n",
                      VERSION, running ? running->label : "?", OtaRollback::boot_state_name(), rr_str, (int)rr,
                      OtaRollback::self_test_outcome(), OtaRollback::rolled_back() ? 1 : 0,
                      OtaRollback::rolled_back() ? " rejected=" : "", OtaRollback::rejected_label());
    }

    CommManager::CANConfig can_config = {.baud_rate = 1000, .tx_pin = CAN_TX, .rx_pin = CAN_RX};

    // The protocol runs on the USB CDC interface; Serial stays on UART0 (CH343)
    // as the diagnostic console. Writes before USB.begin() simply return 0.
    Stream *protocol_stream = &DiyUsb::cdc();

#ifdef HAS_GRIP_SPI
    static GripReader gripReader;
    gripReader.setup(GRIP_CS, GRIP_SCK, GRIP_MISO, GRIP_BYTES);
    comm_manager.setup(protocol_stream, can_config, &config_manager, on_ffb_action, on_axis_action, on_dds_sync, &gripReader);
#else
    comm_manager.setup(protocol_stream, can_config, &config_manager, on_ffb_action, on_axis_action, on_dds_sync);
#endif
    comm_manager.set_ota_state_callback(on_ota_state_change);
    if (OtaRollback::rolled_back()) {
        LogOutput::printf("OTA: the last update was ROLLED BACK (slot %s rejected by the bootloader), running v%s",
                          OtaRollback::rejected_label(), VERSION);
    }
    if (OtaRollback::pending_verify()) {
        LogOutput::printf("OTA: v%s is unconfirmed (PENDING_VERIFY), self-test running; a reset before it passes rolls back", VERSION);
    }

    LogOutput::printf("**************************************************************************************************************");
    LogOutput::printf("This work is licensed under a Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License.");
    LogOutput::printf("Please check github repo for more detail: https://github.com/CK-AT/DIY-FFB");
    LogOutput::printf("Board: %s", CONTROL_BOARD);
    LogOutput::printf("FW Version: %s (%s)", VERSION, BUILD_TIMESTAMP);
    // TODO: printout the github releasing version

#ifdef PEDAL_ASSIGNMENT
    uint8_t own_axis_index = 0;
    #ifdef CFG1
    pinMode(CFG1, INPUT_PULLUP);
    own_axis_index |= (~digitalRead(CFG1)) & 0x01;
    #endif
    #ifdef CFG2
    pinMode(CFG2, INPUT_PULLUP);
    own_axis_index |= (~digitalRead(CFG2) << 1) & 0x02;
    #endif
    #ifdef CFG3
    pinMode(CFG3, INPUT_PULLUP);
    own_axis_index |= (~digitalRead(CFG3) << 2) & 0x04;
    #endif
    #ifdef CFG4
    pinMode(CFG4, INPUT_PULLUP);
    own_axis_index |= (~digitalRead(CFG4) << 3) & 0x08;
    #endif
    if ((own_axis_index & 0x0C) == 0x0C) {
        // bits 2 and 3 are set, this is a Gateway
        GatewayID gateway_id = GatewayID((own_axis_index & 0x03) + 1);
        config_manager.init(gateway_id, get_aux_function);
    } else if (own_axis_index < MessageTools::MAX_AXES_COUNT) {
        LogOutput::printf("Setup: Identified as axis %d", own_axis_index + 1);
        config_manager.init(AxisID(own_axis_index + 1), true, on_config_update, get_aux_function);
    } else {
        LogOutput::printf("Setup: Assignment error, axis id = %d (max. %d)", own_axis_index + 1, MessageTools::MAX_AXES_COUNT);
    }
#else
    config_manager.init(AxisID_AXIS_UNDEFINED, false, on_config_update);
#endif

    if (config_manager.is_axis()) {
        // wait 200ms for a CAN gateway to be detected (ping interval is 100ms)
        // log messages will be forwarded once a gateway has been detected
        delay(200);

        // we are an axis right now, seeting up ADC, servo and physics task
        const AxisConfig *axis_cfg = config_manager.get_axis_config();

#ifdef A6SERVO
        servo = new A6Servo(stepPinStepper, dirPinStepper, false, Serial1, 115200, SERIAL_8N1, ISV57_RXPIN, ISV57_TXPIN,
                            ISV57_DEPIN, false);
        servo->set_reversed(axis_cfg->b_motor_inverted);
        servo->set_homing_direction(to_homing_direction(axis_cfg));
        // the stored config was applied in config_manager.init() above, before the
        // servo existed, so apply the servo-side settings here as well
        servo->set_cmd_filter(axis_cfg->servo_cmd_filter_01ms);
        servo->set_continuous_steps(axis_cfg->servo_continuous_steps);
        // disable servo to reduce noise floor for load cell calibration (might be enabled after a restart)
        servo->disable();
        delay(100);
#endif
        load_cell = new LoadCellAds1256();

        load_cell->set_loadcell_rating(axis_cfg->f_max_loadcell / 9.81f);  // from N to kg

        load_cell->set_zero_point();
        load_cell->estimate_variance();  // automatically identify sensor noise for KF parameterization

        // setup Kalman filter
        float var_est = load_cell->get_variance_estimate();
        kalman_filter = new KalmanFilter(var_est);
        log_load_cell_filter(axis_cfg);

        if (!servo->setup(axis_cfg->steps_per_mm, axis_cfg->mm_per_rev)) {
            LogOutput::printf("Setup: Failed to initialize the servo (check power and connections)");
        } else {
            servo->enable();
            delay(100);
        }

        function_elements.add_element(&automotive_pedal_function);
        function_elements.add_element(&flight_control_function);
        function_elements.add_element(&shifter_function);
        sim.add_element(&static_balancer);
        sim.add_element(&function_elements);
        sim.add_element(&friction);
        sim.add_element(&oscillation_guard);

        xTaskCreatePinnedToCore(physics_task_func,    /* Task function. */
                                "PhysicsTask",        /* name of task. */
                                10000,                /* Stack size of task */
                                nullptr,              /* parameter of the task */
                                10,                   /* priority of the task */
                                &physics_task_handle, /* Task handle to keep track of created task */
                                1);                   /* pin task to core 1 */

        // Note: core 1 is watched via PhysicsTask's own esp_task_wdt progress
        // reset (see physics_task_func), not enableCore1WDT()/IDLE1 — a busy FFB
        // loop legitimately starves IDLE1 and would otherwise false-trip.

        attachInterrupt(PIN_DRDY, &adc_isr, FALLING);
    } else {
        // we are NOT an axis right now but either a (dedicated) gateway or an axis w/o ID DIP switches missing a proper
        // AxisConfig, there is no point in setting up things like servo or ADC
        // Wait a bit to allow CommManager to initialize CANManager properly before ending setup()
        delay(500);
    }

    LogOutput::printf("Setup: done");
    comm_manager.on_setup_done();
}

/**********************************************************************************************/
/*                                                                                            */
/*                         Main function                                                      */
/*                                                                                            */
/**********************************************************************************************/
unsigned long joystick_state_last_update = millis();
void loop() {
    delay(1000);
#ifdef OTA_ROLLBACK_TEST_PANIC_MS
    // Bench test for the OTA rollback (Plan 31 phase 0) only: a build with this
    // flag panics N ms after boot, so installed by OTA it must be rolled back.
    if (millis() > OTA_ROLLBACK_TEST_PANIC_MS) {
        Serial.printf("OTA rollback test: deliberate panic at %lu ms\n", (unsigned long)millis());
        abort();
    }
#endif
#ifdef RGB_LED
    if (config_manager.get_mode() == ConfigManager::MODE_GATEWAY_ONLY) {
        pixels.SetPixelColor(0, k_green);
    } else if (config_manager.is_axis_config_valid()) {
        if (servo) {
            if (servo->get_state() == Servo::State::Disabled) {
                pixels.SetPixelColor(0, k_red);
            } else if (servo->is_locked_in()) {
                pixels.SetPixelColor(0, k_green);
            } else {
                pixels.SetPixelColor(0, k_yellow);
            }
        } else {
            pixels.SetPixelColor(0, k_red);
        }
    } else {
        pixels.SetPixelColor(0, k_red);
    }
    pixels.Show();
#endif

    static StaticBalanceResultData pending_result = {};
    static bool pending_static_balance_result = false;
    if (!pending_static_balance_result) {
        StaticBalanceResultData result = {};
        if (static_balancer.calibration_done(result)) {
            pending_result = result;
            pending_static_balance_result = true;
        }
    }
    if (pending_static_balance_result) {
        Message msg = Message_init_zero;
        msg.which_payload = Message_static_balance_result_tag;
        msg.payload.static_balance_result.axis_id = config_manager.get_axis_id();
        msg.payload.static_balance_result.x_min = pending_result.x_min;
        msg.payload.static_balance_result.x_max = pending_result.x_max;
        msg.payload.static_balance_result.sample_step = pending_result.step;
        msg.payload.static_balance_result.f_offset_count = static_cast<pb_size_t>(pending_result.count);
        msg.payload.static_balance_result.f_offset_down_count = static_cast<pb_size_t>(pending_result.count);
        for (uint16_t idx = 0; idx < pending_result.count; idx++) {
            msg.payload.static_balance_result.f_offset[idx] = pending_result.samples_up[idx];
            msg.payload.static_balance_result.f_offset_down[idx] = pending_result.samples_down[idx];
        }
        msg.payload.static_balance_result.settle_timeouts = pending_result.settle_timeouts;
        msg.payload.static_balance_result.timeout_mask_up = pending_result.timeout_mask_up;
        msg.payload.static_balance_result.timeout_mask_down = pending_result.timeout_mask_down;
        msg.payload.static_balance_result.duration_ms = pending_result.duration_ms;
        if (comm_manager.send_message_to_gateway(msg, pending_result.comm_channel)) {
            pending_static_balance_result = false;
            if (servo) {
                servo->pause(1000);
            }
            function_elements.enable();
        }
    }
}

/**********************************************************************************************/
/*                                                                                            */
/*                         pedal update task                                                  */
/*                                                                                            */
/**********************************************************************************************/

// long lastCallTime = micros();
void physics_task_func(void *pv_parameters) {
    (void)pv_parameters;
    uint32_t ti_prev = micros();
    float dt = 1000.0;
    const AxisConfig *axis_cfg = config_manager.get_axis_config();
    float x_contact_point = 0.0;
    float f_contact_point = 0.0;
    float x_sled = 0.0;
    float f_in = 0.0;

    comm_manager.on_physics_task_start();

    // Watch THIS task's progress rather than IDLE1: PhysicsTask is pinned, high
    // priority and legitimately CPU-bound under load, so an IDLE1 watchdog
    // (enableCore1WDT) false-trips whenever the loop saturates core 1 for a few
    // seconds (CAN/config bursts). Resetting once per iteration still catches a
    // real single-iteration hang (iterations stop), without the false reboots.
    esp_task_wdt_add(NULL);

    // Loop diagnostics (axis loop rate investigation, 2026-12-26): CAN stats showed
    // the axes completing only ~806-873 loops/s although the ADS1256 converts at
    // 1000 SPS and every DRDY notifies this task. Each lost DRDY is a lost sample
    // (the ADC overwrites it) and a longer, irregular dt. Count the two ways a
    // sample can be lost and time the loop's sections. Reported only on demand
    // (AxisAction.report_loop_timing, plugin "Report Loop Timing"), covering the
    // time since the previous report (since boot for the first one). Sums are
    // 64-bit: at ~470 us x 1041/s a 32-bit sum would wrap after ~2.5 h.
    struct LoopStats {
        uint32_t done = 0, missed = 0, sem_skip = 0;
        uint64_t sum_adc = 0, sum_can = 0, sum_phys = 0, sum_rest = 0, sum_total = 0;
        uint32_t max_adc = 0, max_can = 0, max_phys = 0, max_rest = 0, max_total = 0;
        // "rest" split up (0.4.20): filter/static balance before CAN, sled position
        // calc after physics, servo command, debug output + force/position broadcast
        uint64_t sum_flt = 0, sum_sled = 0, sum_servo = 0, sum_tx = 0;
        uint32_t max_flt = 0, max_sled = 0, max_servo = 0, max_tx = 0;
        int64_t window_start_us = 0;
        int64_t max_total_at_us = 0;  // uptime of the longest iteration, to match it with log lines
        uint32_t long_loops = 0;      // iterations > 5 ms: one stall per report window, or periodic?
    };
    static LoopStats ls;
    // Continuous step mode: the servo target computed in iteration n is sent at the
    // start of iteration n+1, right after the DRDY wake-up, so consecutive move_to()
    // calls are exactly one ADC period apart (at the end of the loop they jittered
    // by +-200 us with the loop's runtime, which the continuous step generator, pacing
    // each sample's steps over 960 us, has to absorb). Costs ~0.5 ms of latency on
    // average, so burst mode keeps sending at the end of the iteration.
    static float deferred_x_sled = 0.0f;
    static bool deferred_move_valid = false;
    // Linked secondary axis (position fetched from the primary over CAN), continuous
    // step mode: the primary sends one F&P frame per loop, but the two loops run on
    // separate ADC clocks and the frame's send time varies with the primary's loop
    // runtime, so a loop finds 0, 1 or 2 new frames (recording 2026-12-27, axis 1:
    // ~4 % each). Using only the newest gave 0 / 2x steps, which the continuous
    // generator passes on as speed stutter; a one-sample extrapolation (0.4.41) made
    // it worse whenever a missing frame followed a double one. Jitter buffer
    // instead: every frame is queued (CANManager::pop_position), one is consumed
    // per loop, at most one stays in reserve (older ones dropped: clock drift), and
    // only an empty queue is bridged with the averaged step (<= 3 loops in a row).
    // Costs about half a sample of latency on the secondary.
    static bool sec_valid = false;
    static float sec_out = 0.0f;
    static float sec_step = 0.0f;
    static uint8_t sec_bridged = 0;
    static uint32_t sec_extrapolated = 0;
    static uint32_t sec_dropped = 0;
    // Linked secondary lookahead (AxisConfig.linked_lookahead_us): the coupled
    // pedal loop (primary sim -> CAN -> secondary servo, drive filter -> foot ->
    // load cell -> CAN -> primary) runs with roughly 6-8 ms of delay, so the
    // secondary yields late and the foot on it pushes back. The servo command is
    // led by speed x lookahead; speed = change over the last 4 samples. Only the
    // servo target is led: the axis' own force conversion and broadcast keep the
    // received position.
    static float sec_hist[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    static uint8_t sec_hist_i = 0;
    static uint8_t sec_hist_n = 0;
    float sec_lead = 0.0f;
    // Runtime of the previous iteration (t_loop0 -> t_loop_end, the same span as
    // LoopStats "tot"): the debug stream's loop_us byte (Plan 32 §2.3).
    uint32_t prev_loop_us = 0;
    auto acc = [](uint64_t &sum, uint32_t &mx, uint32_t v) {
        sum += v;
        if (v > mx) mx = v;
    };

    for (;;) {
        esp_task_wdt_reset();
        comm_manager.on_physics_task_tick();  // OTA self-test heartbeat
        // ulTaskNotifyTake returns the notification count it cleared: one per DRDY.
        // Anything above 1 means DRDYs piled up while the previous iteration ran,
        // i.e. that many samples were overwritten in the ADC and lost.
        uint32_t drdy_count = ulTaskNotifyTake(pdTRUE, 10);
        if (drdy_count == 0) {
            continue;
        }
        ls.missed += drdy_count - 1;

        if (config_manager.try_take_config_semaphore() == false) {
            ls.sem_skip++;  // a whole sample (and physics step) dropped
            continue;
        }
        const uint32_t t_loop0 = micros();
        sec_lead = 0.0f;  // set again below only on a linked secondary with lookahead

        // print the execution time averaged over multiple cycles
        static CycleTimer timer_pu("PU cycle time");
        if (debug_flags & DEBUG_INFO_0_CYCLE_TIMER) {
            timer_pu.bump_start();
        }

        uint32_t t_deferred_move = 0;
        if (deferred_move_valid) {
            const uint32_t t_move0 = micros();
            servo->move_to(deferred_x_sled);
            t_deferred_move = micros() - t_move0;
        }
        const uint32_t t_loop_adc0 = micros();

        // Get the load_cell reading
        float load_cell_reading = load_cell->get_reading_kg();
        const uint32_t t_loop_adc = micros();

        unsigned long now = micros();
        dt = (now - ti_prev) / 1000.0;
        ti_prev = now;

        // Invert the load_cell reading digitally if desired
        if (axis_cfg->b_loadcell_inverted) {
            load_cell_reading *= -1.0;
        }

        // Load cell signal filtering: constant-velocity Kalman at the configured
        // bandwidth, or none. Anything else (no filter set, or the removed
        // kf_const_accel from an old stored config) runs as Kalman at the default
        // bandwidth: it used to leave filtered_reading at 0, i.e. no force at all.
        float filtered_reading;
        if (axis_cfg->which_load_cell_filter_config == AxisConfig_filter_none_tag) {
            filtered_reading = load_cell_reading;
        } else {
            const float bw = (axis_cfg->which_load_cell_filter_config == AxisConfig_kf_const_vel_tag)
                                 ? axis_cfg->load_cell_filter_config.kf_const_vel.bandwidth_hz
                                 : 0.0f;
            filtered_reading = kalman_filter->filtered_value(load_cell_reading, 0, bw);
        }

        float f_load_cell = filtered_reading * 9.81;

        float r_conv = config_manager.calc_force_conversion_factor(x_contact_point);
        float f_raw_contact = f_load_cell * r_conv;
        f_contact_point = static_balancer.get_force(x_contact_point, f_raw_contact);

        const uint32_t t_loop_can0 = micros();
#ifdef HAS_CAN
        /* CommManager is designed to run CANManager's main processing from within the pedal task to ensure minimum latency on other axes' position
         * and force values */
        comm_manager.process();
#endif
        const uint32_t t_loop_can1 = micros();

        if (config_manager.get_function_id() != FunctionID_FUNCTION_ID_UNDEFINED || static_balancer.is_calibrating()) {
            // linked primary: partner forces through the jitter buffer (a secondary
            // consumes the primary's queue for its position, see below)
            comm_manager.prepare_partner_forces(config_manager.get_position_mode() == POSITION_MODE_USE_OWN);
            if (comm_manager.calc_input_force_sum(f_contact_point, f_in)) {
                // calc_input_force_sum returns true if this is a subtractive axis -> invert result
                f_in *= -1.0f;
            }

            uint16_t num_sub_iterations = max(axis_cfg->physics_iterations_per_sample, uint16_t(1));
            float dt_sub = dt / num_sub_iterations;

            for (uint8_t i = 0; i < num_sub_iterations; i++) {
                sim.update(dt_sub, f_in);
            }

            comm_manager.calc_final_position(sim.get_x(), x_contact_point);

            const PositionMode pmode = config_manager.get_position_mode();
            const bool secondary = (pmode == POSITION_MODE_FETCH_PRIMARY || pmode == POSITION_MODE_FETCH_PRIMARY_MIRRORED);
            sec_lead = 0.0f;
            if (secondary && axis_cfg->servo_continuous_steps) {
                const AxisID primary = config_manager.get_primary_axis_for_fetch();
                float xp = 0.0f;
                uint8_t left = 0;
                bool got = comm_manager.pop_position(primary, xp, left);
                while (got && left > 1) {  // more than one in reserve: drop the older
                    got = comm_manager.pop_position(primary, xp, left);
                    sec_dropped++;
                }
                if (got) {
                    const float xf = (pmode == POSITION_MODE_FETCH_PRIMARY_MIRRORED) ? config_manager.get_x_contact_point_center_2x() - xp : xp;
                    if (sec_valid) sec_step = 0.75f * sec_step + 0.25f * (xf - sec_out);
                    sec_out = xf;
                    sec_valid = true;
                    sec_bridged = 0;
                } else if (sec_valid && sec_bridged < 3) {
                    sec_out += sec_step;  // queue empty: carry the motion on
                    sec_bridged++;
                    sec_extrapolated++;
                }
                if (sec_valid) x_contact_point = sec_out;
            } else {
                sec_valid = false;
            }
            if (secondary) {
                const float oldest = sec_hist[sec_hist_i];  // written 4 loops ago
                sec_hist[sec_hist_i] = x_contact_point;
                sec_hist_i = (sec_hist_i + 1) & 3;
                if (sec_hist_n < 4) sec_hist_n++;
                if (axis_cfg->linked_lookahead_us > 0 && sec_hist_n >= 4) {
                    const float v_per_sample = (x_contact_point - oldest) * 0.25f;
                    sec_lead = v_per_sample * ((float)axis_cfg->linked_lookahead_us / 960.0f);  // 960 us per sample
                }
            } else {
                sec_hist_n = 0;
            }
        }
        const uint32_t t_loop_phys = micros();

        // SyncVib position delta — added in contact frame post-calc_final_position
        // (own_position is dropped on the floor for non-primary axes, so the
        // delta cannot be injected upstream). For subtractive axes the contact
        // frame is mirrored, so a positive sample in local sim convention must
        // be applied with inverted sign — same flip pattern as
        // calc_input_force_sum. Cached on ConfigManager at config-update time.
        // send_force_and_position broadcasts the un-vibrated x_contact_point.
        float vib_sign = config_manager.is_subtractive_axis() ? -1.0f : 1.0f;
        float x_contact_servo = x_contact_point + vib_sign * sim.get_x_vib() + sec_lead;

        x_sled = config_manager.calc_sled_position(x_contact_servo);

        config_manager.release_config_semaphore();
        const uint32_t t_loop_sled = micros();

        if (axis_cfg->servo_continuous_steps) {
            deferred_x_sled = x_sled;  // sent at the start of the next iteration
            deferred_move_valid = true;
        } else {
            servo->move_to(x_sled);
            deferred_move_valid = false;
        }
        const uint32_t t_loop_servo = micros();

        // #define DEBUG_FILTER
        if (debug_flags & DEBUG_INFO_0_LOADCELL_READING) {
            static uint16_t loop_cnt = 0;
            static RTDebugOutput<9> rt_debug_filter({"raw", "flt", "f_in", "f_contact_point", "f_sum", "a", "v", "x", "x_sled"});
            loop_cnt++;
            if (loop_cnt >= 20) {
                loop_cnt = 0;
                rt_debug_filter.offer_data(
                    {load_cell_reading, filtered_reading, f_in, f_contact_point, sim.get_f_sum(), sim.get_a(), sim.get_v(), x_contact_point, x_sled});
            }
        }

        comm_manager.send_force_and_position(f_contact_point, x_contact_point);

        // Plan 32 debug stream: one 0x780+axis frame right after F&P (same TX
        // FIFO, so the gateway always sees F&P n before raw n). Non-blocking.
        if (comm_manager.debug_raw_enabled()) {
            float raw = load_cell->last_unfiltered_kg();
            if (axis_cfg->b_loadcell_inverted) raw = -raw;  // same sign as load_cell_reading
            comm_manager.send_debug_raw(raw, filtered_reading, prev_loop_us);
        }

        {
            const uint32_t t_loop_end = micros();
            prev_loop_us = t_loop_end - t_loop0;
            ls.done++;
            acc(ls.sum_adc, ls.max_adc, t_loop_adc - t_loop_adc0);
            acc(ls.sum_can, ls.max_can, t_loop_can1 - t_loop_can0);
            acc(ls.sum_phys, ls.max_phys, t_loop_phys - t_loop_can1);
            // "rest" = filter/static balance before CAN + sled/servo/broadcast after physics
            acc(ls.sum_rest, ls.max_rest, (t_loop_can0 - t_loop_adc) + (t_loop_end - t_loop_phys));
            acc(ls.sum_flt, ls.max_flt, t_loop_can0 - t_loop_adc);
            acc(ls.sum_sled, ls.max_sled, t_loop_sled - t_loop_phys);
            acc(ls.sum_servo, ls.max_servo, (t_loop_servo - t_loop_sled) + t_deferred_move);  // either place
            acc(ls.sum_tx, ls.max_tx, t_loop_end - t_loop_servo);
            {
                const uint32_t total = t_loop_end - t_loop0;
                if (total > ls.max_total) ls.max_total_at_us = esp_timer_get_time();
                if (total > 5000) ls.long_loops++;
                acc(ls.sum_total, ls.max_total, total);
            }
            const int64_t now_us = esp_timer_get_time();
            if (ls.window_start_us == 0) ls.window_start_us = now_us;
            const uint64_t window = (uint64_t)(now_us - ls.window_start_us);
            if (loop_report_requested && window > 0) {
                loop_report_requested = false;
                const uint32_t n = ls.done ? ls.done : 1;
                LogOutput::printf("Loop %lu.%lus: %luHz miss %lu sem %lu | us avg/max adc %lu/%lu can %lu/%lu phys %lu/%lu rest %lu/%lu tot %lu/%lu",
                                  (unsigned long)(window / 1000000), (unsigned long)(window / 100000 % 10), (unsigned long)((uint64_t)ls.done * 1000000 / window),
                                  (unsigned long)ls.missed, (unsigned long)ls.sem_skip,
                                  (unsigned long)(ls.sum_adc / n), (unsigned long)ls.max_adc,
                                  (unsigned long)(ls.sum_can / n), (unsigned long)ls.max_can,
                                  (unsigned long)(ls.sum_phys / n), (unsigned long)ls.max_phys,
                                  (unsigned long)(ls.sum_rest / n), (unsigned long)ls.max_rest,
                                  (unsigned long)(ls.sum_total / n), (unsigned long)ls.max_total);
                // second line: LogMessage.msg is limited to 140 characters
                LogOutput::printf("Loop rest: us avg/max flt %lu/%lu sled %lu/%lu servo %lu/%lu tx %lu/%lu | lc rej %lu | >5ms %lu, max @%lus up | x br/dr %lu/%lu f %lu/%lu",
                                  (unsigned long)(ls.sum_flt / n), (unsigned long)ls.max_flt,
                                  (unsigned long)(ls.sum_sled / n), (unsigned long)ls.max_sled,
                                  (unsigned long)(ls.sum_servo / n), (unsigned long)ls.max_servo,
                                  (unsigned long)(ls.sum_tx / n), (unsigned long)ls.max_tx,
                                  (unsigned long)(load_cell ? load_cell->rejected_count() : 0), (unsigned long)ls.long_loops,
                                  (unsigned long)(ls.max_total_at_us / 1000000), (unsigned long)sec_extrapolated,
                                  (unsigned long)sec_dropped, (unsigned long)comm_manager.partner_force_bridged(),
                                  (unsigned long)comm_manager.partner_force_dropped());
                {
                    int32_t drift = 0, drift_ref = 0, drift_max = 0;
                    uint32_t drift_checks = 0;
                    if (servo && servo->get_step_drift(drift, drift_ref, drift_max, drift_checks)) {
                        LogOutput::printf("Servo: step drift %+ld (max |%ld|, vs filtered ref %+ld) over %lu standstill checks since lock-in",
                                          (long)drift, (long)drift_max, (long)drift_ref, (unsigned long)drift_checks);
                    }
                }
                ls = LoopStats{};
                ls.window_start_us = now_us;
            }
        }

        if (debug_flags & DEBUG_INFO_0_CYCLE_TIMER) {
            timer_pu.bump_end();
        }
    }
}

void on_ffb_action(const FFBAction &ffb_action) {
    if (ffb_action.which_function == FFBAction_flight_ffb_tag) {
        const FunctionConfig *function_cfg = config_manager.get_function_config();
        if (function_cfg) {
            float friction_ffb = function_cfg->friction + max(0.0f, ffb_action.function.flight_ffb.k_friction);
            friction.set_f(max(function_cfg->friction, friction_ffb));
        }
    }
    IFunction *active_function = config_manager.get_active_function();
    if (active_function) {
        active_function->on_ffb_action(ffb_action);
    }
}

void on_dds_sync(uint8_t dds_index, float phase, float hz) {
    IFunction *active_function = config_manager.get_active_function();
    if (active_function) {
        active_function->on_dds_sync(dds_index, phase, hz);
    }
}

void on_axis_action(const AxisAction &axis_action, CommChannel comm_channel) {
    switch (axis_action.which_action) {
        case AxisAction_restart_tag:
            if (servo) servo->pause();
            ESP.restart();
            break;
        case AxisAction_debug_flags_tag:
            debug_flags = axis_action.action.debug_flags;
            break;
        case AxisAction_report_loop_timing_tag:
            loop_report_requested = true;
            break;
        case AxisAction_start_static_balance_calibration_tag:
            function_elements.disable();
            static_balancer.start_calibration(config_manager.get_x_contact_point_min(), config_manager.get_x_contact_point_max(),
                                              /*step_mm=*/0.0f, StaticBalancer::k_default_min_settle_ms, comm_channel);
            break;
        case AxisAction_start_homing_tag:
            if (servo) {
                servo->home();
            }
            break;
        default:
            break;
    }
}

// True while OTA has switched the servo torque off (see on_ota_state_change).
static bool ota_torque_off = false;

void on_ota_state_change(bool ota_active) {
    // Free core 1 for the duration of OTA. PhysicsTask (prio 10, pinned core 1)
    // otherwise keeps spinning its loop even with the servo paused, and under the
    // added WiFi/lwIP load it starves IDLE1 long enough to trip the task watchdog
    // -> TASK_WDT reboot mid-download (the OTA "flakiness"). Suspending it lets
    // IDLE1 run and feed the WDT. vTaskSuspend/Resume are not nested, so repeated
    // active-state transitions are harmless; a single resume undoes it.
    if (ota_active) {
        if (physics_task_handle) {
            // Unsubscribe from the task WDT before suspending: a suspended task
            // can't reset its watchdog and would otherwise trip it during OTA.
            esp_task_wdt_delete(physics_task_handle);
            vTaskSuspend(physics_task_handle);
        }
        if (servo) {
            servo->pause();
            // Torque OFF for the whole OTA (Plan 31 §6.1 decision). With the physics
            // task suspended the drive gets no step pulses and would otherwise HOLD
            // its last position energized for the ~30 s download -- fighting a hand
            // or foot on the control, and drawing holding current while the board
            // runs WiFi. Nothing gains from holding: a successful update reboots and
            // re-homes anyway.
            if (servo->get_state() == Servo::State::Enabled) {
                if (servo->disable()) {
                    ota_torque_off = true;
                    LogOutput::printf("OTA: servo torque off for the update");
                } else {
                    LogOutput::printf("OTA: could not switch servo torque off, holding position");
                }
            }
        }
    } else {
        if (servo) {
            servo->resume();
            if (ota_torque_off) {
                // OTA ended WITHOUT a reboot (failed / declined / aborted). The
                // control may have been moved by hand while unpowered, so the old
                // position can't be trusted: re-enable and re-home, exactly what a
                // reboot after a successful update would do.
                ota_torque_off = false;
                if (servo->enable()) {
                    servo->home();
                    LogOutput::printf("OTA: ended without update, servo re-enabled, re-homing");
                } else {
                    LogOutput::printf("OTA: ended without update, servo re-enable FAILED (power-cycle the axis)");
                }
            }
        }
        if (physics_task_handle) {
            vTaskResume(physics_task_handle);
            esp_task_wdt_add(physics_task_handle);
        }
    }
}
