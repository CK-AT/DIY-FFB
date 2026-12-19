// Config level, on the host (pio test -e native): the proto codec, the
// built-in MD500 config, the S3-Zero board policy, and -- the phase-1 exit
// criterion in software -- the MD500 config on the element engine against a
// verbatim model of the old GripController loop.

#include <stdio.h>
#include <string.h>
#include <unity.h>

#include "Board.h"
#include "ConfigCodec.h"
#include "DefaultConfig.h"
#include "InputElements.h"
#include "fake_hal.h"
#include "grip_reader_reference.h"
#include "grip_reference.h"
#include "pb_encode.h"

namespace {

InputControllerConfig pb_cfg;
InputControllerConfig pb_cfg2;
InputControllerMessage msg;
InputControllerMessage msg2;
ie::Config el;
ie::Engine engine;
uint8_t buf[codec::kMaxFramePayload + 64];

}  // namespace

void setUp() { defaults::md500_collective(pb_cfg); }
void tearDown() {}

// ---- Built-in config ---------------------------------------------------------------

void test_md500_matches_grip_config() {
    TEST_ASSERT_TRUE(pb_cfg.has_identity);
    TEST_ASSERT_EQUAL_STRING("DIY-FFB-Grip-MD500-Collective", pb_cfg.identity.product_name);
    TEST_ASSERT_EQUAL_UINT32(0x8230, pb_cfg.identity.pid);
    TEST_ASSERT_EQUAL(4, pb_cfg.digital_pins_count);
    const uint32_t pins[] = {8, 9, 10, 11};
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_UINT32(pins[i], pb_cfg.digital_pins[i].pin);
        TEST_ASSERT_TRUE(pb_cfg.digital_pins[i].active_low);
        TEST_ASSERT_EQUAL(INPUT_CONTROLLER_PULL_UP, pb_cfg.digital_pins[i].pull);
        TEST_ASSERT_EQUAL_UINT32(5, pb_cfg.digital_pins[i].debounce_ms);
        TEST_ASSERT_EQUAL_UINT32(pb_cfg.digital_pins[i].id, pb_cfg.button_maps[i].source.source);
        TEST_ASSERT_EQUAL_UINT32(i, pb_cfg.button_maps[i].output_button);
    }
    TEST_ASSERT_EQUAL(1, pb_cfg.i2c_buses_count);
    TEST_ASSERT_EQUAL_UINT32(1, pb_cfg.i2c_buses[0].sda);
    TEST_ASSERT_EQUAL_UINT32(2, pb_cfg.i2c_buses[0].scl);
    TEST_ASSERT_EQUAL_UINT32(100000, pb_cfg.i2c_buses[0].freq_hz);
    TEST_ASSERT_TRUE(pb_cfg.i2c_buses[0].internal_pullups);
    TEST_ASSERT_EQUAL_UINT32(512, pb_cfg.as5600[0].max_step);
    TEST_ASSERT_EQUAL_UINT32(0, pb_cfg.axis_procs[0].output_axis);
    TEST_ASSERT_EQUAL_UINT32(4, pb_cfg.threshold_buttons[0].output_button);
    // The grip switched off at THRESHOLD - HYSTERESIS, computed in float.
    TEST_ASSERT_TRUE(pb_cfg.threshold_buttons[0].on == 0.75f);
    TEST_ASSERT_TRUE(pb_cfg.threshold_buttons[0].off == 0.75f - 0.02f);
}

void test_md500_valid_on_s3_zero() {
    ie::ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg, board::kPolicy, el, r), r.reason);
}

void test_md500_encode_decode_round_trip() {
    size_t len = codec::encode_config(pb_cfg, buf, sizeof(buf));
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_TRUE(len <= InputControllerConfig_size);
    TEST_ASSERT_TRUE(codec::decode_config(buf, len, pb_cfg2));
    // Re-encoding the decoded struct gives the same bytes.
    static uint8_t buf2[sizeof(buf)];
    size_t len2 = codec::encode_config(pb_cfg2, buf2, sizeof(buf2));
    TEST_ASSERT_EQUAL(len, len2);
    TEST_ASSERT_EQUAL_MEMORY(buf, buf2, len);
    TEST_ASSERT_TRUE(codec::same_identity(pb_cfg.identity, pb_cfg2.identity));
    ie::ValidationResult r;
    TEST_ASSERT_TRUE(codec::validate(pb_cfg2, board::kPolicy, el, r));
    TEST_ASSERT_TRUE(el.threshold_buttons[0].off == 0.75f - 0.02f);
}

void test_grip_calibration_migration() {
    TEST_ASSERT_FALSE(defaults::apply_grip_calibration(pb_cfg, 100, 0));
    TEST_ASSERT_FALSE(defaults::apply_grip_calibration(pb_cfg, 4096, 100));
    TEST_ASSERT_EQUAL(INPUT_CONTROLLER_CALIBRATION_AUTO, pb_cfg.axis_procs[0].calibration);
    TEST_ASSERT_TRUE(defaults::apply_grip_calibration(pb_cfg, 4000, 600));
    TEST_ASSERT_EQUAL(INPUT_CONTROLLER_CALIBRATION_STORED, pb_cfg.axis_procs[0].calibration);
    TEST_ASSERT_EQUAL_INT32(4000, pb_cfg.axis_procs[0].stored_min);
    TEST_ASSERT_EQUAL_INT32(600, pb_cfg.axis_procs[0].stored_span);
    ie::ValidationResult r;
    TEST_ASSERT_TRUE(codec::validate(pb_cfg, board::kPolicy, el, r));
}

// ---- Built-in example: Warthog grip -------------------------------------------------------

void test_warthog_valid_on_s3_zero() {
    defaults::warthog_grip(pb_cfg);
    ie::ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg, board::kPolicy, el, r), r.reason);
    TEST_ASSERT_EQUAL(1, el.shift_chain_count);
    const ie::ShiftChainCfg &c = el.shift_chains[0];
    // The PCB-13 GripReader settings.
    TEST_ASSERT_EQUAL_UINT32(3, c.bytes);
    TEST_ASSERT_EQUAL_UINT32(500000, ie::shift_chain_freq_hz(c));
    TEST_ASSERT_EQUAL_UINT32(0, c.spi_mode);
    TEST_ASSERT_EQUAL_UINT32(3, ie::shift_chain_debounce_polls(c));
    TEST_ASSERT_TRUE(c.active_low && c.disconnect_on_all_zero);
    // Dedicated board: pins clear of the MD500's (I2C 1/2, buttons 8..11).
    const uint32_t md500_pins[] = {1, 2, 8, 9, 10, 11};
    for (uint32_t p : md500_pins) {
        TEST_ASSERT_TRUE(c.sck != p && c.miso != p && c.cs != p);
    }
    // bit n -> button n, all 24, nothing else.
    TEST_ASSERT_EQUAL(24, el.button_map_count);
    for (uint32_t bit = 0; bit < 24; bit++) {
        TEST_ASSERT_EQUAL_UINT32(defaults::kWarthogChainId, el.button_maps[bit].source.source);
        TEST_ASSERT_EQUAL_UINT32(bit, el.button_maps[bit].source.bit);
        TEST_ASSERT_EQUAL_UINT32(bit, el.button_maps[bit].output_button);
        TEST_ASSERT_FALSE(el.button_maps[bit].invert);
    }
    TEST_ASSERT_EQUAL(0, el.hat_map_count + el.digital_pin_count + el.as5600_count + el.axis_proc_count +
                             el.threshold_button_count + el.i2c_bus_count);
    // Its own PID, never the MD500's.
    TEST_ASSERT_EQUAL_UINT32(0x8231, el.identity.pid);
}

void test_warthog_encode_decode_round_trip() {
    defaults::warthog_grip(pb_cfg);
    size_t len = codec::encode_config(pb_cfg, buf, sizeof(buf));
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_TRUE(codec::decode_config(buf, len, pb_cfg2));
    static uint8_t buf2[sizeof(buf)];
    size_t len2 = codec::encode_config(pb_cfg2, buf2, sizeof(buf2));
    TEST_ASSERT_EQUAL(len, len2);
    TEST_ASSERT_EQUAL_MEMORY(buf, buf2, len);
    // Every chain field survives the wire.
    const InputControllerShiftRegChain &a = pb_cfg.shift_chains[0];
    const InputControllerShiftRegChain &b = pb_cfg2.shift_chains[0];
    TEST_ASSERT_EQUAL(1, pb_cfg2.shift_chains_count);
    TEST_ASSERT_EQUAL_UINT32(a.id, b.id);
    TEST_ASSERT_EQUAL_UINT32(a.sck, b.sck);
    TEST_ASSERT_EQUAL_UINT32(a.miso, b.miso);
    TEST_ASSERT_EQUAL_UINT32(a.cs, b.cs);
    TEST_ASSERT_EQUAL_UINT32(a.bytes, b.bytes);
    TEST_ASSERT_EQUAL_UINT32(a.freq_hz, b.freq_hz);
    TEST_ASSERT_EQUAL_UINT32(a.spi_mode, b.spi_mode);
    TEST_ASSERT_EQUAL_UINT32(a.debounce_polls, b.debounce_polls);
    TEST_ASSERT_EQUAL(a.active_low, b.active_low);
    TEST_ASSERT_EQUAL(a.disconnect_on_all_zero, b.disconnect_on_all_zero);
    TEST_ASSERT_TRUE(codec::same_identity(pb_cfg.identity, pb_cfg2.identity));
    ie::ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg2, board::kPolicy, el, r), r.reason);

    // And inside a framed envelope, as the plugin sends it.
    msg = InputControllerMessage_init_zero;
    msg.which_payload = InputControllerMessage_config_tag;
    msg.payload.config = pb_cfg;
    size_t flen = codec::encode_frame(msg, buf, sizeof(buf));
    TEST_ASSERT_TRUE(codec::decode_frame(buf, flen, msg2));
    TEST_ASSERT_EQUAL(24, msg2.payload.config.button_maps_count);
    TEST_ASSERT_EQUAL_UINT32(23, msg2.payload.config.button_maps[23].source.bit);
}

void test_shift_chain_forbidden_pins_on_s3_zero() {
    const uint32_t forbidden[] = {0, 3, 19, 20, 21, 26, 32, 45, 46};
    for (uint32_t pin : forbidden) {
        for (int field = 0; field < 3; field++) {
            defaults::warthog_grip(pb_cfg);
            InputControllerShiftRegChain &c = pb_cfg.shift_chains[0];
            uint32_t *target = field == 0 ? &c.sck : (field == 1 ? &c.miso : &c.cs);
            *target = pin;
            ie::ValidationResult r;
            TEST_ASSERT_FALSE(codec::validate(pb_cfg, board::kPolicy, el, r));
            TEST_ASSERT_EQUAL_UINT32((uint32_t)ie::Error::PIN_NOT_ALLOWED, (uint32_t)r.error);
        }
    }
}

// ---- Board policy (S3-Zero) -----------------------------------------------------------

void test_s3_zero_forbidden_pins() {
    const uint32_t forbidden[] = {0, 3, 19, 20, 21, 26, 27, 28, 29, 30, 31, 32, 45, 46};
    for (uint32_t pin : forbidden) {
        defaults::md500_collective(pb_cfg);
        pb_cfg.digital_pins[0].pin = pin;
        ie::ValidationResult r;
        TEST_ASSERT_FALSE(codec::validate(pb_cfg, board::kPolicy, el, r));
        TEST_ASSERT_EQUAL_UINT32((uint32_t)ie::Error::PIN_NOT_ALLOWED, (uint32_t)r.error);
        TEST_ASSERT_EQUAL_STRING("digital_pins[0].pin", r.field);
    }
}

// ---- Board policy + built-in config (ESP32-S3-DevKitC-1) --------------------------------

void test_s3_devkitc_allowed_pins() {
    // Exactly 1, 2, 4..18, 21, 39..42, 47: what InputControllerInfo reports.
    uint64_t expected = 0;
    const uint32_t allowed[] = {1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 39, 40, 41, 42, 47};
    for (uint32_t p : allowed) expected |= board::pin_bit(p);
    TEST_ASSERT_TRUE(board::s3_devkitc::kPolicy.allowed_pins == expected);
}

void test_s3_devkitc_forbidden_pins() {
    // USB, strapping, module flash, octal PSRAM (33..37), RGB LED v1.1 (38) and
    // v1.0 (48), UART0 to the USB-UART bridge (43/44), and the S3's unbonded
    // and out-of-range numbers.
    const uint32_t forbidden[] = {0,  3,  19, 20, 22, 25, 26, 27, 28, 29, 30, 31, 32, 33,
                                  34, 35, 36, 37, 38, 43, 44, 45, 46, 48, 49, 63};
    for (uint32_t pin : forbidden) {
        for (int field = 0; field < 3; field++) {
            defaults::warthog_s3_devkitc(pb_cfg);
            InputControllerShiftRegChain &c = pb_cfg.shift_chains[0];
            uint32_t *target = field == 0 ? &c.sck : (field == 1 ? &c.miso : &c.cs);
            *target = pin;
            ie::ValidationResult r;
            TEST_ASSERT_FALSE(codec::validate(pb_cfg, board::s3_devkitc::kPolicy, el, r));
            TEST_ASSERT_EQUAL_UINT32((uint32_t)ie::Error::PIN_NOT_ALLOWED, (uint32_t)r.error);
        }
    }
    // And a digital pin on the S3-Zero's LED line, which is a free GPIO here.
    defaults::md500_collective(pb_cfg);
    pb_cfg.digital_pins[0].pin = 21;
    ie::ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg, board::s3_devkitc::kPolicy, el, r), r.reason);
    TEST_ASSERT_FALSE(codec::validate(pb_cfg, board::s3_zero::kPolicy, el, r));
}

void test_s3_devkitc_warthog_default() {
    defaults::board_default(board::BuiltinConfig::WARTHOG_S3_DEVKITC, pb_cfg);
    ie::ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg, board::s3_devkitc::kPolicy, el, r), r.reason);
    TEST_ASSERT_EQUAL_STRING("DIY-FFB-HOTAS-Warthog", el.identity.product_name);
    TEST_ASSERT_EQUAL_UINT32(0x8231, el.identity.pid);
    TEST_ASSERT_EQUAL(1, el.shift_chain_count);
    const ie::ShiftChainCfg &c = el.shift_chains[0];
    // Gateway 2's wiring (ESP32/include/Main.h HAS_GRIP_SPI).
    TEST_ASSERT_EQUAL_UINT32(8, c.cs);
    TEST_ASSERT_EQUAL_UINT32(9, c.sck);
    TEST_ASSERT_EQUAL_UINT32(10, c.miso);
    TEST_ASSERT_EQUAL_UINT32(3, c.bytes);
    TEST_ASSERT_EQUAL_UINT32(500000, ie::shift_chain_freq_hz(c));
    TEST_ASSERT_EQUAL_UINT32(0, c.spi_mode);
    // 8 reads x 4 ms ~ the ~33 ms PCB 13 / gateway 2 debounce.
    TEST_ASSERT_EQUAL_UINT32(8, ie::shift_chain_debounce_polls(c));
    TEST_ASSERT_TRUE(c.active_low && c.disconnect_on_all_zero);
    TEST_ASSERT_EQUAL(24, el.button_map_count);
    for (uint32_t bit = 0; bit < 24; bit++) {
        TEST_ASSERT_EQUAL_UINT32(defaults::kWarthogChainId, el.button_maps[bit].source.source);
        TEST_ASSERT_EQUAL_UINT32(bit, el.button_maps[bit].source.bit);
        TEST_ASSERT_EQUAL_UINT32(bit, el.button_maps[bit].output_button);
        TEST_ASSERT_FALSE(el.button_maps[bit].invert);
    }
    TEST_ASSERT_EQUAL(0, el.hat_map_count + el.digital_pin_count + el.as5600_count + el.axis_proc_count +
                             el.threshold_button_count + el.i2c_bus_count);

    // Its identity is the safe-mode identity, and it survives the codec.
    InputControllerIdentity id;
    defaults::board_default_identity(board::BuiltinConfig::WARTHOG_S3_DEVKITC, id);
    TEST_ASSERT_TRUE(codec::same_identity(pb_cfg.identity, id));
    size_t len = codec::encode_config(pb_cfg, buf, sizeof(buf));
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_TRUE(codec::decode_config(buf, len, pb_cfg2));
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg2, board::s3_devkitc::kPolicy, el, r), r.reason);
    TEST_ASSERT_EQUAL_UINT32(8, pb_cfg2.shift_chains[0].debounce_polls);
}

void test_board_defaults() {
    // The S3-Zero keeps the MD500 (and its identity and grip migration); the
    // DevKitC never looks at a `grip` namespace.
    TEST_ASSERT_TRUE(board::s3_zero::kBuiltinConfig == board::BuiltinConfig::MD500_COLLECTIVE);
    TEST_ASSERT_TRUE(board::s3_devkitc::kBuiltinConfig == board::BuiltinConfig::WARTHOG_S3_DEVKITC);
    TEST_ASSERT_TRUE(defaults::board_default_migrates_grip(board::BuiltinConfig::MD500_COLLECTIVE));
    TEST_ASSERT_FALSE(defaults::board_default_migrates_grip(board::BuiltinConfig::WARTHOG_S3_DEVKITC));

    defaults::board_default(board::BuiltinConfig::MD500_COLLECTIVE, pb_cfg2);
    size_t a = codec::encode_config(pb_cfg, buf, sizeof(buf));  // setUp: md500_collective
    static uint8_t buf2[sizeof(buf)];
    size_t b = codec::encode_config(pb_cfg2, buf2, sizeof(buf2));
    TEST_ASSERT_EQUAL(a, b);
    TEST_ASSERT_EQUAL_MEMORY(buf, buf2, a);
    InputControllerIdentity id;
    defaults::board_default_identity(board::BuiltinConfig::MD500_COLLECTIVE, id);
    TEST_ASSERT_TRUE(codec::same_identity(pb_cfg.identity, id));

    // Each board's default validates on its own policy, and the two boards
    // have distinct .ffbota names (the plugin tells firmware apart by them).
    ie::ValidationResult r;
    defaults::board_default(board::s3_zero::kBuiltinConfig, pb_cfg);
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg, board::s3_zero::kPolicy, el, r), r.reason);
    defaults::board_default(board::s3_devkitc::kBuiltinConfig, pb_cfg);
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg, board::s3_devkitc::kPolicy, el, r), r.reason);
    TEST_ASSERT_TRUE(strcmp(board::s3_zero::kBoardName, board::s3_devkitc::kBoardName) != 0);

    // Without a board define (this native build) the S3-Zero is active.
    TEST_ASSERT_TRUE(board::kPolicy.allowed_pins == board::s3_zero::kPolicy.allowed_pins);
    TEST_ASSERT_TRUE(board::kBuiltinConfig == board::BuiltinConfig::MD500_COLLECTIVE);
    TEST_ASSERT_EQUAL_STRING("DIY-FFB-InputController-S3-Zero", board::kBoardName);
}

// ---- Wire format -----------------------------------------------------------------------

void test_frame_round_trip_and_crc() {
    msg = InputControllerMessage_init_zero;
    msg.which_payload = InputControllerMessage_config_tag;
    msg.payload.config = pb_cfg;
    size_t len = codec::encode_frame(msg, buf, sizeof(buf));
    TEST_ASSERT_TRUE(len > 2);
    TEST_ASSERT_TRUE(codec::decode_frame(buf, len, msg2));
    TEST_ASSERT_EQUAL(InputControllerMessage_config_tag, msg2.which_payload);
    TEST_ASSERT_EQUAL_STRING(pb_cfg.identity.product_name, msg2.payload.config.identity.product_name);
    buf[3] ^= 0x01;  // any flipped bit fails the CRC
    TEST_ASSERT_FALSE(codec::decode_frame(buf, len, msg2));

    // An empty request (just the oneof tag) still frames and decodes.
    msg = InputControllerMessage_init_zero;
    msg.which_payload = InputControllerMessage_get_config_tag;
    len = codec::encode_frame(msg, buf, sizeof(buf));
    TEST_ASSERT_TRUE(codec::decode_frame(buf, len, msg2));
    TEST_ASSERT_EQUAL(InputControllerMessage_get_config_tag, msg2.which_payload);
}

void test_full_config_fits_frame_buffer() {
    // Every list at max_count with large values: the worst case the device must
    // hold in one frame (the RX buffer is sized from InputControllerMessage_size).
    pb_cfg = InputControllerConfig_init_zero;
    pb_cfg.has_identity = true;
    memset(pb_cfg.identity.product_name, 'N', 48);
    pb_cfg.identity.pid = 0x823F;
    pb_cfg.button_maps_count = ie::kMaxButtonMaps;
    for (size_t i = 0; i < ie::kMaxButtonMaps; i++) {
        pb_cfg.button_maps[i].has_source = true;
        pb_cfg.button_maps[i].source.source = 0xFFFFFFFF;
        pb_cfg.button_maps[i].source.bit = 0xFFFFFFFF;
        pb_cfg.button_maps[i].output_button = 0xFFFFFFFF;
        pb_cfg.button_maps[i].invert = true;
    }
    pb_cfg.digital_pins_count = ie::kMaxDigitalPins;
    pb_cfg.threshold_buttons_count = ie::kMaxThresholdButtons;
    pb_cfg.axis_procs_count = ie::kMaxAxisProcs;
    for (size_t i = 0; i < ie::kMaxAxisProcs; i++) pb_cfg.axis_procs[i].stored_min = -1;  // 10-byte varint
    pb_cfg.shift_chains_count = ie::kMaxShiftChains;
    for (size_t i = 0; i < ie::kMaxShiftChains; i++) {
        InputControllerShiftRegChain &c = pb_cfg.shift_chains[i];
        c.id = c.sck = c.miso = c.cs = c.bytes = c.freq_hz = c.spi_mode = c.debounce_polls = 0xFFFFFFFF;
        c.active_low = c.disconnect_on_all_zero = true;
    }
    msg = InputControllerMessage_init_zero;
    msg.which_payload = InputControllerMessage_config_tag;
    msg.payload.config = pb_cfg;
    size_t len = codec::encode_frame(msg, buf, codec::kMaxFramePayload);
    TEST_ASSERT_TRUE(len > 0);
    TEST_ASSERT_TRUE(len <= codec::kMaxFramePayload);
}

void test_decode_rejects_too_many_elements() {
    // 129 button maps on the wire: nanopb's max_count must stop it before it
    // can reach the engine.
    InputControllerButtonMap one = InputControllerButtonMap_init_zero;
    one.has_source = true;
    one.source.source = 1;
    uint8_t item[32];
    pb_ostream_t os = pb_ostream_from_buffer(item, sizeof(item));
    TEST_ASSERT_TRUE(pb_encode(&os, InputControllerButtonMap_fields, &one));
    size_t item_len = os.bytes_written;
    static uint8_t wire[129 * 40];
    size_t n = 0;
    for (int i = 0; i < 129; i++) {
        wire[n++] = (8 << 3) | 2;  // field 8 (button_maps), length-delimited
        wire[n++] = (uint8_t)item_len;
        memcpy(wire + n, item, item_len);
        n += item_len;
    }
    TEST_ASSERT_FALSE(codec::decode_config(wire, n, pb_cfg));
    TEST_ASSERT_TRUE(codec::decode_config(wire, n - (item_len + 2), pb_cfg));  // 128 is fine
    TEST_ASSERT_EQUAL(128, pb_cfg.button_maps_count);
}

// ---- MD500 on the engine == the old grip firmware ----------------------------------------
//
// Two FakeHals driven with the same inputs (pins with bounces, an AS5600 angle
// random walk across the 0/4095 seam with glitches and read errors). Every tick
// the engine's buttons 0..4 and axis X must equal the reference grip loop's.

namespace {

void drive(FakeHal &a, FakeHal &b, uint32_t now, const bool levels[4], uint16_t angle, bool fail) {
    const uint8_t pins[] = {8, 9, 10, 11};
    FakeHal *both[] = {&a, &b};
    for (FakeHal *h : both) {
        h->now_ms = now;
        for (int i = 0; i < 4; i++) h->level[pins[i]] = levels[i];
        h->angle[0] = angle;
        h->fail_next_read[0] = fail;
    }
}

void run_equivalence(uint32_t seed, bool stored, int32_t stored_min, int32_t stored_span, int ticks) {
    defaults::md500_collective(pb_cfg);
    if (stored) TEST_ASSERT_TRUE(defaults::apply_grip_calibration(pb_cfg, stored_min, stored_span));
    ie::ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg, board::kPolicy, el, r), r.reason);

    FakeHal hal_engine, hal_ref;
    hal_ref.bus_up[0] = true;  // the grip did Wire.begin() in setup()
    grip_ref::Grip ref(hal_ref);
    if (stored) {
        ref.g_have_stored = true;
        ref.g_stored_min_abs = stored_min;
        ref.g_stored_span = stored_span;
    }
    engine.begin(el, hal_engine);

    Lcg rng(seed);
    bool levels[4] = {true, true, true, true};
    int32_t pos = rng.range(0, 4095);
    uint32_t now = 0;
    // Coverage: the run must actually exercise what it compares.
    int threshold_on = 0, threshold_toggles = 0, button_presses = 0, read_errors = 0;
    bool prev_threshold = false;
    for (int t = 0; t < ticks; t++) {
        // Buttons: occasional presses/releases, sometimes a one-tick bounce.
        for (int i = 0; i < 4; i++) {
            if (rng.next() % 50 == 0) levels[i] = !levels[i];
        }
        // Angle: random walk (hand speed), with rare glitches and read errors.
        pos += rng.range(-60, 60);
        uint16_t angle = (uint16_t)(((pos % 4096) + 4096) % 4096);
        uint32_t roll = rng.next() % 200;
        if (roll == 0) angle = (uint16_t)rng.range(0, 4095);  // corrupted read
        bool fail = (roll == 1);
        // Ticks are >= 4 ms apart; the loop gate can also slip to 5.
        now += (rng.next() % 4 == 0) ? 5 : 4;

        drive(hal_engine, hal_ref, now, levels, angle, fail);
        engine.tick();
        ref.tick();

        const ie::Outputs &o = engine.outputs();
        char what[64];
        snprintf(what, sizeof(what), "seed %u tick %d", (unsigned)seed, t);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(ref.x, o.axes[0], what);
        for (int b = 0; b < 5; b++) TEST_ASSERT_EQUAL_MESSAGE(ref.buttons[b], o.button(b), what);
        for (int b = 5; b < 128; b++) TEST_ASSERT_FALSE_MESSAGE(o.button(b), what);
        for (int a = 1; a < 8; a++) TEST_ASSERT_EQUAL_UINT16_MESSAGE(ie::kAxisRest, o.axes[a], what);

        threshold_on += ref.buttons[4];
        threshold_toggles += (ref.buttons[4] != prev_threshold);
        prev_threshold = ref.buttons[4];
        button_presses += ref.buttons[0];
        read_errors += fail;
    }
    TEST_ASSERT_TRUE(threshold_on > 0 && threshold_on < ticks);
    TEST_ASSERT_TRUE(threshold_toggles > 4);
    TEST_ASSERT_TRUE(button_presses > 0 && button_presses < ticks);
    TEST_ASSERT_TRUE(read_errors > 0);

    // The grip's 's' command and save_calibration measure the same range.
    if (!stored) {
        int32_t min_abs = 0, span = 0;
        bool have = engine.measured_calibration(0, min_abs, span);
        ref.save_calibration();
        TEST_ASSERT_EQUAL(ref.g_have_stored, have);
        if (have) {
            TEST_ASSERT_EQUAL_INT32(ref.g_stored_min_abs, min_abs);
            TEST_ASSERT_EQUAL_INT32(ref.g_stored_span, span);
        }
    }
    engine.end();
}

}  // namespace

void test_md500_equals_grip_auto_calibration() {
    for (uint32_t seed = 1; seed <= 8; seed++) run_equivalence(seed, false, 0, 0, 20000);
}

void test_md500_equals_grip_stored_calibration() {
    // Includes a window across the seam (3900 .. 3900 + 700 = 4600 -> 504).
    run_equivalence(11, true, 3900, 700, 20000);
    run_equivalence(12, true, 100, 1500, 20000);
    run_equivalence(13, true, 0, 4095, 20000);
}

// ---- Warthog config on the engine == GripReader on PCB 13 -----------------------------------
//
// The chain gets the same wire bytes as a verbatim GripReader model every tick:
// a grip whose buttons are pressed and released with contact bounce, noisy
// single-bit glitches, unplug periods (all 0x00, as a floating MISO reads) and
// stuck-high reads. Every tick, button n must equal GripReader::isPressed(n).

namespace {

void run_chain_equivalence(uint32_t seed, uint32_t bytes, int ticks) {
    defaults::warthog_grip(pb_cfg);
    // Same config shape for other chain lengths (GripReader takes 1..4).
    pb_cfg.shift_chains[0].bytes = bytes;
    pb_cfg.button_maps_count = bytes * 8;
    for (uint32_t bit = 0; bit < bytes * 8; bit++) {
        pb_cfg.button_maps[bit].has_source = true;
        pb_cfg.button_maps[bit].source.source = defaults::kWarthogChainId;
        pb_cfg.button_maps[bit].source.bit = bit;
        pb_cfg.button_maps[bit].output_button = bit;
    }
    ie::ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(codec::validate(pb_cfg, board::kPolicy, el, r), r.reason);

    FakeHal hal;
    engine.begin(el, hal);
    grip_reader_ref::GripReader ref;
    ref.setup((uint8_t)bytes);

    Lcg rng(seed);
    const uint32_t nbits = bytes * 8;
    bool held[32] = {};   // the switch positions (pressed = true)
    int unplugged = 0;    // remaining ticks of an unplug period
    int presses = 0, releases_by_unplug = 0, filtered_glitches = 0;
    bool prev[32] = {};
    for (int t = 0; t < ticks; t++) {
        // Switches change now and then.
        for (uint32_t b = 0; b < nbits; b++) {
            if (rng.next() % 150 == 0) held[b] = !held[b];
        }
        if (unplugged == 0 && rng.next() % 400 == 0) unplugged = rng.range(1, 12);

        uint8_t wire[4] = {};
        if (unplugged > 0) {
            unplugged--;  // all 0x00
        } else {
            for (uint32_t b = 0; b < nbits; b++) {
                bool pressed = held[b];
                // Bounce/noise: a single read of the opposite level.
                if (rng.next() % 40 == 0) pressed = !pressed;
                // Active low on the wire.
                if (!pressed) wire[b / 8] |= (uint8_t)(1u << (7 - b % 8));
            }
            if (rng.next() % 500 == 0) memset(wire, 0xFF, sizeof(wire));  // stuck high: all released
        }
        memcpy(hal.chain[0], wire, sizeof(wire));
        hal.now_ms += 4;
        engine.tick();
        ref.poll(wire);

        const ie::Outputs &o = engine.outputs();
        char what[64];
        snprintf(what, sizeof(what), "seed %u bytes %u tick %d", (unsigned)seed, (unsigned)bytes, t);
        for (uint32_t b = 0; b < nbits; b++) {
            bool want = ref.isPressed((uint8_t)b);
            TEST_ASSERT_EQUAL_MESSAGE(want, o.button(b), what);
            presses += (want && !prev[b]);
            if (!want && prev[b] && unplugged > 0) releases_by_unplug++;
            if (want == prev[b] && held[b] != want) filtered_glitches++;
            prev[b] = want;
        }
        for (uint32_t b = nbits; b < ie::kButtonCount; b++) TEST_ASSERT_FALSE_MESSAGE(o.button(b), what);
        for (size_t h = 0; h < ie::kHatCount; h++) TEST_ASSERT_EQUAL_INT16(ie::kHatCentered, o.hats[h]);
        // The live view reports GripReader's debounced bytes.
        for (uint32_t i = 0; i < bytes; i++) {
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(ref.getRawByte((uint8_t)i), engine.shift_chain_state(0).stable[i], what);
        }
    }
    // Coverage: the run must exercise what it compares.
    TEST_ASSERT_TRUE(presses > 20);
    TEST_ASSERT_TRUE(releases_by_unplug > 0);
    TEST_ASSERT_TRUE(filtered_glitches > 0);
    engine.end();
}

}  // namespace

void test_warthog_equals_grip_reader() {
    for (uint32_t seed = 1; seed <= 6; seed++) run_chain_equivalence(seed, 3, 20000);
}

void test_shift_chain_equals_grip_reader_all_lengths() {
    run_chain_equivalence(21, 1, 20000);
    run_chain_equivalence(22, 2, 20000);
    run_chain_equivalence(24, 4, 20000);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_md500_matches_grip_config);
    RUN_TEST(test_md500_valid_on_s3_zero);
    RUN_TEST(test_md500_encode_decode_round_trip);
    RUN_TEST(test_grip_calibration_migration);
    RUN_TEST(test_s3_zero_forbidden_pins);
    RUN_TEST(test_frame_round_trip_and_crc);
    RUN_TEST(test_full_config_fits_frame_buffer);
    RUN_TEST(test_decode_rejects_too_many_elements);
    RUN_TEST(test_md500_equals_grip_auto_calibration);
    RUN_TEST(test_md500_equals_grip_stored_calibration);
    RUN_TEST(test_warthog_valid_on_s3_zero);
    RUN_TEST(test_warthog_encode_decode_round_trip);
    RUN_TEST(test_shift_chain_forbidden_pins_on_s3_zero);
    RUN_TEST(test_s3_devkitc_allowed_pins);
    RUN_TEST(test_s3_devkitc_forbidden_pins);
    RUN_TEST(test_s3_devkitc_warthog_default);
    RUN_TEST(test_board_defaults);
    RUN_TEST(test_warthog_equals_grip_reader);
    RUN_TEST(test_shift_chain_equals_grip_reader_all_lengths);
    return UNITY_END();
}
