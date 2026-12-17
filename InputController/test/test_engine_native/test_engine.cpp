// InputElements engine + validation, on the host (pio test -e native).
// Config-level tests (proto codec, MD500 default vs. the old grip firmware) are
// in test_config_native.

#include <math.h>
#include <string.h>
#include <unity.h>

#include "InputElements.h"
#include "fake_hal.h"

using namespace ie;

namespace {

const BoardPolicy kAllPins{~(uint64_t)0};

// A small valid config built directly in engine form: 2 pins, 1 AS5600 on
// bus 0 -> X, threshold, button maps, a hat.
void base_config(Config &c) {
    memset(&c, 0, sizeof(c));
    c.has_identity = true;
    strcpy(c.identity.product_name, "Test");
    c.identity.pid = 0x8231;

    c.i2c_bus_count = 1;
    c.i2c_buses[0] = {0, 1, 2, 100000, true};

    c.digital_pin_count = 2;
    c.digital_pins[0] = {1, 8, PULL_UP, true, 5};
    c.digital_pins[1] = {2, 9, PULL_UP, true, 5};

    c.as5600_count = 1;
    c.as5600[0] = {10, 0, false, 512};

    c.axis_proc_count = 1;
    c.axis_procs[0] = {20, 10, 0, CAL_AUTO, 0, 0, false, 0.0f, 0.0f};

    c.threshold_button_count = 1;
    c.threshold_buttons[0] = {20, 0.75f, 0.73f, 4};

    c.button_map_count = 2;
    c.button_maps[0] = {{true, 1, 0}, 0, false};
    c.button_maps[1] = {{true, 2, 0}, 1, false};
}

void expect_error(const Config &c, Error e, const char *field) {
    ValidationResult r;
    TEST_ASSERT_FALSE(validate(c, kAllPins, r));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)e, (uint32_t)r.error);
    TEST_ASSERT_EQUAL_STRING(field, r.field);
    TEST_ASSERT_TRUE(strlen(r.reason) > 0);
}

Config cfg;
Engine engine;

}  // namespace

void setUp() { base_config(cfg); }
void tearDown() {}

// ---- Validation ------------------------------------------------------------------

void test_base_config_is_valid() {
    ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(validate(cfg, kAllPins, r), r.reason);
}

void test_identity_rules() {
    cfg.identity.pid = 0x822F;
    expect_error(cfg, Error::IDENTITY_INVALID, "identity.pid");
    cfg.identity.pid = 0x8240;
    expect_error(cfg, Error::IDENTITY_INVALID, "identity.pid");
    cfg.identity.pid = 0x823F;
    cfg.identity.product_name[0] = '\0';
    expect_error(cfg, Error::IDENTITY_INVALID, "identity.product_name");
    strcpy(cfg.identity.product_name, "Gr\xC3\xBC" "n");  // UTF-8 umlaut: not ASCII
    expect_error(cfg, Error::IDENTITY_INVALID, "identity.product_name");
    memset(cfg.identity.product_name, 'A', kProductNameMaxLen);
    cfg.identity.product_name[kProductNameMaxLen] = '\0';
    ValidationResult r;
    TEST_ASSERT_TRUE(validate(cfg, kAllPins, r));  // 48 chars is the limit, inclusive
    cfg.has_identity = false;
    expect_error(cfg, Error::IDENTITY_INVALID, "identity");
}

void test_board_policy_rejects_pin() {
    BoardPolicy no_pin9{kAllPins.allowed_pins & ~((uint64_t)1 << 9)};
    ValidationResult r;
    TEST_ASSERT_FALSE(validate(cfg, no_pin9, r));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)Error::PIN_NOT_ALLOWED, (uint32_t)r.error);
    TEST_ASSERT_EQUAL_STRING("digital_pins[1].pin", r.field);
    cfg.digital_pins[1].pin = 64;  // not a GPIO at all
    expect_error(cfg, Error::PIN_NOT_ALLOWED, "digital_pins[1].pin");
}

void test_pin_used_twice() {
    cfg.digital_pins[1].pin = 2;  // the I2C SCL
    expect_error(cfg, Error::PIN_IN_USE, "digital_pins[1].pin");
    base_config(cfg);
    cfg.i2c_buses[0].scl = 1;  // SDA == SCL
    expect_error(cfg, Error::PIN_IN_USE, "i2c_buses[0].scl");
}

void test_ids() {
    cfg.digital_pins[1].id = 1;
    expect_error(cfg, Error::DUPLICATE_ID, "digital_pins[1].id");
    base_config(cfg);
    cfg.axis_procs[0].id = 10;  // same as the AS5600
    expect_error(cfg, Error::DUPLICATE_ID, "axis_procs[0].id");
    base_config(cfg);
    cfg.as5600[0].id = 0;
    expect_error(cfg, Error::OUT_OF_RANGE, "as5600[0].id");
}

void test_i2c_rules() {
    cfg.i2c_bus_count = 3;
    expect_error(cfg, Error::TOO_MANY, "i2c_buses");
    base_config(cfg);
    cfg.i2c_buses[0].bus = 2;
    expect_error(cfg, Error::OUT_OF_RANGE, "i2c_buses[0].bus");
    base_config(cfg);
    cfg.i2c_bus_count = 2;
    cfg.i2c_buses[1] = {0, 3, 4, 100000, true};
    expect_error(cfg, Error::CONFLICT, "i2c_buses[1].bus");
    base_config(cfg);
    cfg.i2c_buses[0].freq_hz = 0;
    expect_error(cfg, Error::OUT_OF_RANGE, "i2c_buses[0].freq_hz");
}

void test_as5600_rules() {
    cfg.as5600_count = 2;
    cfg.as5600[1] = {11, 0, false, 512};
    expect_error(cfg, Error::CONFLICT, "as5600[1].bus");  // fixed address: one per bus
    cfg.as5600[1].bus = 1;                                // bus 1 not defined
    expect_error(cfg, Error::BAD_REFERENCE, "as5600[1].bus");
    cfg.i2c_bus_count = 2;
    cfg.i2c_buses[1] = {1, 3, 4, 100000, true};
    ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(validate(cfg, kAllPins, r), r.reason);  // two sensors, two buses: fine
    cfg.as5600[1].max_step = 2048;                                   // >= half scale: wrap ambiguous
    expect_error(cfg, Error::OUT_OF_RANGE, "as5600[1].max_step");
}

void test_axis_rules() {
    cfg.axis_proc_count = 2;
    cfg.axis_procs[1] = {21, 10, 0, CAL_AUTO, 0, 0, false, 0, 0};
    expect_error(cfg, Error::CONFLICT, "axis_procs[1].output_axis");  // two writers on X
    cfg.axis_procs[1].output_axis = 8;
    expect_error(cfg, Error::OUT_OF_RANGE, "axis_procs[1].output_axis");
    cfg.axis_procs[1].output_axis = 7;
    cfg.axis_procs[1].source = 1;  // a digital pin
    expect_error(cfg, Error::BAD_REFERENCE, "axis_procs[1].source");
    cfg.axis_procs[1].source = 10;
    cfg.axis_procs[1].calibration = CAL_STORED;
    cfg.axis_procs[1].stored_span = 0;
    expect_error(cfg, Error::OUT_OF_RANGE, "axis_procs[1].stored_span");
    cfg.axis_procs[1].stored_span = 1000;
    cfg.axis_procs[1].stored_min = 4096;
    expect_error(cfg, Error::OUT_OF_RANGE, "axis_procs[1].stored_min");
    cfg.axis_procs[1].stored_min = 4000;
    ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(validate(cfg, kAllPins, r), r.reason);
    cfg.axis_procs[1].deadzone_low = NAN;
    expect_error(cfg, Error::OUT_OF_RANGE, "axis_procs[1].deadzone_low");
    cfg.axis_procs[1].deadzone_low = 0.5f;
    cfg.axis_procs[1].deadzone_high = 0.5f;
    expect_error(cfg, Error::OUT_OF_RANGE, "axis_procs[1].deadzone_low");
}

void test_button_and_threshold_rules() {
    cfg.button_maps[1].output_button = 128;
    expect_error(cfg, Error::OUT_OF_RANGE, "button_maps[1].output_button");
    base_config(cfg);
    cfg.button_maps[1].source.bit = 1;  // a pin has one channel
    expect_error(cfg, Error::BAD_REFERENCE, "button_maps[1].source.bit");
    base_config(cfg);
    cfg.button_maps[1].source.source = 10;  // the AS5600 is not digital
    expect_error(cfg, Error::BAD_REFERENCE, "button_maps[1].source.source");
    base_config(cfg);
    cfg.button_maps[1].source.present = false;
    expect_error(cfg, Error::BAD_REFERENCE, "button_maps[1].source");
    base_config(cfg);
    cfg.button_maps[1].output_button = 0;  // OR with button_maps[0]: allowed
    ValidationResult r;
    TEST_ASSERT_TRUE(validate(cfg, kAllPins, r));
    base_config(cfg);
    cfg.threshold_buttons[0].source = 10;
    expect_error(cfg, Error::BAD_REFERENCE, "threshold_buttons[0].source");
    base_config(cfg);
    cfg.threshold_buttons[0].on = 1.5f;
    expect_error(cfg, Error::OUT_OF_RANGE, "threshold_buttons[0].on");
}

void test_hat_rules() {
    cfg.hat_map_count = 1;
    cfg.hat_maps[0] = {{false, 0, 0}, {false, 0, 0}, {false, 0, 0}, {false, 0, 0}, 0};
    expect_error(cfg, Error::BAD_REFERENCE, "hat_maps[0]");
    cfg.hat_maps[0].up = {true, 1, 0};
    ValidationResult r;
    TEST_ASSERT_TRUE(validate(cfg, kAllPins, r));  // partial hats are allowed
    cfg.hat_maps[0].output_hat = 2;
    expect_error(cfg, Error::OUT_OF_RANGE, "hat_maps[0].output_hat");
    cfg.hat_maps[0].output_hat = 1;
    cfg.hat_map_count = 2;
    cfg.hat_maps[1] = cfg.hat_maps[0];
    expect_error(cfg, Error::CONFLICT, "hat_maps[1].output_hat");
}

// ---- Shift-register chains --------------------------------------------------------

namespace {

// The GripReader / Warthog settings, 3 bytes, on GPIO 12/13/14, bits 0..23 ->
// buttons 8..31 (clear of base_config's buttons 0, 1 and threshold 4).
void add_chain(Config &c, uint32_t bytes = 3) {
    c.shift_chain_count = 1;
    c.shift_chains[0] = {30, 12, 13, 14, bytes, 500000, 0, 3, true, true};
    for (uint32_t bit = 0; bit < bytes * 8; bit++) {
        c.button_maps[c.button_map_count++] = {{true, 30, bit}, 8 + bit, false};
    }
}

// Ticks with the given wire bytes on host 0.
void tick_with(FakeHal &hal, const uint8_t *wire, int n = 1) {
    memcpy(hal.chain[0], wire, 4);
    for (int i = 0; i < n; i++) {
        engine.tick();
        hal.now_ms += 4;
    }
}

}  // namespace

void test_shift_chain_rules() {
    add_chain(cfg);
    ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(validate(cfg, kAllPins, r), r.reason);

    // Defaults by 0 are valid (proto3 has no field defaults).
    cfg.shift_chains[0].freq_hz = 0;
    cfg.shift_chains[0].debounce_polls = 0;
    TEST_ASSERT_TRUE(validate(cfg, kAllPins, r));

    base_config(cfg);
    add_chain(cfg);
    cfg.shift_chains[0].id = 0;
    expect_error(cfg, Error::OUT_OF_RANGE, "shift_chains[0].id");
    cfg.shift_chains[0].id = 10;  // the AS5600's
    expect_error(cfg, Error::DUPLICATE_ID, "as5600[0].id");
    cfg.shift_chains[0].id = 1;  // a digital pin's
    expect_error(cfg, Error::DUPLICATE_ID, "shift_chains[0].id");
    cfg.shift_chains[0].id = 30;

    // Pins: exclusive against every other element, I2C included, and each other.
    cfg.shift_chains[0].sck = 8;
    expect_error(cfg, Error::PIN_IN_USE, "shift_chains[0].sck");
    cfg.shift_chains[0].sck = 12;
    cfg.shift_chains[0].miso = 1;  // I2C SDA
    expect_error(cfg, Error::PIN_IN_USE, "shift_chains[0].miso");
    cfg.shift_chains[0].miso = 12;  // = sck
    expect_error(cfg, Error::PIN_IN_USE, "shift_chains[0].miso");
    cfg.shift_chains[0].miso = 13;
    cfg.shift_chains[0].cs = 2;  // I2C SCL
    expect_error(cfg, Error::PIN_IN_USE, "shift_chains[0].cs");
    cfg.shift_chains[0].cs = 64;
    expect_error(cfg, Error::PIN_NOT_ALLOWED, "shift_chains[0].cs");
    cfg.shift_chains[0].cs = 14;
    ValidationResult rp;
    const BoardPolicy no14{~((uint64_t)1 << 14)};
    TEST_ASSERT_FALSE(validate(cfg, no14, rp));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)Error::PIN_NOT_ALLOWED, (uint32_t)rp.error);
    TEST_ASSERT_EQUAL_STRING("shift_chains[0].cs", rp.field);

    // Ranges.
    cfg.shift_chains[0].bytes = 0;
    expect_error(cfg, Error::OUT_OF_RANGE, "shift_chains[0].bytes");
    cfg.shift_chains[0].bytes = 5;
    expect_error(cfg, Error::OUT_OF_RANGE, "shift_chains[0].bytes");
    cfg.shift_chains[0].bytes = 3;
    cfg.shift_chains[0].freq_hz = 99999;
    expect_error(cfg, Error::OUT_OF_RANGE, "shift_chains[0].freq_hz");
    cfg.shift_chains[0].freq_hz = 4000001;
    expect_error(cfg, Error::OUT_OF_RANGE, "shift_chains[0].freq_hz");
    cfg.shift_chains[0].freq_hz = 4000000;
    TEST_ASSERT_TRUE(validate(cfg, kAllPins, r));
    cfg.shift_chains[0].spi_mode = 4;
    expect_error(cfg, Error::OUT_OF_RANGE, "shift_chains[0].spi_mode");
    cfg.shift_chains[0].spi_mode = 3;
    cfg.shift_chains[0].debounce_polls = 51;
    expect_error(cfg, Error::OUT_OF_RANGE, "shift_chains[0].debounce_polls");
    cfg.shift_chains[0].debounce_polls = 50;
    TEST_ASSERT_TRUE(validate(cfg, kAllPins, r));

    // Channel references: bit must exist in the chain (3 bytes = bits 0..23).
    size_t last = cfg.button_map_count - 1;
    TEST_ASSERT_EQUAL_UINT32(23, cfg.button_maps[last].source.bit);
    cfg.button_maps[last].source.bit = 24;
    expect_error(cfg, Error::BAD_REFERENCE, "button_maps[25].source.bit");
    cfg.shift_chains[0].bytes = 4;  // now bit 24 exists
    TEST_ASSERT_TRUE(validate(cfg, kAllPins, r));
    cfg.hat_map_count = 1;
    cfg.hat_maps[0] = {{true, 30, 31}, {true, 30, 32}, {false, 0, 0}, {false, 0, 0}, 0};
    expect_error(cfg, Error::BAD_REFERENCE, "hat_maps[0].right.bit");
    cfg.hat_maps[0].right.bit = 0;
    TEST_ASSERT_TRUE(validate(cfg, kAllPins, r));
    // An AxisProc can't take a digital source.
    cfg.axis_procs[0].source = 30;
    expect_error(cfg, Error::BAD_REFERENCE, "axis_procs[0].source");
    cfg.axis_procs[0].source = 10;

    // Two chains (one per SPI controller) are fine, a third is not.
    cfg.shift_chain_count = 2;
    cfg.shift_chains[1] = {31, 15, 16, 17, 1, 0, 0, 0, true, true};
    TEST_ASSERT_TRUE_MESSAGE(validate(cfg, kAllPins, r), r.reason);
    cfg.shift_chains[1].cs = 14;  // chain 0's CS
    expect_error(cfg, Error::PIN_IN_USE, "shift_chains[1].cs");
    cfg.shift_chains[1].cs = 17;
    cfg.shift_chains[1].id = 30;
    expect_error(cfg, Error::DUPLICATE_ID, "shift_chains[1].id");
    cfg.shift_chains[1].id = 31;
    cfg.shift_chain_count = 3;
    expect_error(cfg, Error::TOO_MANY, "shift_chains");
}

void test_shift_chain_mask_bit_order() {
    // Channel n = bit (7 - n % 8) of byte n / 8: MSB of byte 0 is channel 0.
    const uint8_t b[4] = {0x80, 0x01, 0x40, 0x00};
    TEST_ASSERT_EQUAL_HEX32((1u << 0) | (1u << 15) | (1u << 17), shift_chain_mask(b, 3));
    const uint8_t all[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    TEST_ASSERT_EQUAL_HEX32(0x000000FF, shift_chain_mask(all, 1));
    TEST_ASSERT_EQUAL_HEX32(0xFFFFFFFF, shift_chain_mask(all, 4));
}

void test_shift_chain_hal_and_lifecycle() {
    add_chain(cfg);
    cfg.shift_chain_count = 2;
    cfg.shift_chains[1] = {31, 15, 16, 17, 2, 0, 2, 0, true, true};
    ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(validate(cfg, kAllPins, r), r.reason);
    FakeHal hal;
    engine.begin(cfg, hal);
    // Chain i on SPI controller i, pins as configured.
    TEST_ASSERT_TRUE(hal.spi_up[0] && hal.spi_up[1]);
    TEST_ASSERT_EQUAL_UINT8(12, hal.spi_sck[0]);
    TEST_ASSERT_EQUAL_UINT8(13, hal.spi_miso[0]);
    TEST_ASSERT_EQUAL_UINT8(14, hal.spi_cs[0]);
    TEST_ASSERT_EQUAL_UINT8(17, hal.spi_cs[1]);
    engine.tick();
    // GripReader's transaction: 500 kHz, MODE0, 5 us settle, one byte per register.
    TEST_ASSERT_EQUAL_INT(2, hal.spi_reads);  // one read per chain per tick
    TEST_ASSERT_EQUAL_UINT32(500000, hal.last_freq[0]);
    TEST_ASSERT_EQUAL_UINT8(0, hal.last_mode[0]);
    TEST_ASSERT_EQUAL_UINT32(5, hal.last_settle_us[0]);
    TEST_ASSERT_EQUAL_UINT8(14, hal.last_read_cs[0]);
    TEST_ASSERT_EQUAL(3, hal.last_len[0]);
    // freq_hz 0 = 500 kHz; the mode is passed through.
    TEST_ASSERT_EQUAL_UINT32(500000, hal.last_freq[1]);
    TEST_ASSERT_EQUAL_UINT8(2, hal.last_mode[1]);
    TEST_ASSERT_EQUAL(2, hal.last_len[1]);

    // A new config without chains stops both controllers and frees the pins.
    base_config(cfg);
    engine.begin(cfg, hal);
    TEST_ASSERT_FALSE(hal.spi_up[0] || hal.spi_up[1]);
    TEST_ASSERT_FALSE(hal.configured[12] || hal.configured[13] || hal.configured[14] || hal.configured[17]);
    engine.end();
}

void test_shift_chain_active_low_and_bit_order() {
    add_chain(cfg);
    FakeHal hal;
    engine.begin(cfg, hal);
    const Outputs &o = engine.outputs();
    // Active low: 0 on the wire = pressed. Channel 0 (MSB of byte 0), channel 9
    // (bit 6 of byte 1) and channel 23 (LSB of byte 2).
    const uint8_t wire[4] = {0x7F, 0xBF, 0xFE, 0x00};
    tick_with(hal, wire, 3);
    for (uint32_t ch = 0; ch < 24; ch++) {
        bool expect = (ch == 0 || ch == 9 || ch == 23);
        TEST_ASSERT_EQUAL_MESSAGE(expect, o.button(8 + ch), "channel");
    }
    TEST_ASSERT_EQUAL_HEX32((1u << 0) | (1u << 9) | (1u << 23),
                            shift_chain_mask(engine.shift_chain_state(0).stable, 3));
    TEST_ASSERT_EQUAL_HEX32(0x00FFFFFF & ~((1u << 0) | (1u << 9) | (1u << 23)),
                            shift_chain_mask(engine.shift_chain_state(0).bus, 3));

    // Active high: the same wire bytes now mean "everything else pressed".
    base_config(cfg);
    add_chain(cfg);
    cfg.shift_chains[0].active_low = false;
    engine.begin(cfg, hal);
    const uint8_t one[4] = {0x80, 0x00, 0x01, 0x00};
    tick_with(hal, one, 3);
    for (uint32_t ch = 0; ch < 24; ch++) {
        TEST_ASSERT_EQUAL_MESSAGE(ch == 0 || ch == 23, o.button(8 + ch), "active high channel");
    }
    engine.end();
}

void test_shift_chain_debounce_three_polls() {
    add_chain(cfg);
    FakeHal hal;
    engine.begin(cfg, hal);
    const Outputs &o = engine.outputs();
    const uint8_t idle[4] = {0xFF, 0xFF, 0xFF, 0};
    const uint8_t press0[4] = {0x7F, 0xFF, 0xFF, 0};
    tick_with(hal, idle, 3);
    tick_with(hal, press0, 2);
    TEST_ASSERT_FALSE(o.button(8));  // 2 differing reads: not yet
    tick_with(hal, idle);            // one agreeing read restarts the count
    tick_with(hal, press0, 2);
    TEST_ASSERT_FALSE(o.button(8));
    tick_with(hal, press0);
    TEST_ASSERT_TRUE(o.button(8));  // 3rd consecutive
    tick_with(hal, idle, 2);
    TEST_ASSERT_TRUE(o.button(8));
    tick_with(hal, idle);
    TEST_ASSERT_FALSE(o.button(8));

    // debounce_polls 0 = 3; 1 = follow every read.
    base_config(cfg);
    add_chain(cfg);
    cfg.shift_chains[0].debounce_polls = 1;
    engine.begin(cfg, hal);
    tick_with(hal, press0);
    TEST_ASSERT_TRUE(o.button(8));
    tick_with(hal, idle);
    TEST_ASSERT_FALSE(o.button(8));
    cfg.shift_chains[0].debounce_polls = 0;
    engine.begin(cfg, hal);
    tick_with(hal, press0, 2);
    TEST_ASSERT_FALSE(o.button(8));
    tick_with(hal, press0);
    TEST_ASSERT_TRUE(o.button(8));
    engine.end();
}

void test_shift_chain_all_zero_disconnect() {
    add_chain(cfg);
    FakeHal hal;
    engine.begin(cfg, hal);
    const Outputs &o = engine.outputs();
    const uint8_t some[4] = {0x0F, 0xF0, 0x55, 0};
    const uint8_t unplugged[4] = {0, 0, 0, 0};
    tick_with(hal, some, 3);
    TEST_ASSERT_TRUE(o.button(8) && o.button(8 + 12) && o.button(8 + 16));
    // All-zero read (MISO floating low) = unplugged: everything released, after
    // the same 3-poll debounce as GripReader -- not "everything pressed".
    tick_with(hal, unplugged, 2);
    TEST_ASSERT_TRUE(o.button(8));
    tick_with(hal, unplugged);
    for (uint32_t ch = 0; ch < 24; ch++) TEST_ASSERT_FALSE(o.button(8 + ch));
    tick_with(hal, unplugged, 50);
    for (uint32_t ch = 0; ch < 24; ch++) TEST_ASSERT_FALSE(o.button(8 + ch));
    TEST_ASSERT_EQUAL_HEX32(0, shift_chain_mask(engine.shift_chain_state(0).bus, 3));

    // Only ALL bytes zero count: one non-zero byte is a real read.
    const uint8_t partial[4] = {0x00, 0x00, 0x01, 0};
    tick_with(hal, partial, 3);
    TEST_ASSERT_TRUE(o.button(8) && o.button(8 + 22));
    TEST_ASSERT_FALSE(o.button(8 + 23));

    // Without the rule an all-zero read is taken literally.
    base_config(cfg);
    add_chain(cfg);
    cfg.shift_chains[0].disconnect_on_all_zero = false;
    engine.begin(cfg, hal);
    tick_with(hal, unplugged, 3);
    for (uint32_t ch = 0; ch < 24; ch++) TEST_ASSERT_TRUE(o.button(8 + ch));
    engine.end();
}

void test_shift_chain_drives_hat_and_buttons_or() {
    add_chain(cfg, 1);
    // Channels 0..3 as a hat, channel 4 also ORed onto pin 8's button 0.
    cfg.hat_map_count = 1;
    cfg.hat_maps[0] = {{true, 30, 0}, {true, 30, 1}, {true, 30, 2}, {true, 30, 3}, 0};
    cfg.button_maps[cfg.button_map_count++] = {{true, 30, 4}, 0, false};
    ValidationResult r;
    TEST_ASSERT_TRUE_MESSAGE(validate(cfg, kAllPins, r), r.reason);
    FakeHal hal;
    engine.begin(cfg, hal);
    const Outputs &o = engine.outputs();
    const uint8_t up_right_b4[4] = {(uint8_t)~0xC8, 0, 0, 0};  // channels 0, 1, 4 pressed
    tick_with(hal, up_right_b4, 3);
    TEST_ASSERT_EQUAL_INT16(45, o.hats[0]);
    TEST_ASSERT_TRUE(o.button(0));  // via the chain; pin 8 is released
    TEST_ASSERT_FALSE(engine.digital_stable_mask() & 1);
    const uint8_t idle[4] = {0xFF, 0, 0, 0};
    tick_with(hal, idle, 3);
    TEST_ASSERT_EQUAL_INT16(kHatCentered, o.hats[0]);
    TEST_ASSERT_FALSE(o.button(0));
    engine.end();
}

// ---- Processing ------------------------------------------------------------------

void test_hat_degrees_all_combinations() {
    // index bits: up=1 right=2 down=4 left=8
    const int16_t expected[16] = {-1, 0, 90, 45, 180, -1, 135, 90, 270, 315, -1, 0, 225, 270, 180, -1};
    for (int i = 0; i < 16; i++) {
        int16_t got = hat_degrees(i & 1, i & 2, i & 4, i & 8);
        TEST_ASSERT_EQUAL_INT16_MESSAGE(expected[i], got, "hat combination");
    }
}

void test_threshold_rising_and_falling() {
    ThresholdState s;
    ThresholdButtonCfg rising{20, 0.75f, 0.73f, 0};
    TEST_ASSERT_FALSE(threshold_update(s, rising, 0.749f));
    TEST_ASSERT_TRUE(threshold_update(s, rising, 0.75f));
    TEST_ASSERT_TRUE(threshold_update(s, rising, 0.731f));  // inside the band: stays on
    TEST_ASSERT_TRUE(threshold_update(s, rising, 0.73f));
    TEST_ASSERT_FALSE(threshold_update(s, rising, 0.7299f));

    ThresholdState f;
    ThresholdButtonCfg falling{20, 0.10f, 0.12f, 0};
    TEST_ASSERT_FALSE(threshold_update(f, falling, 0.5f));
    TEST_ASSERT_TRUE(threshold_update(f, falling, 0.10f));
    TEST_ASSERT_TRUE(threshold_update(f, falling, 0.12f));
    TEST_ASSERT_FALSE(threshold_update(f, falling, 0.121f));
}

void test_engine_buttons_or_invert_and_rest() {
    cfg.button_map_count = 3;
    cfg.button_maps[2] = {{true, 2, 0}, 0, true};  // inverted pin 9 also onto button 0
    cfg.hat_map_count = 1;
    cfg.hat_maps[0] = {{true, 1, 0}, {true, 2, 0}, {false, 0, 0}, {false, 0, 0}, 1};
    FakeHal hal;
    engine.begin(cfg, hal);
    TEST_ASSERT_TRUE(hal.configured[8] && hal.configured[9]);
    TEST_ASSERT_EQUAL_UINT32(PULL_UP, hal.pull[8]);

    // Nothing pressed: button 0 is on through the inverted map only.
    for (int i = 0; i < 3; i++, hal.now_ms += 4) engine.tick();
    const Outputs &o = engine.outputs();
    TEST_ASSERT_TRUE(o.button(0));
    TEST_ASSERT_FALSE(o.button(1));
    TEST_ASSERT_EQUAL_INT16(kHatCentered, o.hats[0]);
    TEST_ASSERT_EQUAL_INT16(kHatCentered, o.hats[1]);
    for (size_t a = 1; a < kAxisCount; a++) TEST_ASSERT_EQUAL_UINT16(kAxisRest, o.axes[a]);  // unused axes rest

    // Press both (active low).
    hal.level[8] = false;
    hal.level[9] = false;
    for (int i = 0; i < 3; i++, hal.now_ms += 4) engine.tick();
    TEST_ASSERT_TRUE(o.button(0));  // pin 8 via map 0
    TEST_ASSERT_TRUE(o.button(1));
    TEST_ASSERT_EQUAL_INT16(45, o.hats[1]);  // up + right
    TEST_ASSERT_EQUAL_UINT32(0x3, engine.digital_stable_mask());

    engine.end();
    TEST_ASSERT_FALSE(hal.configured[8] || hal.configured[9]);
    TEST_ASSERT_FALSE(hal.bus_up[0]);
    TEST_ASSERT_FALSE(engine.running());
}

void test_engine_debounce() {
    FakeHal hal;
    engine.begin(cfg, hal);
    hal.level[8] = false;  // press at t=0
    engine.tick();
    TEST_ASSERT_FALSE(engine.outputs().button(0));
    hal.now_ms = 4;
    engine.tick();
    TEST_ASSERT_FALSE(engine.outputs().button(0));  // 4 ms < 5 ms
    hal.now_ms = 8;
    engine.tick();
    TEST_ASSERT_TRUE(engine.outputs().button(0));
    hal.level[8] = true;  // bounce
    hal.now_ms = 12;
    engine.tick();
    hal.level[8] = false;
    hal.now_ms = 16;
    engine.tick();
    TEST_ASSERT_TRUE(engine.outputs().button(0));  // never committed the release
    engine.end();
}

void test_axis_wrap_glitch_error_and_threshold() {
    FakeHal hal;
    engine.begin(cfg, hal);
    // Travel 4000 -> 4095 -> 0 -> 200 across the seam: continuous 4000..4296.
    // The first sample only seeds the frame (as in the grip firmware), so the
    // observed range starts at the second one: 4050..4296.
    const uint16_t sweep[] = {4000, 4050, 4095, 10, 100, 200};
    for (uint16_t a : sweep) {
        hal.angle[0] = a;
        engine.tick();
        hal.now_ms += 4;
    }
    const AxisProcState &s = engine.axis_proc_state(0);
    TEST_ASSERT_EQUAL_INT32(4050, s.observed_min);
    TEST_ASSERT_EQUAL_INT32(4296, s.observed_max);
    TEST_ASSERT_EQUAL_UINT16(65535, engine.outputs().axes[0]);
    TEST_ASSERT_TRUE(engine.outputs().button(4));  // travel 1.0 >= 0.75

    // Glitch: a 1000-count jump is ignored, output holds.
    hal.angle[0] = 1200;
    engine.tick();
    TEST_ASSERT_EQUAL_INT32(4296, s.accumulated);
    TEST_ASSERT_EQUAL_UINT16(65535, engine.outputs().axes[0]);

    // Read error: holds too.
    hal.angle[0] = 100;
    hal.fail_next_read[0] = true;
    engine.tick();
    TEST_ASSERT_FALSE(engine.as5600_state(0).read_ok);
    TEST_ASSERT_EQUAL_UINT16(65535, engine.outputs().axes[0]);
    engine.tick();  // next read succeeds: 100 is the continuous 4196
    TEST_ASSERT_EQUAL_INT32(4196, s.accumulated);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)lroundf(float(146) / float(246) * 65535), engine.outputs().axes[0]);
    TEST_ASSERT_FALSE(engine.outputs().button(4));  // 0.59 < 0.73
    engine.end();
}

void test_axis_invert_deadzone_and_sensor_invert() {
    cfg.axis_procs[0].calibration = CAL_STORED;
    cfg.axis_procs[0].stored_min = 1000;
    cfg.axis_procs[0].stored_span = 1000;
    cfg.axis_procs[0].invert = true;
    cfg.axis_procs[0].deadzone_low = 0.1f;
    cfg.axis_procs[0].deadzone_high = 0.1f;
    cfg.as5600[0].max_step = 2047;  // allow the big test steps below
    FakeHal hal;
    engine.begin(cfg, hal);
    hal.angle[0] = 1250;  // t = 0.25 -> inverted 0.75 -> (0.75-0.1)/0.8 = 0.8125
    engine.tick();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8125f, engine.axis_proc_state(0).last_travel);
    hal.angle[0] = 1950;  // inverted 0.05 -> inside the low deadzone
    engine.tick();
    TEST_ASSERT_EQUAL_UINT16(0, engine.outputs().axes[0]);
    engine.end();

    // Sensor invert: raw' = 4095 - raw before anything else.
    base_config(cfg);
    cfg.as5600[0].invert = true;
    engine.begin(cfg, hal);
    hal.angle[0] = 95;
    engine.tick();
    TEST_ASSERT_EQUAL_INT32(4000, engine.axis_proc_state(0).accumulated);
    engine.end();
}

void test_calibration_reset_measure_adopt() {
    FakeHal hal;
    engine.begin(cfg, hal);
    int32_t min_abs = 0, span = 0;
    TEST_ASSERT_FALSE(engine.measured_calibration(0, min_abs, span));  // no travel yet
    const uint16_t sweep[] = {4000, 4095, 100, 200};
    for (uint16_t a : sweep) {
        hal.angle[0] = a;
        engine.tick();
    }
    TEST_ASSERT_TRUE(engine.measured_calibration(0, min_abs, span));
    TEST_ASSERT_EQUAL_INT32(4095, min_abs);  // first sample only seeds the frame
    TEST_ASSERT_EQUAL_INT32(201, span);
    uint16_t before = engine.outputs().axes[0];
    engine.adopt_stored_calibration(0, min_abs, span);
    engine.tick();  // same angle: no jump after adopting
    TEST_ASSERT_EQUAL_UINT16(before, engine.outputs().axes[0]);
    TEST_ASSERT_TRUE(engine.axis_proc_state(0).stored);
    TEST_ASSERT_EQUAL_UINT32(CAL_STORED, engine.config().axis_procs[0].calibration);
    TEST_ASSERT_FALSE(engine.measured_calibration(0, min_abs, span));  // stored: nothing to measure

    // Over-travel now saturates instead of growing.
    hal.angle[0] = 400;
    engine.tick();
    TEST_ASSERT_EQUAL_UINT16(65535, engine.outputs().axes[0]);
    TEST_ASSERT_EQUAL_INT32(4296, engine.axis_proc_state(0).observed_max);

    // Reset: back to auto, range regrows from the next sample.
    TEST_ASSERT_FALSE(engine.reset_calibration(99));
    TEST_ASSERT_TRUE(engine.reset_calibration(20));
    engine.tick();
    TEST_ASSERT_FALSE(engine.axis_proc_state(0).stored);
    TEST_ASSERT_EQUAL_UINT16(32768, engine.outputs().axes[0]);  // t = 0.5 until it moves
    engine.end();
}

void test_diagnostics_only_on_request() {
    FakeHal hal;
    hal.agc[0] = 64;
    hal.status[0] = 0x20;
    engine.begin(cfg, hal);
    engine.tick();
    TEST_ASSERT_EQUAL_INT(1, hal.reads);  // one RAW ANGLE read per tick, nothing else
    engine.read_diagnostics();
    TEST_ASSERT_EQUAL_UINT8(64, engine.as5600_state(0).agc);
    TEST_ASSERT_EQUAL_UINT8(0x20, engine.as5600_state(0).status);
    engine.end();
}

void test_not_started_engine_reports_rest() {
    // Safe mode never calls begin(): the HID report must still be at rest.
    static Engine idle;
    idle.tick();
    const Outputs &o = idle.outputs();
    for (size_t h = 0; h < kHatCount; h++) TEST_ASSERT_EQUAL_INT16(kHatCentered, o.hats[h]);
    for (size_t a = 0; a < kAxisCount; a++) TEST_ASSERT_EQUAL_UINT16(kAxisRest, o.axes[a]);
    for (size_t n = 0; n < kButtonCount; n++) TEST_ASSERT_FALSE(o.button(n));
    TEST_ASSERT_FALSE(idle.running());
}

void test_begin_replaces_running_config() {
    FakeHal hal;
    engine.begin(cfg, hal);
    Config other;
    base_config(other);
    other.digital_pin_count = 1;
    other.button_map_count = 1;
    other.digital_pins[0].pin = 12;
    engine.begin(other, hal);
    // Old pins released, new one configured: a runtime apply leaves nothing behind.
    TEST_ASSERT_FALSE(hal.configured[8]);
    TEST_ASSERT_FALSE(hal.configured[9]);
    TEST_ASSERT_TRUE(hal.configured[12]);
    TEST_ASSERT_TRUE(hal.bus_up[0]);
    engine.end();
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_base_config_is_valid);
    RUN_TEST(test_identity_rules);
    RUN_TEST(test_board_policy_rejects_pin);
    RUN_TEST(test_pin_used_twice);
    RUN_TEST(test_ids);
    RUN_TEST(test_i2c_rules);
    RUN_TEST(test_as5600_rules);
    RUN_TEST(test_axis_rules);
    RUN_TEST(test_button_and_threshold_rules);
    RUN_TEST(test_hat_rules);
    RUN_TEST(test_shift_chain_rules);
    RUN_TEST(test_shift_chain_mask_bit_order);
    RUN_TEST(test_shift_chain_hal_and_lifecycle);
    RUN_TEST(test_shift_chain_active_low_and_bit_order);
    RUN_TEST(test_shift_chain_debounce_three_polls);
    RUN_TEST(test_shift_chain_all_zero_disconnect);
    RUN_TEST(test_shift_chain_drives_hat_and_buttons_or);
    RUN_TEST(test_hat_degrees_all_combinations);
    RUN_TEST(test_threshold_rising_and_falling);
    RUN_TEST(test_engine_buttons_or_invert_and_rest);
    RUN_TEST(test_engine_debounce);
    RUN_TEST(test_axis_wrap_glitch_error_and_threshold);
    RUN_TEST(test_axis_invert_deadzone_and_sensor_invert);
    RUN_TEST(test_calibration_reset_measure_adopt);
    RUN_TEST(test_diagnostics_only_on_request);
    RUN_TEST(test_not_started_engine_reports_rest);
    RUN_TEST(test_begin_replaces_running_config);
    return UNITY_END();
}
