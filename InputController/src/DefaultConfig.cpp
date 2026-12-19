#include "DefaultConfig.h"

#include <string.h>

namespace defaults {

namespace {

// Values of the old GripController/include/GripConfig.h, kept verbatim.
constexpr uint8_t kButtonPins[] = {8, 9, 10, 11};
constexpr uint32_t kButtonDebounceMs = 5;
constexpr uint32_t kI2cSda = 1;
constexpr uint32_t kI2cScl = 2;
// 100 kHz for margin: the grip runs without external I2C pull-ups (on the
// ESP32's weak internal ones), where 400 kHz risks glitchy reads.
constexpr uint32_t kI2cFreqHz = 100000;
constexpr uint32_t kMaxAngleStep = 512;
// Virtual axis button: ON at 75 % of travel, OFF below 75 % - 2 % hysteresis.
// 0.73f == 0.75f - 0.02f in float, so the switch points are bit-identical to
// the grip's AXIS_BUTTON_THRESHOLD / AXIS_BUTTON_HYSTERESIS (checked in the
// native tests).
constexpr float kAxisButtonOn = 0.75f;
constexpr float kAxisButtonOff = 0.73f;

constexpr uint32_t kDefaultPid = 0x8230;
constexpr const char *kDefaultProduct = "DIY-FFB-Grip-MD500-Collective";

constexpr int32_t kAs5600Counts = 4096;

}  // namespace

void identity(InputControllerIdentity &out) {
    out = InputControllerIdentity_init_zero;
    strncpy(out.product_name, kDefaultProduct, sizeof(out.product_name) - 1);
    out.pid = kDefaultPid;
}

void md500_collective(InputControllerConfig &out) {
    out = InputControllerConfig_init_zero;

    out.has_identity = true;
    identity(out.identity);

    out.i2c_buses_count = 1;
    out.i2c_buses[0].bus = 0;
    out.i2c_buses[0].sda = kI2cSda;
    out.i2c_buses[0].scl = kI2cScl;
    out.i2c_buses[0].freq_hz = kI2cFreqHz;
    out.i2c_buses[0].internal_pullups = true;

    // Physical buttons first, in BUTTON_PINS order = HID button index.
    out.digital_pins_count = sizeof(kButtonPins);
    out.button_maps_count = sizeof(kButtonPins);
    for (uint32_t i = 0; i < sizeof(kButtonPins); i++) {
        InputControllerDigitalPin &p = out.digital_pins[i];
        p.id = kMd500ButtonIdFirst + i;
        p.pin = kButtonPins[i];
        p.pull = INPUT_CONTROLLER_PULL_UP;
        p.active_low = true;
        p.debounce_ms = kButtonDebounceMs;

        InputControllerButtonMap &m = out.button_maps[i];
        m.has_source = true;
        m.source.source = p.id;
        m.source.bit = 0;
        m.output_button = i;
        m.invert = false;
    }

    out.as5600_count = 1;
    out.as5600[0].id = kMd500As5600Id;
    out.as5600[0].bus = 0;
    out.as5600[0].invert = false;
    out.as5600[0].max_step = kMaxAngleStep;

    out.axis_procs_count = 1;
    InputControllerAxisProc &a = out.axis_procs[0];
    a.id = kMd500AxisId;
    a.source = kMd500As5600Id;
    a.output_axis = 0;  // X
    a.calibration = INPUT_CONTROLLER_CALIBRATION_AUTO;
    a.invert = false;  // AXIS_INVERT
    a.deadzone_low = 0.0f;
    a.deadzone_high = 0.0f;

    // The virtual button comes right after the physical ones (HID index 4).
    out.threshold_buttons_count = 1;
    out.threshold_buttons[0].source = kMd500AxisId;
    out.threshold_buttons[0].on = kAxisButtonOn;
    out.threshold_buttons[0].off = kAxisButtonOff;
    out.threshold_buttons[0].output_button = sizeof(kButtonPins);
}

void warthog_grip(InputControllerConfig &out) {
    out = InputControllerConfig_init_zero;

    out.has_identity = true;
    strncpy(out.identity.product_name, "DIY-FFB-Grip-Warthog", sizeof(out.identity.product_name) - 1);
    out.identity.pid = 0x8231;

    // GripReader on PCB 13 (ESP32/src/GripReader.cpp, Main.h HAS_GRIP_SPI):
    // 500 kHz, MODE0, MSB first, 3-poll debounce, inverted, all-zero = unplugged.
    // Written out rather than left at 0 (= the same defaults) so the config
    // reads as what it is in the plugin's editor.
    out.shift_chains_count = 1;
    InputControllerShiftRegChain &c = out.shift_chains[0];
    c.id = kWarthogChainId;
    c.sck = kWarthogSck;
    c.miso = kWarthogMiso;
    c.cs = kWarthogCs;
    c.bytes = kWarthogBytes;
    c.freq_hz = 500000;
    c.spi_mode = 0;
    c.debounce_polls = 3;
    c.active_low = true;
    c.disconnect_on_all_zero = true;

    out.button_maps_count = kWarthogBytes * 8;
    for (uint32_t bit = 0; bit < kWarthogBytes * 8; bit++) {
        InputControllerButtonMap &m = out.button_maps[bit];
        m.has_source = true;
        m.source.source = kWarthogChainId;
        m.source.bit = bit;
        m.output_button = bit;
        m.invert = false;
    }
}

void warthog_s3_devkitc(InputControllerConfig &out) {
    // The S3-Zero example with gateway 2's wiring, identity and debounce.
    warthog_grip(out);

    strncpy(out.identity.product_name, kWarthogDevkitcProduct, sizeof(out.identity.product_name) - 1);
    out.identity.pid = kWarthogDevkitcPid;

    InputControllerShiftRegChain &c = out.shift_chains[0];
    c.cs = kWarthogDevkitcCs;
    c.sck = kWarthogDevkitcSck;
    c.miso = kWarthogDevkitcMiso;
    c.debounce_polls = kWarthogDevkitcDebouncePolls;

    // Buttons stay bit n -> n (joy.cpl 1..24). The FFB firmware put them at
    // 24 + n (joy.cpl 25..48) because its low buttons belonged to the FFB
    // functions. The new PID makes Windows see a new joystick anyway, so every
    // binding has to be redone either way; numbering from 1 costs nothing more.
}

void board_default(board::BuiltinConfig which, InputControllerConfig &out) {
    switch (which) {
        case board::BuiltinConfig::WARTHOG_S3_DEVKITC:
            warthog_s3_devkitc(out);
            return;
        case board::BuiltinConfig::MD500_COLLECTIVE:
        default:
            md500_collective(out);
            return;
    }
}

void board_default_identity(board::BuiltinConfig which, InputControllerIdentity &out) {
    switch (which) {
        case board::BuiltinConfig::WARTHOG_S3_DEVKITC:
            out = InputControllerIdentity_init_zero;
            strncpy(out.product_name, kWarthogDevkitcProduct, sizeof(out.product_name) - 1);
            out.pid = kWarthogDevkitcPid;
            return;
        case board::BuiltinConfig::MD500_COLLECTIVE:
        default:
            identity(out);
            return;
    }
}

bool board_default_migrates_grip(board::BuiltinConfig which) {
    return which == board::BuiltinConfig::MD500_COLLECTIVE;
}

bool apply_grip_calibration(InputControllerConfig &cfg, int32_t min_abs, int32_t span) {
    // The grip only ever saved span > 0 and min in 0..4095 (it stored the
    // absolute angle mod 4096); anything else is not a calibration it wrote.
    if (span <= 0 || min_abs < 0 || min_abs >= kAs5600Counts) return false;
    for (pb_size_t i = 0; i < cfg.axis_procs_count; i++) {
        InputControllerAxisProc &a = cfg.axis_procs[i];
        if (a.id != kMd500AxisId) continue;
        a.calibration = INPUT_CONTROLLER_CALIBRATION_STORED;
        a.stored_min = min_abs;
        a.stored_span = span;
        return true;
    }
    return false;
}

}  // namespace defaults
