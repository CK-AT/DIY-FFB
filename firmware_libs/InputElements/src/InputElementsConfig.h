#pragma once

// Config and output types of the input element engine (Plan 30 §3).
//
// These mirror proto/diy_input_controller.proto field for field, but are plain
// structs: firmware_libs carries no protobuf types (firmware_libs/README.md),
// so each firmware translates its decoded message into this form. Every value
// that comes off the wire keeps its full wire width (uint32_t / int32_t /
// float) so a bad value is caught by validate() rather than silently
// truncated on the way in.
//
// Platform-independent: native-tested in InputController/test.

#include <stddef.h>
#include <stdint.h>

namespace ie {

// ---- Limits ------------------------------------------------------------------
// List limits match the nanopb max_count options in
// proto/diy_input_controller.options. HID slot counts are the fixed descriptor
// (Plan 30 §4): the same superset on every controller.
static constexpr size_t kMaxI2cBuses = 2;  // the S3 has two I2C controllers
static constexpr size_t kMaxDigitalPins = 24;
static constexpr size_t kMaxAs5600 = 2;  // fixed address 0x36: one per bus
static constexpr size_t kMaxShiftChains = 2;
static constexpr size_t kMaxAxisProcs = 8;
static constexpr size_t kMaxThresholdButtons = 16;
static constexpr size_t kMaxButtonMaps = 128;
static constexpr size_t kMaxHatMaps = 2;

static constexpr size_t kButtonCount = 128;
static constexpr size_t kButtonBytes = kButtonCount / 8;
static constexpr size_t kHatCount = 2;
static constexpr size_t kAxisCount = 8;

static constexpr uint16_t kAxisMin = 0;
static constexpr uint16_t kAxisMax = 65535;
// Rest value of an axis no processor writes (and of an AxisProc before its
// first good sample): the centre, as the grip firmware reported before.
static constexpr uint16_t kAxisRest = (kAxisMin + kAxisMax) / 2;
static constexpr int16_t kHatCentered = -1;

// USB identity limits (Plan 30 §5.1).
static constexpr uint32_t kPidMin = 0x8230;
static constexpr uint32_t kPidMax = 0x823F;
static constexpr size_t kProductNameMaxLen = 48;

// AS5600: fixed I2C address, 12-bit angle.
static constexpr uint8_t kAs5600Address = 0x36;
static constexpr int32_t kAs5600Counts = 4096;

// ---- Element configs -----------------------------------------------------------
enum Pull : uint32_t { PULL_NONE = 0, PULL_UP = 1, PULL_DOWN = 2 };
enum CalibrationMode : uint32_t { CAL_AUTO = 0, CAL_STORED = 1 };

struct Identity {
    char product_name[kProductNameMaxLen + 1];
    uint32_t pid;
};

struct I2cBusCfg {
    uint32_t bus;
    uint32_t sda;
    uint32_t scl;
    uint32_t freq_hz;
    bool internal_pullups;
};

struct DigitalPinCfg {
    uint32_t id;
    uint32_t pin;
    uint32_t pull;  // Pull
    bool active_low;
    uint32_t debounce_ms;
};

struct As5600Cfg {
    uint32_t id;
    uint32_t bus;
    bool invert;
    uint32_t max_step;
};

// Phase 2 (Plan 30 §3.1). Carried through so validate() can reject it by name.
struct ShiftChainCfg {
    uint32_t id;
    uint32_t sck;
    uint32_t miso;
    uint32_t cs;
    uint32_t bytes;
    uint32_t freq_hz;
    uint32_t spi_mode;
    uint32_t debounce_polls;
    bool active_low;
    bool disconnect_on_all_zero;
};

// A digital channel: element id + bit. present=false = not wired (HatMap
// directions may be left out); it then never reads as pressed.
struct ChannelRef {
    bool present;
    uint32_t source;
    uint32_t bit;
};

struct AxisProcCfg {
    uint32_t id;
    uint32_t source;
    uint32_t output_axis;
    uint32_t calibration;  // CalibrationMode
    int32_t stored_min;
    int32_t stored_span;
    bool invert;
    float deadzone_low;
    float deadzone_high;
};

struct ThresholdButtonCfg {
    uint32_t source;  // AxisProc id
    float on;
    float off;
    uint32_t output_button;
};

struct ButtonMapCfg {
    ChannelRef source;
    uint32_t output_button;
    bool invert;
};

struct HatMapCfg {
    ChannelRef up;
    ChannelRef right;
    ChannelRef down;
    ChannelRef left;
    uint32_t output_hat;
};

// Counts are size_t so an over-long list from a buggy translator is caught by
// validate() (TOO_MANY) rather than indexing past the arrays.
struct Config {
    bool has_identity;
    Identity identity;
    size_t i2c_bus_count;
    I2cBusCfg i2c_buses[kMaxI2cBuses];
    size_t digital_pin_count;
    DigitalPinCfg digital_pins[kMaxDigitalPins];
    size_t as5600_count;
    As5600Cfg as5600[kMaxAs5600];
    size_t shift_chain_count;
    ShiftChainCfg shift_chains[kMaxShiftChains];
    size_t axis_proc_count;
    AxisProcCfg axis_procs[kMaxAxisProcs];
    size_t threshold_button_count;
    ThresholdButtonCfg threshold_buttons[kMaxThresholdButtons];
    size_t button_map_count;
    ButtonMapCfg button_maps[kMaxButtonMaps];
    size_t hat_map_count;
    HatMapCfg hat_maps[kMaxHatMaps];
};

// ---- Outputs -------------------------------------------------------------------
// What one tick produces: the full HID report content. The app copies it into
// the joystick; the engine never touches USB.
struct Outputs {
    uint8_t buttons[kButtonBytes];  // button n = bit (n % 8) of byte n / 8
    int16_t hats[kHatCount];        // degrees 0..315 in 45 steps, kHatCentered = released
    uint16_t axes[kAxisCount];      // X Y Z Rx Ry Rz Rudder Throttle

    bool button(size_t n) const { return n < kButtonCount && (buttons[n / 8] >> (n % 8)) & 1; }
};

}  // namespace ie
