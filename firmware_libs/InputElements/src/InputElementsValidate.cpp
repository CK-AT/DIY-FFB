#include "InputElementsValidate.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

namespace ie {

namespace {

// Wire-value ranges. Wide enough for any sane wiring, narrow enough that a
// value can't make the engine misbehave (e.g. a max_step >= half the AS5600
// scale would make the wrap detection ambiguous).
constexpr uint32_t kI2cFreqMin = 10000;
constexpr uint32_t kI2cFreqMax = 1000000;
constexpr uint32_t kDebounceMaxMs = 1000;
constexpr uint32_t kAs5600MaxStepMax = kAs5600Counts / 2 - 1;
constexpr int32_t kStoredSpanMax = 1 << 24;
constexpr float kDeadzoneSumMax = 0.9f;
// Shift chains. Lower bound: the S3's SPI clock divider bottoms out near
// 78 kHz (80 MHz / 16 / 64). Upper bound: 8x GripReader's proven 500 kHz; MISO
// goes through the GPIO matrix (HSPI has no IO_MUX pins) and, more to the
// point, over a grip cable, so faster buys nothing for a 4 ms tick.
constexpr uint32_t kSpiFreqMin = 100000;
constexpr uint32_t kSpiFreqMax = 4000000;
constexpr uint32_t kSpiModeMax = 3;
// 50 polls = 200 ms at the 4 ms tick; the counters are uint8_t.
constexpr uint32_t kShiftDebouncePollsMax = 50;

bool fail(ValidationResult &r, Error error, const char *reason, const char *field_fmt, ...) {
    r.error = error;
    va_list args;
    va_start(args, field_fmt);
    vsnprintf(r.field, sizeof(r.field), field_fmt, args);
    va_end(args);
    snprintf(r.reason, sizeof(r.reason), "%s", reason);
    return false;
}

// Pins claimed so far, plus the board policy: one place that knows "may this
// element have this pin".
struct PinClaims {
    const BoardPolicy &board;
    uint64_t used = 0;

    Error claim(uint32_t pin) {
        if (!board.pin_allowed(pin)) return Error::PIN_NOT_ALLOWED;
        if ((used >> pin) & 1u) return Error::PIN_IN_USE;
        used |= (uint64_t)1 << pin;
        return Error::OK;
    }
};

const char *pin_reason(Error e) {
    return e == Error::PIN_NOT_ALLOWED ? "pin not usable on this board (USB, strapping, flash/PSRAM, LED or no GPIO)"
                                       : "pin already used by another element";
}

bool unit_interval(float v) { return isfinite(v) && v >= 0.0f && v <= 1.0f; }

bool check_channel(const Config &cfg, const ChannelRef &ref, bool required, ValidationResult &r, const char *list,
                   size_t i, const char *name) {
    if (!ref.present) {
        if (!required) return true;
        return fail(r, Error::BAD_REFERENCE, "channel missing", "%s[%u].%s", list, (unsigned)i, name);
    }
    ElementLookup el = find_element(cfg, ref.source);
    uint32_t channels = digital_channel_count(cfg, el);
    if (channels == 0) {
        return fail(r, Error::BAD_REFERENCE, "source is not a digital input element", "%s[%u].%s.source", list,
                    (unsigned)i, name);
    }
    if (ref.bit >= channels) {
        return fail(r, Error::BAD_REFERENCE, "bit beyond the source's channels", "%s[%u].%s.bit", list, (unsigned)i,
                    name);
    }
    return true;
}

}  // namespace

ElementLookup find_element(const Config &cfg, uint32_t id) {
    ElementLookup el;
    if (id == 0) return el;  // 0 = unset (proto3 default), never a valid id
    for (size_t i = 0; i < cfg.digital_pin_count && i < kMaxDigitalPins; i++) {
        if (cfg.digital_pins[i].id == id) return {ElementKind::DIGITAL_PIN, i};
    }
    for (size_t i = 0; i < cfg.shift_chain_count && i < kMaxShiftChains; i++) {
        if (cfg.shift_chains[i].id == id) return {ElementKind::SHIFT_CHAIN, i};
    }
    for (size_t i = 0; i < cfg.as5600_count && i < kMaxAs5600; i++) {
        if (cfg.as5600[i].id == id) return {ElementKind::AS5600, i};
    }
    for (size_t i = 0; i < cfg.axis_proc_count && i < kMaxAxisProcs; i++) {
        if (cfg.axis_procs[i].id == id) return {ElementKind::AXIS_PROC, i};
    }
    return el;
}

uint32_t digital_channel_count(const Config &cfg, const ElementLookup &el) {
    switch (el.kind) {
        case ElementKind::DIGITAL_PIN:
            return 1;
        case ElementKind::SHIFT_CHAIN:
            return cfg.shift_chains[el.index].bytes * 8;
        default:
            return 0;
    }
}

bool validate_identity(const Identity &identity, ValidationResult &r) {
    if (identity.pid < kPidMin || identity.pid > kPidMax) {
        return fail(r, Error::IDENTITY_INVALID, "PID must be 0x8230..0x823F (InputController block)", "identity.pid");
    }
    size_t len = strnlen(identity.product_name, sizeof(identity.product_name));
    if (len == 0 || len > kProductNameMaxLen) {
        return fail(r, Error::IDENTITY_INVALID, "product name must be 1..48 characters", "identity.product_name");
    }
    // The USB string descriptor callback widens char to UTF-16 one byte at a
    // time, so only plain printable ASCII comes out as the user typed it.
    for (size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)identity.product_name[i];
        if (c < 0x20 || c > 0x7E) {
            return fail(r, Error::IDENTITY_INVALID, "product name must be printable ASCII", "identity.product_name");
        }
    }
    return true;
}

bool validate(const Config &cfg, const BoardPolicy &board, ValidationResult &r) {
    r.clear();

    // ---- Identity ------------------------------------------------------------
    if (!cfg.has_identity) return fail(r, Error::IDENTITY_INVALID, "identity missing", "identity");
    if (!validate_identity(cfg.identity, r)) return false;

    // ---- List sizes (nanopb already enforces these on decode; this guards
    // every other path into the engine) -----------------------------------------
    struct {
        size_t count, max;
        const char *name;
    } const lists[] = {
        {cfg.i2c_bus_count, kMaxI2cBuses, "i2c_buses"},
        {cfg.digital_pin_count, kMaxDigitalPins, "digital_pins"},
        {cfg.as5600_count, kMaxAs5600, "as5600"},
        {cfg.shift_chain_count, kMaxShiftChains, "shift_chains"},
        {cfg.axis_proc_count, kMaxAxisProcs, "axis_procs"},
        {cfg.threshold_button_count, kMaxThresholdButtons, "threshold_buttons"},
        {cfg.button_map_count, kMaxButtonMaps, "button_maps"},
        {cfg.hat_map_count, kMaxHatMaps, "hat_maps"},
    };
    for (const auto &l : lists) {
        if (l.count > l.max) return fail(r, Error::TOO_MANY, "more elements than the firmware supports", "%s", l.name);
    }

    // ---- Element ids: non-zero and unique across all referenceable lists ------
    // find_element returns the FIRST match, so an id is unique iff the lookup
    // lands on the element itself.
    for (size_t i = 0; i < cfg.digital_pin_count; i++) {
        uint32_t id = cfg.digital_pins[i].id;
        if (id == 0) return fail(r, Error::OUT_OF_RANGE, "id must be >= 1", "digital_pins[%u].id", (unsigned)i);
        ElementLookup el = find_element(cfg, id);
        if (el.kind != ElementKind::DIGITAL_PIN || el.index != i) {
            return fail(r, Error::DUPLICATE_ID, "id used by another element", "digital_pins[%u].id", (unsigned)i);
        }
    }
    for (size_t i = 0; i < cfg.shift_chain_count; i++) {
        uint32_t id = cfg.shift_chains[i].id;
        if (id == 0) return fail(r, Error::OUT_OF_RANGE, "id must be >= 1", "shift_chains[%u].id", (unsigned)i);
        ElementLookup el = find_element(cfg, id);
        if (el.kind != ElementKind::SHIFT_CHAIN || el.index != i) {
            return fail(r, Error::DUPLICATE_ID, "id used by another element", "shift_chains[%u].id", (unsigned)i);
        }
    }
    for (size_t i = 0; i < cfg.as5600_count; i++) {
        uint32_t id = cfg.as5600[i].id;
        if (id == 0) return fail(r, Error::OUT_OF_RANGE, "id must be >= 1", "as5600[%u].id", (unsigned)i);
        ElementLookup el = find_element(cfg, id);
        if (el.kind != ElementKind::AS5600 || el.index != i) {
            return fail(r, Error::DUPLICATE_ID, "id used by another element", "as5600[%u].id", (unsigned)i);
        }
    }
    for (size_t i = 0; i < cfg.axis_proc_count; i++) {
        uint32_t id = cfg.axis_procs[i].id;
        if (id == 0) return fail(r, Error::OUT_OF_RANGE, "id must be >= 1", "axis_procs[%u].id", (unsigned)i);
        ElementLookup el = find_element(cfg, id);
        if (el.kind != ElementKind::AXIS_PROC || el.index != i) {
            return fail(r, Error::DUPLICATE_ID, "id used by another element", "axis_procs[%u].id", (unsigned)i);
        }
    }

    PinClaims pins{board};

    // ---- I2C buses -------------------------------------------------------------
    bool bus_defined[kMaxI2cBuses] = {};
    for (size_t i = 0; i < cfg.i2c_bus_count; i++) {
        const I2cBusCfg &b = cfg.i2c_buses[i];
        if (b.bus >= kMaxI2cBuses) return fail(r, Error::OUT_OF_RANGE, "bus must be 0 or 1", "i2c_buses[%u].bus", (unsigned)i);
        if (bus_defined[b.bus]) return fail(r, Error::CONFLICT, "bus defined twice", "i2c_buses[%u].bus", (unsigned)i);
        bus_defined[b.bus] = true;
        Error e = pins.claim(b.sda);
        if (e != Error::OK) return fail(r, e, pin_reason(e), "i2c_buses[%u].sda", (unsigned)i);
        e = pins.claim(b.scl);
        if (e != Error::OK) return fail(r, e, pin_reason(e), "i2c_buses[%u].scl", (unsigned)i);
        if (b.freq_hz < kI2cFreqMin || b.freq_hz > kI2cFreqMax) {
            return fail(r, Error::OUT_OF_RANGE, "freq_hz must be 10000..1000000", "i2c_buses[%u].freq_hz", (unsigned)i);
        }
    }

    // ---- Digital pins ----------------------------------------------------------
    for (size_t i = 0; i < cfg.digital_pin_count; i++) {
        const DigitalPinCfg &p = cfg.digital_pins[i];
        Error e = pins.claim(p.pin);
        if (e != Error::OK) return fail(r, e, pin_reason(e), "digital_pins[%u].pin", (unsigned)i);
        if (p.pull > PULL_DOWN) return fail(r, Error::OUT_OF_RANGE, "unknown pull", "digital_pins[%u].pull", (unsigned)i);
        if (p.debounce_ms > kDebounceMaxMs) {
            return fail(r, Error::OUT_OF_RANGE, "debounce_ms must be 0..1000", "digital_pins[%u].debounce_ms", (unsigned)i);
        }
    }

    // ---- Shift-register chains ---------------------------------------------------
    // Each chain gets its own SPI controller (kMaxShiftChains = controllers), so
    // the only shared resource is pins: all three are exclusive. `bytes` is
    // checked here, before any ChannelRef is resolved against it.
    for (size_t i = 0; i < cfg.shift_chain_count; i++) {
        const ShiftChainCfg &c = cfg.shift_chains[i];
        Error e = pins.claim(c.sck);
        if (e != Error::OK) return fail(r, e, pin_reason(e), "shift_chains[%u].sck", (unsigned)i);
        e = pins.claim(c.miso);
        if (e != Error::OK) return fail(r, e, pin_reason(e), "shift_chains[%u].miso", (unsigned)i);
        e = pins.claim(c.cs);
        if (e != Error::OK) return fail(r, e, pin_reason(e), "shift_chains[%u].cs", (unsigned)i);
        if (c.bytes < 1 || c.bytes > kShiftChainMaxBytes) {
            return fail(r, Error::OUT_OF_RANGE, "bytes must be 1..4", "shift_chains[%u].bytes", (unsigned)i);
        }
        if (c.freq_hz != 0 && (c.freq_hz < kSpiFreqMin || c.freq_hz > kSpiFreqMax)) {
            return fail(r, Error::OUT_OF_RANGE, "freq_hz must be 0 (500 kHz) or 100000..4000000",
                        "shift_chains[%u].freq_hz", (unsigned)i);
        }
        if (c.spi_mode > kSpiModeMax) {
            return fail(r, Error::OUT_OF_RANGE, "spi_mode must be 0..3", "shift_chains[%u].spi_mode", (unsigned)i);
        }
        if (c.debounce_polls > kShiftDebouncePollsMax) {
            return fail(r, Error::OUT_OF_RANGE, "debounce_polls must be 0 (3) .. 50", "shift_chains[%u].debounce_polls",
                        (unsigned)i);
        }
    }

    // ---- AS5600 ----------------------------------------------------------------
    bool bus_has_as5600[kMaxI2cBuses] = {};
    for (size_t i = 0; i < cfg.as5600_count; i++) {
        const As5600Cfg &a = cfg.as5600[i];
        if (a.bus >= kMaxI2cBuses || !bus_defined[a.bus]) {
            return fail(r, Error::BAD_REFERENCE, "bus not defined in i2c_buses", "as5600[%u].bus", (unsigned)i);
        }
        // Fixed address 0x36: a second one on the same bus would answer together.
        if (bus_has_as5600[a.bus]) {
            return fail(r, Error::CONFLICT, "only one AS5600 per I2C bus (fixed address 0x36)", "as5600[%u].bus", (unsigned)i);
        }
        bus_has_as5600[a.bus] = true;
        if (a.max_step < 1 || a.max_step > kAs5600MaxStepMax) {
            return fail(r, Error::OUT_OF_RANGE, "max_step must be 1..2047", "as5600[%u].max_step", (unsigned)i);
        }
    }

    // ---- Axis processors -------------------------------------------------------
    bool axis_written[kAxisCount] = {};
    for (size_t i = 0; i < cfg.axis_proc_count; i++) {
        const AxisProcCfg &a = cfg.axis_procs[i];
        ElementLookup src = find_element(cfg, a.source);
        if (src.kind != ElementKind::AS5600) {
            return fail(r, Error::BAD_REFERENCE, "source is not an analog input element", "axis_procs[%u].source", (unsigned)i);
        }
        if (a.output_axis >= kAxisCount) {
            return fail(r, Error::OUT_OF_RANGE, "output_axis must be 0..7", "axis_procs[%u].output_axis", (unsigned)i);
        }
        if (axis_written[a.output_axis]) {
            return fail(r, Error::CONFLICT, "axis already written by another axis_proc", "axis_procs[%u].output_axis", (unsigned)i);
        }
        axis_written[a.output_axis] = true;
        if (a.calibration > CAL_STORED) {
            return fail(r, Error::OUT_OF_RANGE, "unknown calibration mode", "axis_procs[%u].calibration", (unsigned)i);
        }
        if (a.calibration == CAL_STORED) {
            if (a.stored_span < 1 || a.stored_span > kStoredSpanMax) {
                return fail(r, Error::OUT_OF_RANGE, "stored_span must be > 0", "axis_procs[%u].stored_span", (unsigned)i);
            }
            // AS5600 is a wrapping source: the stored start is an absolute angle.
            if (a.stored_min < 0 || a.stored_min >= kAs5600Counts) {
                return fail(r, Error::OUT_OF_RANGE, "stored_min must be an angle 0..4095", "axis_procs[%u].stored_min", (unsigned)i);
            }
        }
        if (!isfinite(a.deadzone_low) || !isfinite(a.deadzone_high) || a.deadzone_low < 0.0f || a.deadzone_high < 0.0f ||
            a.deadzone_low + a.deadzone_high > kDeadzoneSumMax) {
            return fail(r, Error::OUT_OF_RANGE, "deadzones must be >= 0 and leave at least 10% of travel",
                        "axis_procs[%u].deadzone_low", (unsigned)i);
        }
    }

    // ---- Threshold buttons ---------------------------------------------------
    for (size_t i = 0; i < cfg.threshold_button_count; i++) {
        const ThresholdButtonCfg &t = cfg.threshold_buttons[i];
        if (find_element(cfg, t.source).kind != ElementKind::AXIS_PROC) {
            return fail(r, Error::BAD_REFERENCE, "source is not an axis_proc", "threshold_buttons[%u].source", (unsigned)i);
        }
        if (!unit_interval(t.on)) return fail(r, Error::OUT_OF_RANGE, "on must be 0..1", "threshold_buttons[%u].on", (unsigned)i);
        if (!unit_interval(t.off)) return fail(r, Error::OUT_OF_RANGE, "off must be 0..1", "threshold_buttons[%u].off", (unsigned)i);
        if (t.output_button >= kButtonCount) {
            return fail(r, Error::OUT_OF_RANGE, "output_button must be 0..127", "threshold_buttons[%u].output_button", (unsigned)i);
        }
    }

    // ---- Button maps (several writers per button are OR-ed: allowed) ---------
    for (size_t i = 0; i < cfg.button_map_count; i++) {
        const ButtonMapCfg &b = cfg.button_maps[i];
        if (!check_channel(cfg, b.source, true, r, "button_maps", i, "source")) return false;
        if (b.output_button >= kButtonCount) {
            return fail(r, Error::OUT_OF_RANGE, "output_button must be 0..127", "button_maps[%u].output_button", (unsigned)i);
        }
    }

    // ---- Hat maps ----------------------------------------------------------------
    bool hat_written[kHatCount] = {};
    for (size_t i = 0; i < cfg.hat_map_count; i++) {
        const HatMapCfg &h = cfg.hat_maps[i];
        if (h.output_hat >= kHatCount) {
            return fail(r, Error::OUT_OF_RANGE, "output_hat must be 0..1", "hat_maps[%u].output_hat", (unsigned)i);
        }
        if (hat_written[h.output_hat]) {
            return fail(r, Error::CONFLICT, "hat already written by another hat_map", "hat_maps[%u].output_hat", (unsigned)i);
        }
        hat_written[h.output_hat] = true;
        if (!h.up.present && !h.right.present && !h.down.present && !h.left.present) {
            return fail(r, Error::BAD_REFERENCE, "hat has no direction wired", "hat_maps[%u]", (unsigned)i);
        }
        if (!check_channel(cfg, h.up, false, r, "hat_maps", i, "up")) return false;
        if (!check_channel(cfg, h.right, false, r, "hat_maps", i, "right")) return false;
        if (!check_channel(cfg, h.down, false, r, "hat_maps", i, "down")) return false;
        if (!check_channel(cfg, h.left, false, r, "hat_maps", i, "left")) return false;
    }

    return true;
}

}  // namespace ie
