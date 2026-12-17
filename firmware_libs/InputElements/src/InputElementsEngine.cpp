#include "InputElementsEngine.h"

#include <math.h>
#include <string.h>

namespace ie {

namespace {

// AS5600 registers.
constexpr uint8_t kRegRawAngle = 0x0C;  // 12-bit, high byte first
constexpr uint8_t kRegStatus = 0x0B;    // MD 0x20 detected, ML 0x10 too weak, MH 0x08 too strong
constexpr uint8_t kRegAgc = 0x1A;
constexpr uint16_t kAs5600RawMax = kAs5600Counts - 1;

}  // namespace

// ---- AxisProc ----------------------------------------------------------------

void axis_proc_reset(AxisProcState &s) {
    // Same as the grip's reset_calibration(): the observed range regrows from
    // the next sample, and the continuous frame is re-seeded.
    s.observed_min = INT32_MAX;
    s.observed_max = INT32_MIN;
    s.have_sample = false;
}

void axis_proc_run(AxisProcState &s, const AxisProcCfg &cfg, const AnalogSample &sample) {
    // Read error (sensor unplugged, bus glitch): hold the last output and
    // travel, and don't touch the calibration.
    if (!sample.ok) return;

    const int32_t m = sample.modulus;
    const int32_t raw = sample.raw;

    if (!s.have_sample) {
        // Seed the continuous frame on the first good sample.
        if (s.stored) {
            // Re-anchor to the stored calibration: place the current absolute
            // angle into the [min_abs, min_abs + span] window (mod handles the seam).
            int32_t rel = raw - s.stored_min_abs;
            if (m > 0) {
                rel %= m;
                if (rel < 0) rel += m;
            }
            s.accumulated = s.stored_min_abs + rel;
            s.observed_min = s.stored_min_abs;
            s.observed_max = s.stored_min_abs + s.stored_span;
        } else {
            s.accumulated = raw;
        }
        s.last_raw = raw;
        s.have_sample = true;
    } else {
        int32_t delta = raw - s.last_raw;
        if (m > 0) {
            // Unwrap the seam: a jump over half-scale is a wrap, not motion.
            if (delta > m / 2) {
                delta -= m;  // wrapped down through 0
            } else if (delta < -m / 2) {
                delta += m;  // wrapped up through 0
            }
        }
        // Reject implausible jumps (corrupted read / wrap misdetect): ignore
        // the sample so a glitch can't shift the frame or poison the observed
        // range. last_raw stays, so a one-off spike resyncs on the next tick.
        int32_t mag = delta < 0 ? -delta : delta;
        if (mag <= sample.max_step) {
            s.accumulated += delta;
            s.last_raw = raw;
            // Auto-calibration grows the range to whatever the travel reaches.
            // A stored range is fixed: it defines the travel exactly.
            if (!s.stored) {
                if (s.accumulated < s.observed_min) s.observed_min = s.accumulated;
                if (s.accumulated > s.observed_max) s.observed_max = s.accumulated;
            }
        }
    }

    // Sit at centre until a usable range has been observed (no div-by-zero,
    // no stuck-at-extreme output before the axis has moved).
    float t = 0.5f;
    if (s.observed_max > s.observed_min) {
        t = float(s.accumulated - s.observed_min) / float(s.observed_max - s.observed_min);
        // A stored range can be over-travelled; saturate at the ends.
        if (t < 0.0f) {
            t = 0.0f;
        } else if (t > 1.0f) {
            t = 1.0f;
        }
    }
    if (cfg.invert) t = 1.0f - t;
    // Deadzones rescale the remaining travel to 0..1. Skipped entirely at 0/0
    // so the default path stays bit-identical to the grip firmware.
    if (cfg.deadzone_low > 0.0f || cfg.deadzone_high > 0.0f) {
        float live = 1.0f - cfg.deadzone_low - cfg.deadzone_high;
        t = (t - cfg.deadzone_low) / live;
        if (t < 0.0f) {
            t = 0.0f;
        } else if (t > 1.0f) {
            t = 1.0f;
        }
    }
    s.last_travel = t;
    s.last_output = (uint16_t)lroundf(kAxisMin + t * (kAxisMax - kAxisMin));
}

bool axis_proc_measured(const AxisProcState &s, int32_t modulus, int32_t &min_abs, int32_t &span) {
    if (!s.have_sample || s.observed_max <= s.observed_min) return false;
    min_abs = s.observed_min;
    if (modulus > 0) min_abs = ((s.observed_min % modulus) + modulus) % modulus;
    span = s.observed_max - s.observed_min;
    return true;
}

// ---- ThresholdButton -------------------------------------------------------------

bool threshold_update(ThresholdState &s, const ThresholdButtonCfg &cfg, float travel) {
    // Schmitt trigger. Rising (on >= off): ON at travel >= on, OFF below off --
    // the grip's 0.75 / 0.75 - 0.02 is on = 0.75, off = 0.73. Falling is the
    // mirror image, for a button at the low end of travel.
    if (cfg.on >= cfg.off) {
        if (s.on) {
            if (travel < cfg.off) s.on = false;
        } else if (travel >= cfg.on) {
            s.on = true;
        }
    } else {
        if (s.on) {
            if (travel > cfg.off) s.on = false;
        } else if (travel <= cfg.on) {
            s.on = true;
        }
    }
    return s.on;
}

// ---- HatMap ----------------------------------------------------------------------

int16_t hat_degrees(bool up, bool right, bool down, bool left) {
    // Opposite pairs cancel (a 4-way hat can't press both, so both = noise).
    if (up && down) up = down = false;
    if (left && right) left = right = false;
    if (up) return right ? 45 : (left ? 315 : 0);
    if (down) return right ? 135 : (left ? 225 : 180);
    if (right) return 90;
    if (left) return 270;
    return kHatCentered;
}

// ---- Engine ------------------------------------------------------------------------

void Engine::reset_outputs() {
    memset(_out.buttons, 0, sizeof(_out.buttons));
    for (size_t i = 0; i < kHatCount; i++) _out.hats[i] = kHatCentered;
    for (size_t i = 0; i < kAxisCount; i++) _out.axes[i] = kAxisRest;
}

// ---- ShiftRegChain ----------------------------------------------------------------

uint32_t shift_chain_mask(const uint8_t *bytes, uint32_t nbytes) {
    uint32_t m = 0;
    for (uint32_t n = 0; n < nbytes * 8 && n < 32; n++) {
        if ((bytes[n / 8] >> (7 - n % 8)) & 1) m |= (uint32_t)1 << n;
    }
    return m;
}

ResolvedChannel Engine::resolve(const ChannelRef &ref) const {
    ResolvedChannel ch;
    if (!ref.present) return ch;
    ElementLookup el = find_element(_cfg, ref.source);
    ch.kind = el.kind;
    ch.index = el.index;
    ch.bit = ref.bit;
    return ch;
}

bool Engine::read_channel(const ResolvedChannel &ch) const {
    switch (ch.kind) {
        case ElementKind::DIGITAL_PIN:
            return _pins[ch.index].stable;
        case ElementKind::SHIFT_CHAIN:
            // GripReader::isPressed(): MSB of byte 0 is channel 0.
            return (_chains[ch.index].stable[ch.bit / 8] >> (7 - ch.bit % 8)) & 1;
        default:
            return false;  // NONE: direction not wired
    }
}

void Engine::end() {
    if (_hal != nullptr) {
        for (size_t i = 0; i < _cfg.digital_pin_count; i++) _hal->pin_release((uint8_t)_cfg.digital_pins[i].pin);
        for (size_t i = 0; i < _cfg.i2c_bus_count; i++) _hal->i2c_end((uint8_t)_cfg.i2c_buses[i].bus);
        for (size_t i = 0; i < _cfg.shift_chain_count; i++) _hal->spi_end((uint8_t)i);
    }
    _hal = nullptr;
    reset_outputs();
}

void Engine::begin(const Config &cfg, Hal &hal) {
    end();
    _cfg = cfg;

    // State back to power-on values.
    for (auto &p : _pins) p = DigitalPinState();
    for (auto &a : _as5600) a = As5600State();
    for (auto &c : _chains) c = ShiftChainState();
    for (auto &a : _axis) a = AxisProcState();
    for (auto &t : _thresholds) t = ThresholdState();

    // Resolve ids to indices once; tick() never searches.
    for (size_t i = 0; i < _cfg.axis_proc_count; i++) {
        const AxisProcCfg &c = _cfg.axis_procs[i];
        AxisProcState &s = _axis[i];
        s.source_index = find_element(_cfg, c.source).index;
        s.stored = (c.calibration == CAL_STORED);
        s.stored_min_abs = c.stored_min;
        s.stored_span = c.stored_span;
    }
    for (size_t i = 0; i < _cfg.threshold_button_count; i++) {
        _thresholds[i].proc_index = find_element(_cfg, _cfg.threshold_buttons[i].source).index;
    }
    for (size_t i = 0; i < _cfg.button_map_count; i++) _button_src[i] = resolve(_cfg.button_maps[i].source);
    for (size_t i = 0; i < _cfg.hat_map_count; i++) {
        const HatMapCfg &h = _cfg.hat_maps[i];
        _hat_src[i][0] = resolve(h.up);
        _hat_src[i][1] = resolve(h.right);
        _hat_src[i][2] = resolve(h.down);
        _hat_src[i][3] = resolve(h.left);
    }

    // Hardware last. A bus that fails to start just reads as errors (the axis
    // holds); it must never stop the rest of the controller.
    for (size_t i = 0; i < _cfg.digital_pin_count; i++) {
        const DigitalPinCfg &p = _cfg.digital_pins[i];
        hal.pin_input((uint8_t)p.pin, p.pull);
    }
    for (size_t i = 0; i < _cfg.i2c_bus_count; i++) {
        const I2cBusCfg &b = _cfg.i2c_buses[i];
        hal.i2c_begin((uint8_t)b.bus, (uint8_t)b.sda, (uint8_t)b.scl, b.freq_hz, b.internal_pullups);
    }
    // Chain i on SPI controller i (one chain per controller, never shared).
    // A controller that fails to start reads all zeros (released).
    for (size_t i = 0; i < _cfg.shift_chain_count; i++) {
        const ShiftChainCfg &c = _cfg.shift_chains[i];
        hal.spi_begin((uint8_t)i, (uint8_t)c.sck, (uint8_t)c.miso, (uint8_t)c.cs);
    }
    _hal = &hal;
}

void Engine::tick() {
    if (_hal == nullptr) return;
    Hal &hal = *_hal;
    const uint32_t now = hal.millis();

    // ---- Sources -------------------------------------------------------------
    // Digital pins, debounced: a new level is committed only once it has been
    // stable for debounce_ms.
    for (size_t i = 0; i < _cfg.digital_pin_count; i++) {
        const DigitalPinCfg &c = _cfg.digital_pins[i];
        DigitalPinState &b = _pins[i];
        bool level = hal.pin_read((uint8_t)c.pin);
        bool raw = c.active_low ? !level : level;  // pressed
        if (raw != b.last_raw) {
            b.last_raw = raw;
            b.last_change_ms = now;
        } else if (b.stable != raw && (now - b.last_change_ms) >= c.debounce_ms) {
            b.stable = raw;
        }
    }

    // Shift-register chains: GripReader::poll(), generalised over the polarity
    // and the disconnect rule (the Warthog: active low, all-zero = unplugged).
    for (size_t i = 0; i < _cfg.shift_chain_count; i++) {
        const ShiftChainCfg &c = _cfg.shift_chains[i];
        ShiftChainState &s = _chains[i];
        const uint32_t nbytes = c.bytes;
        hal.spi_read((uint8_t)i, (uint8_t)c.cs, shift_chain_freq_hz(c), (uint8_t)c.spi_mode, kShiftChainSettleUs, s.bus,
                     nbytes);

        uint8_t pressed[kShiftChainMaxBytes];
        bool all_zero = true;
        for (uint32_t b = 0; b < nbytes; b++) {
            if (s.bus[b] != 0x00) all_zero = false;
            pressed[b] = c.active_low ? (uint8_t)~s.bus[b] : s.bus[b];
        }
        // Judged on the bus bytes, before inversion, as GripReader does: with
        // the grip unplugged MISO reads 0x00 throughout, which for an
        // active-low chain would otherwise be "everything pressed". The
        // release still goes through the debounce below, as in GripReader.
        if (c.disconnect_on_all_zero && all_zero) memset(pressed, 0, sizeof(pressed));

        const uint32_t polls = shift_chain_debounce_polls(c);
        for (uint32_t bit = 0; bit < nbytes * 8; bit++) {
            const uint32_t byte_idx = bit / 8;
            const uint8_t mask = (uint8_t)(1u << (7 - bit % 8));
            const bool raw_bit = (pressed[byte_idx] & mask) != 0;
            const bool cur_bit = (s.stable[byte_idx] & mask) != 0;
            if (raw_bit == cur_bit) {
                s.counters[bit] = 0;
            } else if (++s.counters[bit] >= polls) {
                s.stable[byte_idx] ^= mask;
                s.counters[bit] = 0;
            }
        }
    }

    // AS5600: 12-bit RAW ANGLE. On a failed transaction the last good angle is
    // held and read_ok drops, so the AxisProc holds instead of acting on it.
    for (size_t i = 0; i < _cfg.as5600_count; i++) {
        As5600State &a = _as5600[i];
        uint8_t buf[2];
        a.read_ok = hal.i2c_read((uint8_t)_cfg.as5600[i].bus, kAs5600Address, kRegRawAngle, buf, 2);
        if (a.read_ok) a.raw_angle = (uint16_t)(((buf[0] << 8) | buf[1]) & 0x0FFF);
    }

    // ---- Processors -----------------------------------------------------------
    reset_outputs();

    for (size_t i = 0; i < _cfg.axis_proc_count; i++) {
        AxisProcState &s = _axis[i];
        const As5600Cfg &src = _cfg.as5600[s.source_index];
        const As5600State &a = _as5600[s.source_index];
        AnalogSample sample;
        sample.ok = a.read_ok;
        sample.raw = src.invert ? (int32_t)(kAs5600RawMax - a.raw_angle) : (int32_t)a.raw_angle;
        sample.modulus = kAs5600Counts;
        sample.max_step = (int32_t)src.max_step;
        axis_proc_run(s, _cfg.axis_procs[i], sample);
        _out.axes[_cfg.axis_procs[i].output_axis] = s.last_output;
    }

    // Buttons: every writer ORs into the cleared report.
    for (size_t i = 0; i < _cfg.threshold_button_count; i++) {
        const ThresholdButtonCfg &c = _cfg.threshold_buttons[i];
        if (threshold_update(_thresholds[i], c, _axis[_thresholds[i].proc_index].last_travel)) {
            _out.buttons[c.output_button / 8] |= (uint8_t)(1u << (c.output_button % 8));
        }
    }
    for (size_t i = 0; i < _cfg.button_map_count; i++) {
        const ButtonMapCfg &c = _cfg.button_maps[i];
        bool pressed = read_channel(_button_src[i]);
        if (c.invert) pressed = !pressed;
        if (pressed) _out.buttons[c.output_button / 8] |= (uint8_t)(1u << (c.output_button % 8));
    }

    for (size_t i = 0; i < _cfg.hat_map_count; i++) {
        _out.hats[_cfg.hat_maps[i].output_hat] =
            hat_degrees(read_channel(_hat_src[i][0]), read_channel(_hat_src[i][1]), read_channel(_hat_src[i][2]),
                        read_channel(_hat_src[i][3]));
    }
}

void Engine::read_diagnostics() {
    if (_hal == nullptr) return;
    for (size_t i = 0; i < _cfg.as5600_count; i++) {
        uint8_t bus = (uint8_t)_cfg.as5600[i].bus;
        uint8_t v = 0;
        _as5600[i].status = _hal->i2c_read(bus, kAs5600Address, kRegStatus, &v, 1) ? v : 0;
        _as5600[i].agc = _hal->i2c_read(bus, kAs5600Address, kRegAgc, &v, 1) ? v : 0;
    }
}

bool Engine::reset_calibration(uint32_t axis_proc_id) {
    ElementLookup el = find_element(_cfg, axis_proc_id);
    if (el.kind != ElementKind::AXIS_PROC) return false;
    AxisProcState &s = _axis[el.index];
    s.stored = false;  // regrow a new range; the stored one returns on the next begin()
    axis_proc_reset(s);
    return true;
}

bool Engine::measured_calibration(size_t index, int32_t &min_abs, int32_t &span) const {
    if (index >= _cfg.axis_proc_count || _axis[index].stored) return false;
    return axis_proc_measured(_axis[index], kAs5600Counts, min_abs, span);
}

void Engine::adopt_stored_calibration(size_t index, int32_t min_abs, int32_t span) {
    if (index >= _cfg.axis_proc_count) return;
    AxisProcState &s = _axis[index];
    // The live window [observed_min, observed_max] is already this range in the
    // continuous frame; only stop it growing. Keep the running config in step.
    s.stored = true;
    s.stored_min_abs = min_abs;
    s.stored_span = span;
    _cfg.axis_procs[index].calibration = CAL_STORED;
    _cfg.axis_procs[index].stored_min = min_abs;
    _cfg.axis_procs[index].stored_span = span;
}

uint32_t Engine::digital_raw_mask() const {
    uint32_t m = 0;
    for (size_t i = 0; i < _cfg.digital_pin_count && i < 32; i++) m |= (uint32_t)_pins[i].last_raw << i;
    return m;
}

uint32_t Engine::digital_stable_mask() const {
    uint32_t m = 0;
    for (size_t i = 0; i < _cfg.digital_pin_count && i < 32; i++) m |= (uint32_t)_pins[i].stable << i;
    return m;
}

uint32_t Engine::threshold_mask() const {
    uint32_t m = 0;
    for (size_t i = 0; i < _cfg.threshold_button_count && i < 32; i++) m |= (uint32_t)_thresholds[i].on << i;
    return m;
}

}  // namespace ie
