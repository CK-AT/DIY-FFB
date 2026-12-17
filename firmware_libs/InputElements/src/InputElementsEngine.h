#pragma once

// The element engine (Plan 30 §3): sources -> processors -> output slots.
//
//   tick():  poll sources (pins, shift chains, AS5600)  ->  AxisProc  ->  axes
//                                            ThresholdButton, ButtonMap -> buttons (OR-ed)
//                                            HatMap -> hats
//
// No USB, no protocol: begin() takes a validated Config, tick() fills Outputs.
// All state is in fixed arrays sized by the limits in InputElementsConfig.h;
// begin() never allocates, so applying a config at runtime costs no heap.
//
// The digital-pin debounce and the AS5600 axis path are a line-by-line port of
// the GripController firmware (pre-Plan 30 InputController/src/Main.cpp), so
// the MD500 default config behaves exactly as that firmware did. The shift
// chain is likewise a port of the FFB firmware's GripReader::poll()
// (ESP32/src/GripReader.cpp), the Warthog grip reader on PCB 13.

#include <stddef.h>
#include <stdint.h>

#include "InputElementsConfig.h"
#include "InputElementsHal.h"
#include "InputElementsValidate.h"

namespace ie {

struct DigitalPinState {
    bool last_raw = false;  // pressed, before debounce
    bool stable = false;    // pressed, debounced
    uint32_t last_change_ms = 0;
};

// One shift-register chain. Per-bit debounce as GripReader: a bit's output
// flips only after the raw bit disagreed with it on debounce_polls
// consecutive reads; a single agreeing read restarts the count.
struct ShiftChainState {
    uint8_t bus[kShiftChainMaxBytes] = {};     // last read, exactly as clocked in
    uint8_t stable[kShiftChainMaxBytes] = {};  // debounced, pressed = 1 (GripReader::_data)
    uint8_t counters[kShiftChainMaxBytes * 8] = {};
};

// Channel-indexed mask of chain bytes: bit n = channel n = bit (7 - n % 8) of
// bytes[n / 8] (MSB of byte 0 first). The live view's form, independent of
// the chain length.
uint32_t shift_chain_mask(const uint8_t *bytes, uint32_t nbytes);

struct As5600State {
    uint16_t raw_angle = 0;  // last good reading (held on error)
    bool read_ok = false;    // last read succeeded
    // Diagnostics, only refreshed by read_diagnostics() (extra I2C traffic, so
    // only while the host is watching).
    uint8_t agc = 0;
    uint8_t status = 0;
};

// Axis processor state: auto-calibration and unwrap run on the continuous
// ("unwrapped") position, so the travel may cross the AS5600's 0/4095 seam.
struct AxisProcState {
    size_t source_index = 0;  // into as5600[]
    bool stored = false;      // fixed range (CAL_STORED) vs. auto-growing
    int32_t stored_min_abs = 0;
    int32_t stored_span = 0;

    int32_t observed_min = INT32_MAX;
    int32_t observed_max = INT32_MIN;
    int32_t accumulated = 0;  // continuous position
    int32_t last_raw = 0;     // previous accepted raw, for wrap detection
    bool have_sample = false;

    uint16_t last_output = kAxisRest;  // held on read error
    float last_travel = 0.5f;          // processed 0..1, feeds ThresholdButtons
};

struct ThresholdState {
    size_t proc_index = 0;
    bool on = false;
};

// A digital channel resolved from its id once, in begin().
struct ResolvedChannel {
    ElementKind kind = ElementKind::NONE;
    size_t index = 0;
    uint32_t bit = 0;
};

// One analog sample as an AxisProc sees it.
struct AnalogSample {
    bool ok;
    int32_t raw;
    int32_t modulus;   // > 0: wrapping source (AS5600: 4096); 0: plain range
    int32_t max_step;  // larger per-tick changes are glitches (after unwrap)
};

// The processing core of one AxisProc. Free functions over plain state so the
// native tests can drive them sample by sample.
void axis_proc_reset(AxisProcState &s);
void axis_proc_run(AxisProcState &s, const AxisProcCfg &cfg, const AnalogSample &sample);
// Measured range in boot-stable form (wrapping source: absolute start angle).
bool axis_proc_measured(const AxisProcState &s, int32_t modulus, int32_t &min_abs, int32_t &span);
bool threshold_update(ThresholdState &s, const ThresholdButtonCfg &cfg, float travel);
int16_t hat_degrees(bool up, bool right, bool down, bool left);

class Engine {
  public:
    // Outputs start at rest (hats centred, axes mid), not zeroed: a hat value
    // of 0 would read as "up" on a controller whose engine never starts (safe
    // mode).
    Engine() { reset_outputs(); }

    // Tears down whatever runs, then brings up every source in cfg. cfg MUST
    // have passed validate(): ids are resolved without re-checking.
    void begin(const Config &cfg, Hal &hal);
    // Releases every pin and bus (pins back to plain inputs) and puts the
    // outputs at rest. Safe to call when not running.
    void end();
    bool running() const { return _hal != nullptr; }

    // One cycle: poll all sources, run all processors, rebuild the outputs.
    void tick();
    const Outputs &outputs() const { return _out; }

    // Reads AS5600 AGC + STATUS. Extra I2C transactions: call at stream rate,
    // not every tick.
    void read_diagnostics();

    // Calibration (Plan 30 §5.2: calibration lives inside the config).
    // Restarts auto-calibration of one AxisProc (RAM only). False: no such id.
    bool reset_calibration(uint32_t axis_proc_id);
    // Measured range of axis_procs[index] if it is auto-calibrating and has
    // seen travel.
    bool measured_calibration(size_t index, int32_t &min_abs, int32_t &span) const;
    // Switches axis_procs[index] to a fixed range without disturbing its
    // position frame (no jump in the output), as the grip's 's' command did.
    void adopt_stored_calibration(size_t index, int32_t min_abs, int32_t span);

    // Live view.
    const Config &config() const { return _cfg; }
    uint32_t digital_raw_mask() const;
    uint32_t digital_stable_mask() const;
    uint32_t threshold_mask() const;
    const As5600State &as5600_state(size_t i) const { return _as5600[i]; }
    const ShiftChainState &shift_chain_state(size_t i) const { return _chains[i]; }
    const AxisProcState &axis_proc_state(size_t i) const { return _axis[i]; }

  private:
    bool read_channel(const ResolvedChannel &ch) const;
    ResolvedChannel resolve(const ChannelRef &ref) const;
    void reset_outputs();

    Hal *_hal = nullptr;
    Config _cfg = {};
    Outputs _out = {};

    DigitalPinState _pins[kMaxDigitalPins];
    As5600State _as5600[kMaxAs5600];
    ShiftChainState _chains[kMaxShiftChains];
    AxisProcState _axis[kMaxAxisProcs];
    ThresholdState _thresholds[kMaxThresholdButtons];
    ResolvedChannel _button_src[kMaxButtonMaps];
    ResolvedChannel _hat_src[kMaxHatMaps][4];  // up, right, down, left
};

}  // namespace ie
