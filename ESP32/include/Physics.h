#pragma once

#include <list>
#include <vector>

#include "Arduino.h"

#ifndef PI
#define PI 3.14159265358979323846f
#endif

namespace fastmath {
constexpr float PIO2 = 1.57079632679489661923f;      // pi/2
constexpr float INV_PIO2 = 0.63661977236758134308f;  // 2/pi

static inline int32_t fast_round_to_int(float x) {
    return (int32_t)(x + (x >= 0.0f ? 0.5f : -0.5f));
}

// Accurate when r ~ [-pi/4, pi/4]
static inline float sin_poly(float r) {
    // sin(r) ≈ r - r^3/6 + r^5/120 - r^7/5040
    float r2 = r * r;
    return r * (1.0f + r2 * (-0.1666666716f + r2 * (0.0083333477f + r2 * (-0.0001984090f))));
}

static inline float cos_poly(float r) {
    // cos(r) ≈ 1 - r^2/2 + r^4/24 - r^6/720
    float r2 = r * r;
    return 1.0f + r2 * (-0.5f + r2 * (0.0416666418f + r2 * (-0.0013888378f)));
}

static inline float fast_sinf(float x) {
    // Reduce x to r around nearest k*(pi/2)
    int32_t k = fast_round_to_int(x * INV_PIO2);
    float r = x - (float)k * PIO2;
    int32_t q = k & 3;

    float s = sin_poly(r);
    float c = cos_poly(r);

    // sin(x) by quadrant:
    // q=0: sin =  s
    // q=1: sin =  c
    // q=2: sin = -s
    // q=3: sin = -c
    if (q == 0) return s;
    if (q == 1) return c;
    if (q == 2) return -s;
    return -c;
}

}  // namespace fastmath

class Sim;

struct SimState {
    float x = 0.0f;
    float v = 0.0f;
    float a = 0.0f;
    float dt_ms = 0.0f;
    float m = 0.0f;
    float x_min = 0.0f;
    float x_max = 0.0f;
};

struct SimAccumulators {
    float f_sum = 0.0f;
    float k_damp_sum = 0.0f;
    float f_static_sum = 0.0f;
    float f_kin_sum = 0.0f;
    float v_eps_max = 0.0f;
    // Vibration force (Buffet only): bypasses damping and friction.
    // Injected into f_sum post-friction in Sim::update so coherent vibration
    // is not attenuated. SyncVib does NOT use this — it routes its sample
    // through accum.x_vib instead, see plan 12.
    float f_vib = 0.0f;
    // Vibration position delta (mm), summed across SyncVib instances each
    // tick. Captured by Sim::update into _x_vib for the servo command path
    // in Main.cpp; never enters the integrator. Coupling is independent
    // of damping so amplitude tuning is orthogonal to feel.
    float x_vib = 0.0f;
    bool has_limits_override = false;
    bool limits_immediate = false;
    float x_min_override = 0.0f;
    float x_max_override = 0.0f;

    void set_limits(float min_val, float max_val, bool immediate = false) {
        has_limits_override = true;
        limits_immediate = immediate;
        x_min_override = min_val;
        x_max_override = max_val;
    }
};

inline float normalize_value(float value, float min_val, float max_val) {
    float val_range = (max_val - min_val);
    if (abs(val_range) < 0.01) {
        return 0.0;  // avoid div-by-zero
    }
    if (value <= min_val) {
        return 0.0;
    }
    if (value >= max_val) {
        return 1.0;
    }

    return (value - min_val) / val_range;
}

class SimElement {
    public:
        // f_sum accumulates forces (N), k_damp_sum accumulates total damping (N*s/mm).
        // f_static_sum/f_kin_sum accumulate static/kinetic friction; v_eps_max is the stick/slide velocity threshold.
        // Damping and friction are applied once in Sim::update after all elements contribute.
        // New elements: read state.x/state.v/state.a, then add force to accum.f_sum, damping to accum.k_damp_sum,
        // or friction parameters to the friction sums.
        virtual void update(const SimState &state, SimAccumulators &accum);
        void enable(void) {
            _enabled = true;
        }
        void disable(void) {
            _enabled = false;
        }
        bool is_enabled(void) const {
            return _enabled;
        }

    protected:
        bool _enabled = true;
};

class Sim {
    public:
        Sim(float m, float x_min, float x_max)
            : _m(m), _x_min_tgt(x_min), _x_max_tgt(x_max) {
        }
        float get_x(void) {
            return _x;
        }
        float get_v(void) {
            return _v;
        }
        float get_a(void) {
            return _a;
        }
        float get_f_sum(void) {
            return _f_sum;
        }
        float get_x_vib(void) const {
            return _x_vib;
        }
        float get_m(void) const {
            return _m;
        }
        float get_dt_ms(void) const {
            return _dt_ms;
        }
#ifdef UNIT_TEST
        void set_state(float x, float x_prev) {
            _x = x;
            _x_prev = x_prev;
        }
        float get_x_prev(void) const {
            return _x_prev;
        }
        void set_dt_ms(float dt_ms) {
            _dt_ms = dt_ms;
        }
        float compute_force_sum(float f_in);
#endif
        void set_m(float val) {
            _m = val;
        }
        // Axis-level safety damping floor in (N*s)/mm. Applied unconditionally
        // to accum.k_damp_sum at the integrator before the stability cap.
        // 0 = no floor (default).
        void set_min_damping(float val) {
            _min_damping = val < 0.0f ? 0.0f : val;
        }
        float get_min_damping(void) const {
            return _min_damping;
        }
        void set_x_min(float val, bool immediate = false) {
            _x_min_tgt = val;
            if (immediate) {
                _x_min = val;
            }
        }
        void set_x_max(float val, bool immediate = false) {
            _x_max_tgt = val;
            if (immediate) {
                _x_max = val;
            }
        }
        // Function-change transition (speed-limit phase).
        //
        // A new function's elements (springs, force maps, rest points) can
        // differ completely from the old one's, so applying them as-is would
        // throw the plunger at its new rest position with full spring force.
        // This used to be handled by clamping the limits to the current
        // position and letting the window open at the 20 mm/s limit slew,
        // which was safe but took ~10 s on a 200 mm collective. Instead, the
        // limits are now set straight away and the plunger speed is capped
        // while the new function settles:
        //   - start_transition(): v_cap starts at the current speed (0 at
        //     rest, so no jerk when the user is moving the axis) and ramps
        //     linearly to v_max over ramp_ms;
        //   - the phase ends when the plunger has been slower than
        //     k_tr_settle_v for k_tr_settle_ms (after the ramp, with the
        //     limits at their targets) or after k_tr_timeout_ms;
        //   - the cap is then released smoothly: v_cap keeps ramping up to
        //     k_tr_release_factor * v_max over ramp_ms, then the cap is off;
        //   - meanwhile the set_x_min/max window widens at once, narrows at
        //     once down to the plunger, and moves on at a rate that soft-
        //     starts from 0 to v_max (instead of the 20 mm/s slew), so a
        //     plunger outside the new range is brought in smoothly.
        // The cap bounds speed, not acceleration: within it the new forces
        // act normally (e.g. a reversal toward an opposite rest point).
        // Calling it again mid-transition restarts it. It only bumps a request
        // counter that the next update() picks up.
        static constexpr float k_tr_default_v_max = 150.0f;    // mm/s
        static constexpr float k_tr_default_ramp_ms = 300.0f;  // ms
        static constexpr float k_tr_settle_v = 3.0f;           // mm/s
        static constexpr float k_tr_settle_ms = 300.0f;
        static constexpr float k_tr_timeout_ms = 5000.0f;
        static constexpr float k_tr_release_factor = 10.0f;
        static constexpr float k_limit_slew_rate = 20.0f;      // mm/s
        // 0 (proto3 unset) = default.
        void set_transition_params(float v_max, float ramp_ms) {
            _tr_v_max = v_max > 0.0f ? v_max : k_tr_default_v_max;
            _tr_ramp_ms = ramp_ms > 0.0f ? ramp_ms : k_tr_default_ramp_ms;
        }
        float get_transition_v_max(void) const {
            return _tr_v_max;
        }
        float get_transition_ramp_ms(void) const {
            return _tr_ramp_ms;
        }
        // Re-anchor the integrator to the position the servo was actually
        // commanded to (the published contact position). Normally that is
        // _x itself and nothing changes -- velocity and double precision are
        // kept, so a user moving the axis is not stopped. It differs when the
        // axis was following another one (POSITION_MODE_FETCH_PRIMARY*), whose
        // position replaced the sim output; then the sim restarts at rest at
        // x, so the servo does not jump to a stale sim position. (The old
        // clamp-to-current-position window did this implicitly.)
        void sync_position(float x) {
            if (fabs((double)x - _x) > 0.01) {
                _x = x;
                _x_prev = x;
                _v = 0.0f;
            }
        }
        void start_transition(void) {
            _tr_request = _tr_request + 1;
        }
        bool in_transition(void) const {
            return _tr_phase != TransitionPhase::Idle;
        }
        // Current speed cap in mm/s; negative when no cap is active.
        float get_v_cap(void) const {
            return _tr_phase == TransitionPhase::Idle ? -1.0f : _tr_cap;
        }
        float get_x_min(void) {
            return _x_min_tgt;
        }
        float get_x_max(void) {
            return _x_max_tgt;
        }
        void add_element(SimElement *element) {
            _elements.emplace_back(element);
        }
        void remove_element(SimElement *element) {
            _elements.remove(element);
        }
        void update(float &dt, float &f_in, bool final_f = false);

    private:
        std::list<SimElement *> _elements = {};
        float _m;
        float _x_min = 0.0;
        float _x_max = 0.0;
        float _x_min_tgt;
        float _x_max_tgt;
        // Position state is double, not float: the position-Verlet update
        // (2*_x - _x_prev + a*dt^2) and the velocity difference (_x - _x_prev)
        // both subtract two large near-equal positions. In float32 the ULP at
        // _x~300mm (~3e-5mm) dwarfs the per-substep displacement (~1e-6mm with
        // physics_iterations_per_sample sub-stepping), so small motions round
        // away entirely — felt as stiction that worsens with |_x| (e.g. a
        // one-sided contact coordinate reaching +328mm). Double drops the ULP
        // to ~6e-14mm, eliminating it. The exposed get_x() stays float.
        double _x = 0.0;
        double _x_prev = 0.0;
        float _v = 0.0;
        float _a = 0.0;
        float _f_sum;
        float _x_vib = 0.0f;
        float _dt_ms = 0.0f;
        float _min_damping = 0.0f;

        enum class TransitionPhase : uint8_t { Idle, Active, Release };
        void update_transition(float dt);
        float _tr_v_max = k_tr_default_v_max;
        float _tr_ramp_ms = k_tr_default_ramp_ms;
        volatile uint32_t _tr_request = 0;
        uint32_t _tr_seen = 0;
        TransitionPhase _tr_phase = TransitionPhase::Idle;
        float _tr_cap = 0.0f;      // mm/s
        float _tr_lim_rate = 0.0f; // mm/s, limit-window rate during a transition
        float _tr_t_ms = 0.0f;     // time since start
        float _tr_slow_ms = 0.0f;  // time continuously below k_tr_settle_v
};

class CompoundElement : public SimElement {
    public:
        void update(const SimState &state, SimAccumulators &accum);
        void add_element(SimElement *element) {
            _elements.emplace_back(element);
        }
        void remove_element(SimElement *element) {
            _elements.remove(element);
        }

    private:
        std::list<SimElement *> _elements = {};
};

class Spring : public SimElement {
    public:
        Spring(float offset, float k) : _k(k), _offset(offset) {};
        void update(const SimState &state, SimAccumulators &accum);
        void set_k(float val) {
            _k = val;
        }
        void set_offset(float val) {
            _offset = val;
        }

    private:
        float _k;
        float _offset;
};

class Damper : public SimElement {
    public:
        Damper(float k) : _k_neg(k), _k_pos(k) {};
        Damper(float k_neg, float k_pos) : _k_neg(k_neg), _k_pos(k_pos) {};
        void update(const SimState &state, SimAccumulators &accum);
        void set_k(float val) {
            _k_neg = val;
            _k_pos = val;
        }
        void set_k_neg(float val) {
            _k_neg = val;
        }
        void set_k_pos(float val) {
            _k_pos = val;
        }

    private:
        float _k_neg;
        float _k_pos;
};

class Buffet : public SimElement {
    public:
        Buffet(float amplitude = 0.0f) : _amplitude(max(amplitude, 0.0f)) {}
        void update(const SimState &state, SimAccumulators &accum);
        void set_amplitude(float amplitude) {
            _amplitude = max(amplitude, 0.0f);
        }

    private:
        float _amplitude = 0.0f;
        float _fast_state = 0.0f;
        float _slow_state = 0.0f;
        uint32_t _last_update_us = 0;
        uint32_t _rng_state = 0x6d2b79f5;
};

// Coherent multi-harmonic vibration oscillator. Phase advances at
// fundamental_hz, each slot evaluates sin(ratio * phase + phase_offset)
// with a smoothed amplitude. Output is a position delta (mm) routed via
// accum.x_vib. Sim::update captures the per-tick sum into _x_vib for the
// servo command path; it never enters the integrator (damping orthogonal
// to vibration).
//
// PLL state is present but dormant in phase 1 — until on_sync() is fed
// from a gateway sync frame (phase 3), the oscillator free-runs at
// whatever fundamental was last set via on_sync().
class SyncVib : public SimElement {
    public:
        static constexpr uint8_t MAX_SLOTS = 5;

        // Set harmonic ratios (multipliers on fundamental_hz per slot) and
        // phase offset (radians, applied uniformly to every slot).
        // Does not reset phase or amplitudes — safe to call on profile reload.
        void set_config(float phase_offset, const float *ratios, uint8_t num_slots);

        // Set target amplitudes; the LPF in update() smooths to these.
        // Slots beyond num_slots are forced to zero.
        void set_amplitudes(const float *targets, uint8_t count);

        // Accept gateway sync — sets fundamental_hz and updates PLL phase
        // error. In phase 1 callers also use this just to seed fundamental.
        void on_sync(float gateway_phase, float gateway_hz);

        void update(const SimState &state, SimAccumulators &accum) override;

        // Reset DDS + PLL state to a known-safe start. Call on (re)activation so
        // the first post-enable cycle can't consume stale phase/frequency and
        // produce a runaway phase step.
        void reset(void);

    private:
        // Local DDS
        float _phase = 0.0f;
        float _fundamental_hz = 0.0f;

        // Configurable harmonic ratios (set once per aircraft load)
        float _ratios[MAX_SLOTS] = {};
        uint8_t _num_slots = 0;
        float _phase_offset = 0.0f;

        // PLL state (dormant in phase 1)
        float _phase_error = 0.0f;
        float _error_integral = 0.0f;
        static constexpr float PLL_KP = 10.0f;
        static constexpr float PLL_KI = 20.0f;
        static constexpr float PLL_INT_MAX = 5.0f;

        // Smoothed amplitudes (first-order LPF, tau = 50 ms)
        float _amp[MAX_SLOTS] = {};
        float _target[MAX_SLOTS] = {};

        static float wrap_pm_pi(float x);
};

class Friction : public SimElement {
    public:
        Friction(float f) : _f_static(max(f, 0.0f)), _f_kin(max(f, 0.0f)) {};
        Friction(float f_static, float f_kin, float v_eps = 0.01f)
            : _f_static(max(f_static, 0.0f)), _f_kin(max(f_kin, 0.0f)), _v_eps(max(v_eps, 0.0f)) {}
        void update(const SimState &state, SimAccumulators &accum);
        void set_f(float val) {
            _f_static = max(val, 0.0f);
            _f_kin = _f_static;
        }
        void set_f_static(float val) {
            _f_static = max(val, 0.0f);
        }
        void set_f_kin(float val) {
            _f_kin = max(val, 0.0f);
        }
        void set_v_eps(float val) {
            _v_eps = max(val, 0.0f);
        }

    private:
        float _f_static;
        float _f_kin;
        float _v_eps = 0.01f;
};

class ConstForce : public SimElement {
    public:
        ConstForce(float f) : _f(f) {};
        void update(const SimState &state, SimAccumulators &accum);
        void set_f(float val) {
            _f = val;
        }

    private:
        float _f;
};

class ForceMap : public SimElement {
    public:
        ForceMap(std::vector<float> x_vect, std::vector<float> f_vect) : _x_vect(x_vect), _f_vect(f_vect) {};
        void update(const SimState &state, SimAccumulators &accum);
        void set_map(std::vector<float> x_vect, std::vector<float> f_vect) {
            _x_vect = x_vect;
            _f_vect = f_vect;
        }

    private:
        std::vector<float> _x_vect;
        std::vector<float> _f_vect;
        int _last_idx = 0;
};

class DampingMap : public SimElement {
    public:
        DampingMap(std::vector<float> x_vect, std::vector<float> k_vect) : _x_vect(x_vect), _k_vect_pos(k_vect), _k_vect_neg(k_vect) {};
        DampingMap(std::vector<float> x_vect, std::vector<float> k_vect_neg, std::vector<float> k_vect_pos)
            : _x_vect(x_vect), _k_vect_neg(k_vect_neg), _k_vect_pos(k_vect_pos) {};
        void update(const SimState &state, SimAccumulators &accum);
        void set_map(std::vector<float> x_vect, std::vector<float> k_vect) {
            _x_vect = x_vect;
            _k_vect_neg = k_vect;
            _k_vect_pos = k_vect;
        }
        void set_map(std::vector<float> x_vect, std::vector<float> k_vect_neg, std::vector<float> k_vect_pos) {
            _x_vect = x_vect;
            _k_vect_neg = k_vect_neg;
            _k_vect_pos = k_vect_pos;
        }

    private:
        std::vector<float> _x_vect;
        std::vector<float> _k_vect_neg;
        std::vector<float> _k_vect_pos;
        int _last_idx = 0;
};

class Cam : public SimElement {
    public:
        Cam(float f_max, float center, float half_width) : _f_max(f_max), _center(center), _half_width(half_width) {};
        void update(const SimState &state, SimAccumulators &accum);
        void set_f_max(float val) {
            _f_max = val;
        }
        void set_center(float val) {
            _center = val;
        }
        void set_half_width(float val) {
            _half_width = val;
        }

    private:
        float _f_max;
        float _center;
        float _half_width;
};
