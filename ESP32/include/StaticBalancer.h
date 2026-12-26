#pragma once

#include "diy_ffb_protocol.pb.h"
#include "CommManager.fwd.h"
#include "Physics.h"

struct StaticBalanceResultData {
    uint16_t count = 0;
    float x_min = 0.0f;
    float x_max = 0.0f;
    float step = 0.0f;
    // Held force offset (N) per grid point after an upward approach (from
    // x_min side) and after a downward approach (from x_max side). See
    // StaticBalancer.cpp for the sign convention and the travel-end handling.
    const float *samples_up = nullptr;
    const float *samples_down = nullptr;
    // Number of measured points whose settle phase hit the timeout (sampled
    // anyway), and per-point bitmasks (bit i = grid point i).
    uint16_t settle_timeouts = 0;
    uint32_t timeout_mask_up = 0;
    uint32_t timeout_mask_down = 0;
    // Total calibration time in ms (physics time).
    uint32_t duration_ms = 0;
    CommChannel comm_channel = CommChannel::USB_SERIAL;
};

class StaticBalancer : public SimElement {
    public:
        // Calibration tuning. Firmware constants rather than config fields:
        // the calibration is a one-shot service routine and the protocol's
        // config messages are size-constrained (Message_size).
        //
        // Arrival: plunger within this distance of the grid point.
        static constexpr float k_reach_eps_mm = 0.05f;
        // Minimum time after arrival before a point may count as settled.
        static constexpr uint32_t k_default_min_settle_ms = 30;
        // The stability window is built from k_stable_blocks blocks of
        // k_stable_block_ms each, i.e. a 100 ms sliding window with 10 ms
        // granularity. Blocks keep only min/max, so the window costs a few
        // bytes regardless of the physics loop rate. 100 ms rather than
        // 50 ms: a window much shorter than the oscillation period sees
        // only part of the swing (near a turning point a 50 ms window on a
        // 2-5 Hz sway of a long/heavy axis shows a fraction of the real
        // peak-to-peak) and would call a still-swinging axis stable. 100 ms
        // covers half a period down to 5 Hz.
        static constexpr float k_stable_block_ms = 10.0f;
        static constexpr uint8_t k_stable_blocks = 10;
        // Stable = peak-to-peak force over the window below this. Filtered
        // load-cell noise on these rigs is well below 0.1 N p-p, so 0.5 N
        // only trips on real motion (servo still correcting, a long/heavy
        // axis like the collective still swinging), while residual ripple
        // under 0.5 N p-p averages out to << 0.25 N error over the sampling
        // window -- far below the weight/friction forces being measured.
        // Peak-to-peak rather than std dev, because it catches a slow drift
        // (mechanism still creeping) as well as an oscillation.
        static constexpr float k_stable_pp_n = 0.5f;
        // Give up waiting after this long and sample anyway (counted and
        // reported, so the plugin can flag a poor calibration).
        static constexpr float k_settle_timeout_ms = 1000.0f;
        // Averaging duration. Time-based (time-weighted mean over physics
        // dt), so the result does not depend on the loop/sub-iteration rate.
        static constexpr float k_sample_ms = 100.0f;
        static constexpr uint16_t k_max_points = 32;

        StaticBalancer() {
            disable();
        }
        void set_poly(const float *coeffs, uint16_t count, float x_center, float x_half_range) {
            _coeffs = coeffs;
            _count = count;
            _x_center = x_center;
            _x_half_range = x_half_range;
        }
        void update_config(const AxisConfig_StaticBalanceConfig *axis_cfg,
                           const FunctionConfig_StaticBalanceTuning *tuning);
        void update(const SimState &state, SimAccumulators &accum) override;
        void set_tuning(bool enabled, float gain) {
            _tuning_enabled = enabled;
            _gain = gain;
        }
        float get_force(float x_mm, float base_force);
        void start_calibration(float x_min, float x_max, float step_mm = 0.0f, uint32_t settle_ms = k_default_min_settle_ms,
                               CommChannel comm_channel = CommChannel::USB_SERIAL);
        bool calibration_done(StaticBalanceResultData &result);
        bool is_calibrating(void) const {
            return _calibration.state != CalState::Idle;
        }
#ifdef UNIT_TEST
        // Grid index currently targeted; -1 when not calibrating.
        int get_target_index(void) const {
            return is_calibrating() && _calibration.state != CalState::Complete ? _calibration.point_index : -1;
        }
        float get_target_x(void) const {
            return _calibration.target_x;
        }
        bool is_sampling(void) const {
            return _calibration.state == CalState::Sampling;
        }
        bool is_down_sweep(void) const {
            return _calibration.down;
        }
        bool is_settling(void) const {
            return _calibration.state == CalState::Settling;
        }
#endif

    private:
        enum class CalState : uint8_t {
            Idle,
            Moving,
            Settling,
            Sampling,
            Complete
        };
        void set_target_for_seq(void);
        void finish_calibration(SimAccumulators &accum);
        const float *_coeffs = nullptr;
        uint16_t _count = 0;
        float _x_center = 0.0f;
        float _x_half_range = 0.0f;
        bool _tuning_enabled = false;
        float _gain = 1.0f;
        struct CalibrationState {
            CalState state = CalState::Idle;
            uint16_t sample_count = 0;
            // Sequence position: 0 = pre-position to x_min (no sample),
            // 1..N-1 = up sweep, N..2N-2 = down sweep.
            uint16_t seq = 0;
            uint16_t point_index = 0;
            bool down = false;
            float x_min = 0.0f;
            float x_max = 0.0f;
            float step = 0.0f;
            float target_x = 0.0f;
            float base_force = 0.0f;
            float min_settle_ms = 30.0f;
            float phase_ms = 0.0f;       // time in the current Settling/Sampling phase
            float total_ms = 0.0f;       // whole calibration
            // Stability window (see k_stable_*).
            float blk_min[k_stable_blocks] = {};
            float blk_max[k_stable_blocks] = {};
            uint8_t blk_count = 0;       // completed blocks in the window (saturates)
            uint8_t blk_head = 0;
            float cur_min = 0.0f;
            float cur_max = 0.0f;
            float cur_ms = 0.0f;
            float cur_carry_ms = 0.0f;
            bool cur_valid = false;
            bool window_clamped = false;
            // Time-weighted average.
            float sample_accum = 0.0f;
            float sample_ms = 0.0f;
            bool point_timed_out = false;
            uint16_t settle_timeouts = 0;
            uint32_t timeout_mask_up = 0;
            uint32_t timeout_mask_down = 0;
            float prev_x_min = 0.0f;
            float prev_x_max = 0.0f;
            CommChannel comm_channel = CommChannel::USB_SERIAL;
            float samples_up[k_max_points] = {};
            float samples_down[k_max_points] = {};
        } _calibration = {};
};
