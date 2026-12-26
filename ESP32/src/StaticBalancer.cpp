#include "StaticBalancer.h"

#include "Arduino.h"
#include <math.h>
#include "LogOutput.h"

void StaticBalancer::update_config(const AxisConfig_StaticBalanceConfig *axis_cfg,
                                   const FunctionConfig_StaticBalanceTuning *tuning) {
    const float *coeffs = nullptr;
    uint16_t coeffs_count = 0;
    float x_center = 0.0f;
    float x_half_range = 0.0f;
    if (axis_cfg) {
        coeffs = axis_cfg->coeffs;
        coeffs_count = static_cast<uint16_t>(sizeof(axis_cfg->coeffs) / sizeof(axis_cfg->coeffs[0]));
        x_center = axis_cfg->x_center;
        x_half_range = axis_cfg->x_half_range;
    }
    set_poly(coeffs, coeffs_count, x_center, x_half_range);

    bool enabled = false;
    float gain = 1.0f;
    if (tuning) {
        enabled = tuning->enabled;
        gain = tuning->gain;
    }
    set_tuning(enabled, gain);
}

// Calibration sweep
// =================
// The plunger is pinned to each grid point by collapsing the limit window
// onto it (accum.set_limits(target, target)); the physics' 20 mm/s limit slew
// carries it from point to point. At each point the held load-cell force is
// averaged and stored as the offset that cancels it (sample = -base_force).
//
// Why two sweeps: a mechanism with static (Coulomb) friction stops with the
// friction still loaded in the direction it was last moved. A one-way sweep
// therefore measures weight/springs PLUS friction at every point, so the
// fitted curve is biased by the friction and the axis feels "pushed" in the
// other direction. Measuring every point once after an upward approach and
// once after a downward approach and averaging cancels that bias:
//   static   = (up + down) / 2      weight + springs
//   friction = (up - down) / 2      sign convention: positive when the held
//                                   offset after moving up exceeds the one
//                                   after moving down -- i.e. friction that
//                                   opposes the approach, the expected case.
//
// Sequence over the grid p[0] = x_min .. p[N-1] = x_max:
//   seq 0          move to p[0] from wherever the plunger is; not sampled
//                  (approach direction unknown)
//   seq 1..N-1     up sweep p[1]..p[N-1]       -> samples_up[1..N-1]
//   seq N..2N-2    down sweep p[N-2]..p[0]     -> samples_down[N-2..0]
//
// Travel ends: [x_min, x_max] is the configured contact-point travel and the
// plunger must not leave it, so p[0] can only ever be approached from above
// and p[N-1] only from below -- the "up" value at x_min and the "down" value
// at x_max cannot be measured. Each end is sampled once, in the direction
// that is possible (p[N-1] at the end of the up sweep, p[0] at the end of the
// down sweep), and the missing value is reconstructed with the friction of
// the nearest interior point:
//   up[0]     = down[0]   + (up[1]   - down[1])
//   down[N-1] = up[N-1]   - (up[N-2] - down[N-2])
// So static/friction at the ends use the neighbour's friction estimate, and
// f_offset (up) stays a consistent up-curve for plugins that only read it.
// N is forced to >= 3 so both neighbours are interior points.
void StaticBalancer::start_calibration(float x_min, float x_max, float step_mm, uint32_t settle_ms, CommChannel comm_channel) {
    if (_calibration.state != CalState::Idle && _calibration.state != CalState::Complete) {
        return;
    }
    if (x_max < x_min) {
        float tmp = x_min;
        x_min = x_max;
        x_max = tmp;
    }
    float range = x_max - x_min;
    if (range <= 0.0f) {
        LogOutput::printf("StaticBalancer: invalid range (%.3f..%.3f)", x_min, x_max);
        return;
    }
    if (step_mm <= 0.0f) {
        step_mm = range / static_cast<float>(k_max_points - 1);
    }
    uint16_t count = static_cast<uint16_t>((range) / step_mm) + 1;
    if (count > k_max_points) {
        count = k_max_points;
    }
    if (count < 3) {
        count = 3;
    }
    // Spread the points evenly so p[N-1] lands on x_max exactly.
    step_mm = range / static_cast<float>(count - 1);

    CalibrationState &c = _calibration;
    c = CalibrationState{};
    c.sample_count = count;
    c.x_min = x_min;
    c.x_max = x_max;
    c.step = step_mm;
    c.min_settle_ms = static_cast<float>(settle_ms);
    c.prev_x_min = x_min;
    c.prev_x_max = x_max;
    c.comm_channel = comm_channel;
    c.seq = 0;
    set_target_for_seq();
    c.state = CalState::Moving;
    enable();
    LogOutput::printf("StaticBalancer: start %.3f..%.3f step=%.3f count=%u min_settle=%lu (up+down)",
                      x_min, x_max, step_mm, static_cast<unsigned>(count), static_cast<unsigned long>(settle_ms));
}

void StaticBalancer::set_target_for_seq(void) {
    CalibrationState &c = _calibration;
    const uint16_t n = c.sample_count;
    if (c.seq < n) {
        c.point_index = c.seq;
        c.down = false;
    } else {
        c.point_index = static_cast<uint16_t>(2 * n - 2 - c.seq);
        c.down = true;
    }
    c.target_x = (c.point_index >= n - 1) ? c.x_max : c.x_min + (c.step * static_cast<float>(c.point_index));
}

bool StaticBalancer::calibration_done(StaticBalanceResultData &result) {
    if (_calibration.state != CalState::Complete) {
        return false;
    }
    result.count = _calibration.sample_count;
    result.x_min = _calibration.x_min;
    result.x_max = _calibration.x_max;
    result.step = _calibration.step;
    result.samples_up = _calibration.samples_up;
    result.samples_down = _calibration.samples_down;
    result.settle_timeouts = _calibration.settle_timeouts;
    result.timeout_mask_up = _calibration.timeout_mask_up;
    result.timeout_mask_down = _calibration.timeout_mask_down;
    result.duration_ms = static_cast<uint32_t>(_calibration.total_ms);
    result.comm_channel = _calibration.comm_channel;
    _calibration.state = CalState::Idle;
    return true;
}

void StaticBalancer::finish_calibration(SimAccumulators &accum) {
    CalibrationState &c = _calibration;
    const uint16_t n = c.sample_count;
    // Travel-end reconstruction, see the comment above start_calibration.
    c.samples_up[0] = c.samples_down[0] + (c.samples_up[1] - c.samples_down[1]);
    c.samples_down[n - 1] = c.samples_up[n - 1] - (c.samples_up[n - 2] - c.samples_down[n - 2]);
    auto mask_bit = [](uint32_t mask, uint16_t i) { return (mask >> i) & 1u; };
    if (mask_bit(c.timeout_mask_down, 0) | mask_bit(c.timeout_mask_up, 1) | mask_bit(c.timeout_mask_down, 1)) {
        c.timeout_mask_up |= 1u;
    }
    if (mask_bit(c.timeout_mask_up, n - 1) | mask_bit(c.timeout_mask_up, n - 2) | mask_bit(c.timeout_mask_down, n - 2)) {
        c.timeout_mask_down |= (1u << (n - 1));
    }

    float fr_sum = 0.0f;
    float fr_max = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
        float fr = 0.5f * (c.samples_up[i] - c.samples_down[i]);
        fr_sum += fr;
        if (fabsf(fr) > fabsf(fr_max)) fr_max = fr;
    }
    accum.set_limits(c.prev_x_min, c.prev_x_max);
    c.state = CalState::Complete;
    disable();
    LogOutput::printf("StaticBalancer: complete count=%u t=%lums timeouts=%u friction mean=%.2fN max=%.2fN",
                      static_cast<unsigned>(n), static_cast<unsigned long>(c.total_ms), static_cast<unsigned>(c.settle_timeouts),
                      fr_sum / static_cast<float>(n), fr_max);
}

void StaticBalancer::update(const SimState &state, SimAccumulators &accum) {
    if (!_enabled) return;
    CalibrationState &c = _calibration;
    if (c.state == CalState::Idle || c.state == CalState::Complete) return;

    if (!c.window_clamped) {
        // First tick: collapse the limit window onto the plunger where it is
        // (immediate -- this does not move it), so the slew below then carries
        // a closed window to p[0]. Otherwise the far limit would first have
        // to crawl in from the other end of the travel at 20 mm/s (10 s on a
        // 200 mm axis) before the plunger counts as held.
        c.window_clamped = true;
        accum.set_limits(state.x, state.x, true);
        return;
    }
    accum.set_limits(c.target_x, c.target_x);

    // Physics time, not millis(): sub-iterations each carry their share of
    // the loop dt, so the sum is real time at any loop rate. Clamp a stray
    // huge dt (task stall) so it cannot skip a whole settle/sample phase.
    float dt = state.dt_ms;
    if (!(dt > 0.0f)) dt = 0.0f;
    if (dt > 20.0f) dt = 20.0f;
    c.total_ms += dt;

    // Held = plunger on the point AND both limits collapsed onto it. The
    // plunger alone is not enough: while the far limit is still slewing in,
    // the window is open on one side and the plunger (driven by the measured
    // mechanism force via f_in, or coasting) is not actually pinned.
    const bool at_target = fabsf(state.x - c.target_x) <= k_reach_eps_mm &&
                           fabsf(state.x_min - c.target_x) <= k_reach_eps_mm &&
                           fabsf(state.x_max - c.target_x) <= k_reach_eps_mm;
    const float f = -c.base_force;

    if (c.state == CalState::Moving) {
        if (!at_target) {
            return;
        }
        if (c.seq == 0) {
            // Pre-position reached: start the up sweep right away. Its first
            // move (p[0] -> p[1]) establishes the upward approach.
            c.seq = 1;
            set_target_for_seq();
            return;
        }
        c.state = CalState::Settling;
        c.phase_ms = 0.0f;
        c.blk_count = 0;
        c.blk_head = 0;
        c.cur_valid = false;
        c.cur_carry_ms = 0.0f;
        c.point_timed_out = false;
        // fall through: this tick's force already counts toward the window
    }

    if (c.state == CalState::Settling) {
        c.phase_ms += dt;
        if (!at_target) {
            // Plunger pushed off the point: the window no longer describes a
            // held position. Restart it (the timeout keeps running).
            c.blk_count = 0;
            c.cur_valid = false;
            c.cur_carry_ms = 0.0f;
        } else {
            if (!c.cur_valid) {
                c.cur_min = f;
                c.cur_max = f;
                c.cur_ms = c.cur_carry_ms;
                c.cur_carry_ms = 0.0f;
                c.cur_valid = true;
            } else {
                if (f < c.cur_min) c.cur_min = f;
                if (f > c.cur_max) c.cur_max = f;
            }
            c.cur_ms += dt;
            if (c.cur_ms >= k_stable_block_ms) {
                c.blk_min[c.blk_head] = c.cur_min;
                c.blk_max[c.blk_head] = c.cur_max;
                c.blk_head = static_cast<uint8_t>((c.blk_head + 1) % k_stable_blocks);
                if (c.blk_count < k_stable_blocks) c.blk_count++;
                // Next block starts empty but keeps the time overshoot, so
                // the window length stays exact at any loop rate.
                c.cur_valid = false;
                c.cur_carry_ms = c.cur_ms - k_stable_block_ms;
            }
        }
        // Stable = a full 100 ms window of held position whose force spread
        // is below k_stable_pp_n. Waiting on the force itself (not a fixed
        // delay) adapts to the axis: a light pedal settles in tens of ms, a
        // long, heavy collective may need hundreds while the servo corrects.
        bool stable = false;
        if (at_target && c.phase_ms >= c.min_settle_ms && c.blk_count >= k_stable_blocks) {
            float lo = c.blk_min[0];
            float hi = c.blk_max[0];
            for (uint8_t i = 1; i < k_stable_blocks; i++) {
                if (c.blk_min[i] < lo) lo = c.blk_min[i];
                if (c.blk_max[i] > hi) hi = c.blk_max[i];
            }
            stable = (hi - lo) < k_stable_pp_n;
        }
        if (!stable) {
            if (c.phase_ms < k_settle_timeout_ms) {
                return;
            }
            c.point_timed_out = true;
            c.settle_timeouts++;
        }
        c.state = CalState::Sampling;
        c.phase_ms = 0.0f;
        c.sample_accum = 0.0f;
        c.sample_ms = 0.0f;
        return;
    }

    // Sampling: time-weighted mean over k_sample_ms.
    c.sample_accum += f * dt;
    c.sample_ms += dt;
    if (c.sample_ms < k_sample_ms) {
        return;
    }
    float avg = c.sample_accum / c.sample_ms;
    uint32_t point_bit = 1u << c.point_index;
    if (c.down) {
        c.samples_down[c.point_index] = avg;
        if (c.point_timed_out) c.timeout_mask_down |= point_bit;
    } else {
        c.samples_up[c.point_index] = avg;
        if (c.point_timed_out) c.timeout_mask_up |= point_bit;
    }

    c.seq++;
    if (c.seq > 2 * c.sample_count - 2) {
        finish_calibration(accum);
        return;
    }
    set_target_for_seq();
    c.state = CalState::Moving;
}

float StaticBalancer::get_force(float x_mm, float base_force) {
    if (_calibration.state != CalState::Idle && _calibration.state != CalState::Complete) {
        _calibration.base_force = base_force;
        return base_force;
    }
    if (!_tuning_enabled) {
        return base_force;
    }
    if (_count == 0 || _coeffs == nullptr || _x_half_range <= 0.0f) {
        return base_force;
    }
    float x_norm = (x_mm - _x_center) / _x_half_range;
    if (x_norm < -1.0f) {
        x_norm = -1.0f;
    } else if (x_norm > 1.0f) {
        x_norm = 1.0f;
    }

    float f_offset = _coeffs[_count - 1];
    for (int32_t idx = static_cast<int32_t>(_count) - 2; idx >= 0; --idx) {
        f_offset = (f_offset * x_norm) + _coeffs[idx];
    }
    return base_force + (_gain * f_offset);
}
