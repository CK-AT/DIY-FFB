#include <cmath>
#include <cstdio>
#include <vector>

#include <unity.h>

#include "Physics.h"
#include "StaticBalancer.h"

namespace {

constexpr float kPi = 3.14159265f;

// Synthetic mechanism on the plunger: a position-dependent static force
// (weight + spring) plus Coulomb friction that stays loaded in the direction
// of the last motion once the plunger stops. Optional disturbance on top.
struct Mechanism {
    float fc = 0.0f;           // Coulomb friction (N)
    float fr_state = 0.0f;     // friction currently loaded
    // disturbance: amplitude * exp(-t/tau) * sin(2*pi*hz*t), t since arrival
    float dist_amp = 0.0f;
    float dist_tau_ms = 0.0f;  // 0 = never decays
    float dist_hz = 8.0f;

    static float static_force(float x) {
        float d = x - 100.0f;
        return 20.0f + 0.05f * d + 5e-4f * d * d;
    }
};

struct PointLog {
    int index;
    bool down;
    float settle_ms;   // Settling -> Sampling
    float sample_ms;   // Sampling duration
    float target_x;
};

struct RunResult {
    bool done = false;
    StaticBalanceResultData data;
    std::vector<float> up;
    std::vector<float> down;
    std::vector<PointLog> points;
    float x_lo = 1e9f;
    float x_hi = -1e9f;
    float t_ms = 0.0f;
};

// Drives StaticBalancer through Sim exactly like Main.cpp: get_force() with
// the measured contact force, then sim.update(). dt_fn(i) gives the tick dt.
template <typename DtFn>
RunResult RunCalibration(Mechanism mech, float x_start, float x_min, float x_max, DtFn dt_fn,
                         float t_limit_ms = 120000.0f) {
    RunResult r;
    StaticBalancer sb;
    Sim sim(1.0f, x_min, x_max);
    sim.set_x_min(x_min, true);
    sim.set_x_max(x_max, true);
    sim.sync_position(x_start);
    sim.add_element(&sb);
    sb.start_calibration(x_min, x_max);

    float x_prev = x_start;
    bool was_settling = false;
    bool was_sampling = false;
    float settle_start = 0.0f;
    float sample_start = 0.0f;
    float settle_len = 0.0f;
    float since_arrival = 0.0f;
    for (long i = 0; r.t_ms < t_limit_ms; i++) {
        float dt = dt_fn(i);
        float x = sim.get_x();
        float v = (x - x_prev) / dt;
        x_prev = x;
        if (v > 1e-4f) mech.fr_state = mech.fc;
        if (v < -1e-4f) mech.fr_state = -mech.fc;
        bool settling = sb.is_settling();
        bool sampling = sb.is_sampling();
        if (settling && !was_settling) {
            settle_start = r.t_ms;
            since_arrival = 0.0f;
        }
        if (sampling && !was_sampling) {
            sample_start = r.t_ms;
            settle_len = r.t_ms - settle_start;
        }
        if (!sampling && was_sampling) {
            r.points.push_back({-1, false, settle_len, r.t_ms - sample_start, 0.0f});
        }
        if (sampling && !was_sampling) {
            // remember index/direction at the start of the sample
            r.points.push_back({sb.get_target_index(), sb.is_down_sweep(), settle_len, -1.0f, sb.get_target_x()});
        }
        was_settling = settling;
        was_sampling = sampling;

        float dist = 0.0f;
        if (mech.dist_amp != 0.0f) {
            float env = mech.dist_tau_ms > 0.0f ? std::exp(-since_arrival / mech.dist_tau_ms) : 1.0f;
            dist = mech.dist_amp * env * std::sin(2.0f * kPi * mech.dist_hz * since_arrival / 1000.0f);
        }
        since_arrival += dt;
        // Load cell reads the mechanism pushing back on the plunger.
        float base = -(Mechanism::static_force(x) + mech.fr_state + dist);
        sb.get_force(x, base);
        float f_in = 0.0f;
        sim.update(dt, f_in);
        r.t_ms += dt;
        float xn = sim.get_x();
        if (xn < r.x_lo) r.x_lo = xn;
        if (xn > r.x_hi) r.x_hi = xn;

        StaticBalanceResultData d;
        if (sb.calibration_done(d)) {
            if (was_sampling) {
                r.points.push_back({-1, false, settle_len, r.t_ms - sample_start, 0.0f});
            }
            r.done = true;
            r.data = d;
            r.up.assign(d.samples_up, d.samples_up + d.count);
            r.down.assign(d.samples_down, d.samples_down + d.count);
            break;
        }
    }
    // Collapse the start/end entries into one per point.
    std::vector<PointLog> merged;
    for (size_t k = 0; k + 1 < r.points.size(); k += 2) {
        PointLog p = r.points[k];
        p.sample_ms = r.points[k + 1].sample_ms;
        merged.push_back(p);
    }
    r.points = merged;
    return r;
}

float Dt1(long) {
    return 1.0f;
}

}  // namespace

void setUp(void) {
}

void tearDown(void) {
}

void test_recovers_static_curve_and_friction(void) {
    Mechanism m;
    m.fc = 3.0f;
    RunResult r = RunCalibration(m, 50.0f, 0.0f, 200.0f, Dt1);
    TEST_ASSERT_TRUE(r.done);
    TEST_ASSERT_EQUAL_UINT16(32, r.data.count);
    TEST_ASSERT_EQUAL_UINT16(0, r.data.settle_timeouts);
    for (uint16_t i = 0; i < r.data.count; i++) {
        float x = r.data.x_min + r.data.step * i;
        float stat = 0.5f * (r.up[i] + r.down[i]);
        float fr = 0.5f * (r.up[i] - r.down[i]);
        TEST_ASSERT_FLOAT_WITHIN(0.05f, Mechanism::static_force(x), stat);
        TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, fr);
    }
    // The one-way (up) curve alone is biased by the friction -- the reason
    // for the second sweep.
    for (uint16_t i = 1; i + 1 < r.data.count; i++) {
        float x = r.data.x_min + r.data.step * i;
        TEST_ASSERT_FLOAT_WITHIN(0.05f, Mechanism::static_force(x) + 3.0f, r.up[i]);
        TEST_ASSERT_FLOAT_WITHIN(0.05f, Mechanism::static_force(x) - 3.0f, r.down[i]);
    }
    printf("200 mm / 32 points: %.1f s\n", r.data.duration_ms / 1000.0f);
}

void test_sweep_order_and_travel_ends(void) {
    Mechanism m;
    RunResult r = RunCalibration(m, 40.0f, 10.0f, 70.0f, Dt1);
    TEST_ASSERT_TRUE(r.done);
    const int n = r.data.count;
    TEST_ASSERT_EQUAL_INT(32, n);
    // 2N-2 measured points: up 1..N-1, then down N-2..0. p[0] is never
    // sampled on the way up (can't be approached from below), p[N-1] only
    // once (can't be approached from above).
    TEST_ASSERT_EQUAL_INT(2 * n - 2, (int)r.points.size());
    for (int k = 0; k < n - 1; k++) {
        TEST_ASSERT_EQUAL_INT(k + 1, r.points[k].index);
        TEST_ASSERT_FALSE(r.points[k].down);
    }
    for (int k = 0; k < n - 1; k++) {
        TEST_ASSERT_EQUAL_INT(n - 2 - k, r.points[n - 1 + k].index);
        TEST_ASSERT_TRUE(r.points[n - 1 + k].down);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 70.0f, r.points[n - 2].target_x);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f, r.points.back().target_x);
    // Plunger never leaves the travel window.
    TEST_ASSERT_TRUE(r.x_lo >= 10.0f - 1e-3f);
    TEST_ASSERT_TRUE(r.x_hi <= 70.0f + 1e-3f);
}

void test_three_point_minimum(void) {
    // Explicitly coarse step: forced to >= 3 points.
    StaticBalancer sb;
    Sim sim(1.0f, 0.0f, 10.0f);
    sim.set_x_min(0.0f, true);
    sim.set_x_max(10.0f, true);
    sim.add_element(&sb);
    sb.start_calibration(0.0f, 10.0f, 100.0f);
    StaticBalanceResultData d;
    float dt = 1.0f, f_in = 0.0f;
    bool done = false;
    for (int i = 0; i < 20000 && !done; i++) {
        sb.get_force(sim.get_x(), -(1.0f));
        sim.update(dt, f_in);
        done = sb.calibration_done(d);
    }
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_EQUAL_UINT16(3, d.count);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.0f, d.step);
    for (int i = 0; i < 3; i++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, d.samples_up[i]);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, d.samples_down[i]);
    }
}

void test_settle_waits_for_stability(void) {
    Mechanism m;
    m.dist_amp = 5.0f;        // 10 N p-p right after arrival
    m.dist_tau_ms = 150.0f;   // 2*A*exp(-t/tau) < 0.5 N after 150*ln(20) = 450 ms
    RunResult r = RunCalibration(m, 0.0f, 0.0f, 20.0f, Dt1);
    TEST_ASSERT_TRUE(r.done);
    TEST_ASSERT_EQUAL_UINT16(0, r.data.settle_timeouts);
    for (const PointLog &p : r.points) {
        TEST_ASSERT_TRUE(p.settle_ms > 380.0f);
        TEST_ASSERT_TRUE(p.settle_ms < 600.0f);
    }
    for (uint16_t i = 0; i < r.data.count; i++) {
        float x = r.data.x_min + r.data.step * i;
        TEST_ASSERT_FLOAT_WITHIN(0.1f, Mechanism::static_force(x), 0.5f * (r.up[i] + r.down[i]));
    }
}

void test_settle_quiet_force_uses_min_window(void) {
    Mechanism m;
    RunResult r = RunCalibration(m, 0.0f, 0.0f, 20.0f, Dt1);
    TEST_ASSERT_TRUE(r.done);
    for (const PointLog &p : r.points) {
        // a full window is needed, nothing more
        TEST_ASSERT_FLOAT_WITHIN(2.0f, StaticBalancer::k_stable_blocks * StaticBalancer::k_stable_block_ms, p.settle_ms);
    }
}

void test_settle_timeout_counted(void) {
    Mechanism m;
    m.dist_amp = 2.0f;        // never decays: always 4 N p-p
    RunResult r = RunCalibration(m, 0.0f, 0.0f, 20.0f, Dt1);
    TEST_ASSERT_TRUE(r.done);
    const int n = r.data.count;
    TEST_ASSERT_EQUAL_UINT16(2 * n - 2, r.data.settle_timeouts);
    uint32_t all = (n >= 32) ? 0xFFFFFFFFu : ((1u << n) - 1u);
    TEST_ASSERT_EQUAL_HEX32(all, r.data.timeout_mask_up);
    TEST_ASSERT_EQUAL_HEX32(all, r.data.timeout_mask_down);
    for (const PointLog &p : r.points) {
        TEST_ASSERT_FLOAT_WITHIN(2.0f, StaticBalancer::k_settle_timeout_ms, p.settle_ms);
    }
}

void test_averaging_is_time_based(void) {
    Mechanism m;
    m.fc = 2.0f;
    RunResult fast = RunCalibration(m, 0.0f, 0.0f, 20.0f, [](long) { return 0.25f; });
    // irregular loop: alternating 0.5 / 1.7 ms
    RunResult slow = RunCalibration(m, 0.0f, 0.0f, 20.0f, [](long i) { return (i & 1) ? 1.7f : 0.5f; });
    TEST_ASSERT_TRUE(fast.done);
    TEST_ASSERT_TRUE(slow.done);
    TEST_ASSERT_EQUAL_size_t(fast.points.size(), slow.points.size());
    for (size_t k = 0; k < fast.points.size(); k++) {
        TEST_ASSERT_FLOAT_WITHIN(0.5f, StaticBalancer::k_sample_ms, fast.points[k].sample_ms);
        TEST_ASSERT_FLOAT_WITHIN(2.0f, StaticBalancer::k_sample_ms, slow.points[k].sample_ms);
    }
    for (uint16_t i = 0; i < fast.data.count; i++) {
        TEST_ASSERT_FLOAT_WITHIN(0.02f, fast.up[i], slow.up[i]);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, fast.down[i], slow.down[i]);
    }
    // Same physical duration regardless of loop rate.
    // (per-phase tick quantisation of up to one dt is allowed)
    TEST_ASSERT_FLOAT_WITHIN(0.02f * fast.data.duration_ms, (float)fast.data.duration_ms, (float)slow.data.duration_ms);
}

void test_poly_applied_when_idle(void) {
    StaticBalancer sb;
    float coeffs[5] = {1.0f, 2.0f, 0.0f, 0.0f, 0.0f};
    sb.set_poly(coeffs, 5, 50.0f, 50.0f);
    sb.set_tuning(true, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.0f + 1.0f + 2.0f * 0.5f, sb.get_force(75.0f, 10.0f));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_recovers_static_curve_and_friction);
    RUN_TEST(test_sweep_order_and_travel_ends);
    RUN_TEST(test_three_point_minimum);
    RUN_TEST(test_settle_waits_for_stability);
    RUN_TEST(test_settle_quiet_force_uses_min_window);
    RUN_TEST(test_settle_timeout_counted);
    RUN_TEST(test_averaging_is_time_based);
    RUN_TEST(test_poly_applied_when_idle);
    return UNITY_END();
}
