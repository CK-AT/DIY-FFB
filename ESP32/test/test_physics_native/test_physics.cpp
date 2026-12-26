#include <algorithm>
#include <cstdio>
#include <cmath>
#include <vector>

#include <unity.h>

#include "Physics.h"
#include "OscillationGuard.h"

namespace {
void SetSimPosition(Sim &sim, float position) {
    float original_min = sim.get_x_min();
    float original_max = sim.get_x_max();
    sim.set_x_min(position, true);
    sim.set_x_max(position, true);
    float dt = 1.0f / 16.0f;
    float f_in = 0.0f;
    sim.update(dt, f_in, true);
    sim.update(dt, f_in, true);
    sim.set_x_min(original_min, true);
    sim.set_x_max(original_max, true);
}

float ComputeEnergy(Sim &sim, float k, float offset) {
    float x = sim.get_x();
    float v = sim.get_v() / 1000.0f;
    float dx = x - offset;
    float kinetic = 0.5f * sim.get_m() * v * v;
    float potential = 0.5f * k * dx * dx / 1000.0f;
    return kinetic + potential;
}

void StepSemiImplicit(Sim &sim, float &x, float &v, float dt_ms, float f_in) {
    sim.set_dt_ms(dt_ms);
    sim.set_state(x, x - (v * dt_ms / 1000.0f));
    float f_sum = sim.compute_force_sum(f_in);
    float a = f_sum / sim.get_m() * 1000.0f;
    v += a * dt_ms / 1000.0f;
    x += v * dt_ms / 1000.0f;
    sim.set_state(x, x - (v * dt_ms / 1000.0f));
}

void StepVelocityVerlet(Sim &sim, float &x, float &v, float dt_ms, float f_in) {
    sim.set_dt_ms(dt_ms);
    sim.set_state(x, x - (v * dt_ms / 1000.0f));
    float f_sum = sim.compute_force_sum(f_in);
    float a = f_sum / sim.get_m() * 1000.0f;
    float dt_s = dt_ms / 1000.0f;
    x += v * dt_s + 0.5f * a * dt_s * dt_s;
    sim.set_state(x, x - (v * dt_ms / 1000.0f));
    float f_sum_next = sim.compute_force_sum(f_in);
    float a_next = f_sum_next / sim.get_m() * 1000.0f;
    v += 0.5f * (a + a_next) * dt_s;
    sim.set_state(x, x - (v * dt_ms / 1000.0f));
}
}  // namespace

void setUp(void) {
}

void tearDown(void) {
}

void test_energy_conservation_spring_only(void) {
    constexpr float k = 2.0f;
    constexpr float m = 0.5f;
    constexpr float offset = 0.0f;
    Sim sim(m, -100.0f, 100.0f);
    Spring spring(offset, k);
    sim.add_element(&spring);
    SetSimPosition(sim, 20.0f);

    float dt = 1.0f;
    float f_in = 0.0f;
    float baseline = 0.0f;
    float max_drift = 0.0f;

    for (int step = 0; step < 20000; ++step) {
        sim.update(dt, f_in);
        if (step == 10) {
            baseline = ComputeEnergy(sim, k, offset);
        } else if (step > 10) {
            float e = ComputeEnergy(sim, k, offset);
            float drift = fabsf(e - baseline) / baseline;
            if (drift > max_drift) {
                max_drift = drift;
            }
        }
    }

    char msg[128];
    std::snprintf(msg, sizeof(msg), "max_drift=%.4f", max_drift);
    TEST_ASSERT_TRUE_MESSAGE(max_drift < 0.25f, msg);
}

void test_damper_clamped_to_stable_limit(void) {
    constexpr float m = 0.05f;
    float dt = 1.0f;
    constexpr float k = 10.0f;
    Sim sim(m, -100.0f, 100.0f);
    Damper damper(k);
    sim.add_element(&damper);
    SetSimPosition(sim, 0.0f);

    float f_in = 10.0f;
    for (int step = 0; step < 5; ++step) {
        sim.update(dt, f_in);
    }

    f_in = 0.0f;
    sim.update(dt, f_in);

    float v = sim.get_v();
    TEST_ASSERT_TRUE(std::isfinite(v));
    if (fabsf(v) > 1e-3f) {
        float k_effective = fabsf(sim.get_f_sum() / v);
        float k_limit = 2.0f * m / dt;
        TEST_ASSERT_TRUE(k_effective <= k_limit * 1.02f);
    }
}

void test_integrator_comparison_spring_only(void) {
    constexpr float k = 2.0f;
    constexpr float m = 0.5f;
    constexpr float offset = 0.0f;
    constexpr float dt = 1.0f / 1000.0f;
    Sim sim_verlet(m, -100.0f, 100.0f);
    Sim sim_semi(m, -100.0f, 100.0f);
    Sim sim_vv(m, -100.0f, 100.0f);
    Spring spring(offset, k);
    sim_verlet.add_element(&spring);
    sim_semi.add_element(&spring);
    sim_vv.add_element(&spring);

    SetSimPosition(sim_verlet, 20.0f);
    SetSimPosition(sim_semi, 20.0f);
    SetSimPosition(sim_vv, 20.0f);

    float x = sim_semi.get_x();
    float v = 0.0f;
    float x_vv = sim_vv.get_x();
    float v_vv = 0.0f;
    float f_in = 0.0f;

    float drift_verlet = 0.0f;
    float drift_semi = 0.0f;
    float drift_vv = 0.0f;
    float baseline_verlet = 0.0f;
    float baseline_semi = 0.0f;
    float baseline_vv = 0.0f;

    for (int step = 0; step < 20000000; ++step) {
        float dt_local = dt;
        sim_verlet.update(dt_local, f_in);
        StepSemiImplicit(sim_semi, x, v, dt, f_in);
        StepVelocityVerlet(sim_vv, x_vv, v_vv, dt, f_in);

        if (step == 10) {
            baseline_verlet = ComputeEnergy(sim_verlet, k, offset);
            baseline_semi = ComputeEnergy(sim_semi, k, offset);
            baseline_vv = ComputeEnergy(sim_vv, k, offset);
        } else if (step > 10) {
            float e_verlet = ComputeEnergy(sim_verlet, k, offset);
            float e_semi = ComputeEnergy(sim_semi, k, offset);
            float e_vv = ComputeEnergy(sim_vv, k, offset);
            drift_verlet = std::max(drift_verlet, fabsf(e_verlet - baseline_verlet) / baseline_verlet);
            drift_semi = std::max(drift_semi, fabsf(e_semi - baseline_semi) / baseline_semi);
            drift_vv = std::max(drift_vv, fabsf(e_vv - baseline_vv) / baseline_vv);
        }
    }

    char msg[160];
    std::snprintf(msg, sizeof(msg), "drift_verlet=%.7f drift_semi=%.7f drift_vv=%.7f", drift_verlet, drift_semi, drift_vv);
    // Bound is the true symplectic energy oscillation of the position-Verlet
    // integrator (measured ~9.5e-5, same order as the semi-implicit / velocity-
    // Verlet references ~1.6e-5). The old 3e-8 bound only held when _x was
    // float: the per-step increment fell below float ULP and the integrator
    // froze (drift exactly 0) — the same quantization that caused position-
    // dependent stiction. _x is now double, so the real bounded drift shows.
    TEST_ASSERT_TRUE_MESSAGE(drift_verlet < 0.0002f, msg);
}

void test_integrator_comparison_stiff_spring(void) {
    constexpr float k = 20.0f;
    constexpr float m = 0.5f;
    constexpr float offset = 0.0f;
    constexpr float dt = 1.0f / 1000.0f;
    Sim sim_verlet(m, -100.0f, 100.0f);
    Sim sim_semi(m, -100.0f, 100.0f);
    Sim sim_vv(m, -100.0f, 100.0f);
    Spring spring(offset, k);
    sim_verlet.add_element(&spring);
    sim_semi.add_element(&spring);
    sim_vv.add_element(&spring);

    SetSimPosition(sim_verlet, 80.0f);
    SetSimPosition(sim_semi, 80.0f);
    SetSimPosition(sim_vv, 80.0f);

    float x = sim_semi.get_x();
    float v = 0.0f;
    float x_vv = sim_vv.get_x();
    float v_vv = 0.0f;
    float f_in = 0.0f;

    float drift_verlet = 0.0f;
    float drift_semi = 0.0f;
    float drift_vv = 0.0f;
    float baseline_verlet = 0.0f;
    float baseline_semi = 0.0f;
    float baseline_vv = 0.0f;

    for (int step = 0; step < 20000000; ++step) {
        float dt_local = dt;
        sim_verlet.update(dt_local, f_in);
        StepSemiImplicit(sim_semi, x, v, dt, f_in);
        StepVelocityVerlet(sim_vv, x_vv, v_vv, dt, f_in);

        if (step == 10) {
            baseline_verlet = ComputeEnergy(sim_verlet, k, offset);
            baseline_semi = ComputeEnergy(sim_semi, k, offset);
            baseline_vv = ComputeEnergy(sim_vv, k, offset);
        } else if (step > 10) {
            float e_verlet = ComputeEnergy(sim_verlet, k, offset);
            float e_semi = ComputeEnergy(sim_semi, k, offset);
            float e_vv = ComputeEnergy(sim_vv, k, offset);
            drift_verlet = std::max(drift_verlet, fabsf(e_verlet - baseline_verlet) / baseline_verlet);
            drift_semi = std::max(drift_semi, fabsf(e_semi - baseline_semi) / baseline_semi);
            drift_vv = std::max(drift_vv, fabsf(e_vv - baseline_vv) / baseline_vv);
        }
    }

    char msg[160];
    std::snprintf(msg, sizeof(msg), "stiff drift_verlet=%.7f drift_semi=%.7f drift_vv=%.7f", drift_verlet, drift_semi, drift_vv);
    // Stiffer spring -> larger but still bounded symplectic drift (~3.0e-4).
    // Old 1e-7 bound only held with float _x frozen below ULP; see the
    // spring-only test above.
    TEST_ASSERT_TRUE_MESSAGE(drift_verlet < 0.0006f, msg);
}

void test_friction_no_input_no_drift(void) {
    Sim sim(1.0f, -100.0f, 100.0f);
    Friction friction(2.0f);
    sim.add_element(&friction);
    SetSimPosition(sim, 0.0f);

    float dt = 1.0f;
    float f_in = 0.0f;
    for (int step = 0; step < 1000; ++step) {
        sim.update(dt, f_in);
    }

    TEST_ASSERT_TRUE(fabsf(sim.get_x()) < 0.001f);
    TEST_ASSERT_TRUE(fabsf(sim.get_v()) < 0.01f);
}

void test_friction_static_holds_under_threshold(void) {
    Sim sim(1.0f, -100.0f, 100.0f);
    Friction friction(2.0f);
    sim.add_element(&friction);
    SetSimPosition(sim, 0.0f);

    float dt = 1.0f;
    float f_in = 1.0f;
    for (int step = 0; step < 1000; ++step) {
        sim.update(dt, f_in);
    }

    float x = sim.get_x();
    float v = sim.get_v();
    char msg[128];
    std::snprintf(msg, sizeof(msg), "x=%.4f v=%.4f", x, v);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(x) < 0.01f, msg);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(v) < 0.05f, msg);
}

void test_friction_kinetic_moves_above_threshold(void) {
    Sim sim(1.0f, -100.0f, 100.0f);
    Friction friction(2.0f);
    sim.add_element(&friction);
    SetSimPosition(sim, 0.0f);

    float dt = 1.0f;
    float f_in = 2.2f;
    for (int step = 0; step < 500; ++step) {
        sim.update(dt, f_in);
    }

    TEST_ASSERT_TRUE(sim.get_x() > 0.5f);
}

void test_damper_and_friction_settle_velocity(void) {
    Sim sim(1.0f, -100.0f, 100.0f);
    Damper damper(0.5f);
    Friction friction(1.0f);
    sim.add_element(&damper);
    sim.add_element(&friction);
    SetSimPosition(sim, 0.0f);

    float dt = 1.0f;
    float f_in = 5.0f;
    for (int step = 0; step < 150; ++step) {
        sim.update(dt, f_in);
    }

    f_in = 0.0f;
    for (int step = 0; step < 300; ++step) {
        sim.update(dt, f_in);
    }

    TEST_ASSERT_TRUE(fabsf(sim.get_v()) < 5.0f);
}

void test_integrator_comparison_stiff_damped_friction(void) {
    constexpr float k = 50.0f;
    constexpr float m = 0.5f;
    constexpr float offset = 0.0f;
    constexpr float dt = 1.0f / 1000.0f;
    Sim sim_verlet(m, -100.0f, 100.0f);
    Sim sim_semi(m, -100.0f, 100.0f);
    Sim sim_vv(m, -100.0f, 100.0f);
    Spring spring(offset, k);
    Damper damper(1.0f);
    Friction friction(1.0f);
    sim_verlet.add_element(&spring);
    sim_verlet.add_element(&damper);
    sim_verlet.add_element(&friction);
    sim_semi.add_element(&spring);
    sim_semi.add_element(&damper);
    sim_semi.add_element(&friction);
    sim_vv.add_element(&spring);
    sim_vv.add_element(&damper);
    sim_vv.add_element(&friction);

    SetSimPosition(sim_verlet, 80.0f);
    SetSimPosition(sim_semi, 80.0f);
    SetSimPosition(sim_vv, 80.0f);

    float x = sim_semi.get_x();
    float v = 0.0f;
    float x_vv = sim_vv.get_x();
    float v_vv = 0.0f;
    float f_in = 0.0f;

    float final_x_verlet = 0.0f;
    float final_v_verlet = 0.0f;
    float final_x_semi = 0.0f;
    float final_v_semi = 0.0f;
    float final_x_vv = 0.0f;
    float final_v_vv = 0.0f;

    for (int step = 0; step < 20000000; ++step) {
        float dt_local = dt;
        sim_verlet.update(dt_local, f_in);
        StepSemiImplicit(sim_semi, x, v, dt, f_in);
        StepVelocityVerlet(sim_vv, x_vv, v_vv, dt, f_in);
    }

    final_x_verlet = sim_verlet.get_x();
    final_v_verlet = sim_verlet.get_v();
    final_x_semi = x;
    final_v_semi = v * 1000.0f;
    final_x_vv = x_vv;
    final_v_vv = v_vv * 1000.0f;

    char msg[200];
    std::snprintf(msg, sizeof(msg),
                  "damped stiff: verlet x=%.2f v=%.2f semi x=%.2f v=%.2f vv x=%.2f v=%.2f",
                  final_x_verlet, final_v_verlet, final_x_semi, final_v_semi, final_x_vv, final_v_vv);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(final_x_verlet) < 5.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(final_x_semi) < 5.0f, msg);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(final_x_vv) < 5.0f, msg);
}

void test_friction_order_agnostic(void) {
    constexpr float k = 1.5f;
    constexpr float offset = 0.0f;
    Sim sim_a(1.0f, -100.0f, 100.0f);
    Sim sim_b(1.0f, -100.0f, 100.0f);
    Spring spring(offset, k);
    Friction friction(2.0f);
    sim_a.add_element(&friction);
    sim_a.add_element(&spring);
    sim_b.add_element(&spring);
    sim_b.add_element(&friction);

    SetSimPosition(sim_a, 10.0f);
    SetSimPosition(sim_b, 10.0f);

    float dt = 1.0f;
    float f_in = 0.5f;
    for (int step = 0; step < 500; ++step) {
        sim_a.update(dt, f_in);
        sim_b.update(dt, f_in);
    }

    float dx = fabsf(sim_a.get_x() - sim_b.get_x());
    float dv = fabsf(sim_a.get_v() - sim_b.get_v());
    char msg[128];
    std::snprintf(msg, sizeof(msg), "dx=%.4f dv=%.4f", dx, dv);
    TEST_ASSERT_TRUE_MESSAGE(dx < 0.01f, msg);
    TEST_ASSERT_TRUE_MESSAGE(dv < 0.1f, msg);
}

void test_friction_no_creep_with_small_alternating_force(void) {
    Sim sim(1.0f, -100.0f, 100.0f);
    Friction friction(2.0f, 1.5f, 0.05f);
    sim.add_element(&friction);
    SetSimPosition(sim, 0.0f);

    float dt = 1.0f;
    for (int step = 0; step < 2000; ++step) {
        float f_in = (step % 2 == 0) ? 1.0f : -1.0f;
        sim.update(dt, f_in);
    }

    float x = sim.get_x();
    float v = sim.get_v();
    char msg[128];
    std::snprintf(msg, sizeof(msg), "x=%.4f v=%.4f", x, v);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(x) < 0.05f, msg);
    TEST_ASSERT_TRUE_MESSAGE(fabsf(v) < 0.1f, msg);
}

void test_combined_damping_clamp(void) {
    constexpr float m = 0.05f;
    float dt = 1.0f;
    Sim sim(m, -100.0f, 100.0f);
    Damper damper(100.0f);
    std::vector<float> x_vect = {-100.0f, 100.0f};
    std::vector<float> k_vect = {100.0f, 100.0f};
    DampingMap damping_map(x_vect, k_vect);
    sim.add_element(&damper);
    sim.add_element(&damping_map);
    SetSimPosition(sim, 0.0f);

    float f_in = 10.0f;
    for (int step = 0; step < 10; ++step) {
        sim.update(dt, f_in);
    }

    f_in = 0.0f;
    sim.update(dt, f_in);

    float v = sim.get_v();
    if (fabsf(v) > 1e-3f) {
        float k_effective = fabsf(sim.get_f_sum() / v);
        float k_limit = 2.0f * m / dt;
        TEST_ASSERT_TRUE(k_effective <= k_limit * 1.02f);
    }
}

void test_dt_jitter_stability(void) {
    Sim sim(0.5f, -100.0f, 100.0f);
    Spring spring(0.0f, 2.0f);
    Damper damper(0.5f);
    sim.add_element(&spring);
    sim.add_element(&damper);
    SetSimPosition(sim, 20.0f);

    float f_in = 0.0f;
    for (int step = 0; step < 10000; ++step) {
        float dt = (step % 3 == 0) ? 0.25f : (step % 3 == 1 ? 1.0f : 2.0f);
        sim.update(dt, f_in);
        TEST_ASSERT_TRUE(std::isfinite(sim.get_x()));
        TEST_ASSERT_TRUE(std::isfinite(sim.get_v()));
    }
}

void test_limit_clamp_no_nan(void) {
    Sim sim(0.5f, -10.0f, 10.0f);
    Spring spring(0.0f, 5.0f);
    sim.add_element(&spring);
    SetSimPosition(sim, 9.5f);

    float dt = 1.0f;
    float f_in = 50.0f;
    for (int step = 0; step < 200; ++step) {
        sim.update(dt, f_in);
        TEST_ASSERT_TRUE(sim.get_x() <= 10.0f);
        TEST_ASSERT_TRUE(sim.get_x() >= -10.0f);
        TEST_ASSERT_TRUE(std::isfinite(sim.get_x()));
    }
}

void test_damping_map_negative_entries_clamped(void) {
    Sim sim(1.0f, -100.0f, 100.0f);
    std::vector<float> x_vect = {-100.0f, 100.0f};
    std::vector<float> k_vect = {-5.0f, -5.0f};
    DampingMap damping_map(x_vect, k_vect);
    sim.add_element(&damping_map);
    SetSimPosition(sim, 0.0f);

    float dt = 1.0f;
    float f_in = 5.0f;
    for (int step = 0; step < 50; ++step) {
        sim.update(dt, f_in);
    }

    float v = sim.get_v();
    TEST_ASSERT_TRUE(std::isfinite(v));
}

// Drive a SyncVib with a fixed dt and return the x_vib (mm) output trace.
static std::vector<float> RunSyncVib(SyncVib &vib, float dt_ms, int steps) {
    std::vector<float> trace;
    trace.reserve(steps);
    SimState state;
    state.dt_ms = dt_ms;
    for (int i = 0; i < steps; ++i) {
        SimAccumulators accum;
        vib.update(state, accum);
        trace.push_back(accum.x_vib);
    }
    return trace;
}

void test_syncvib_continuity_at_10hz(void) {
    SyncVib vib;
    float ratios[1] = {1.0f};
    vib.set_config(0.0f, ratios, 1);
    vib.on_sync(0.0f, 10.0f);  // seed fundamental = 10 Hz
    float amps[1] = {1.0f};
    vib.set_amplitudes(amps, 1);

    auto trace = RunSyncVib(vib, 1.0f, 1000);  // 1 ms dt, 1 second

    // Count zero crossings — at 10 Hz over 1 s, expect ~20 (two per cycle)
    int zero_crossings = 0;
    for (size_t i = 1; i < trace.size(); ++i) {
        if ((trace[i] >= 0.0f) != (trace[i - 1] >= 0.0f)) {
            zero_crossings++;
        }
    }
    // Allow some tolerance for the LPF settle on amplitude (starts at 0)
    TEST_ASSERT_INT_WITHIN(2, 20, zero_crossings);

    // No NaN / no discontinuities (max step between adjacent samples
    // should be much less than peak amplitude)
    for (size_t i = 1; i < trace.size(); ++i) {
        TEST_ASSERT_TRUE(std::isfinite(trace[i]));
        // 10 Hz, dt 1 ms => max delta ≈ 2*pi*10*amp*dt = 0.063, give margin
        TEST_ASSERT_LESS_THAN_FLOAT(0.2f, std::fabs(trace[i] - trace[i - 1]));
    }
}

void test_syncvib_phase_offset_90_degrees(void) {
    SyncVib pitch;
    SyncVib roll;
    float ratios[1] = {1.0f};
    pitch.set_config(0.0f, ratios, 1);
    roll.set_config((float)M_PI / 2.0f, ratios, 1);
    pitch.on_sync(0.0f, 10.0f);
    roll.on_sync(0.0f, 10.0f);
    float amps[1] = {1.0f};
    pitch.set_amplitudes(amps, 1);
    roll.set_amplitudes(amps, 1);

    auto trace_p = RunSyncVib(pitch, 1.0f, 1000);
    auto trace_r = RunSyncVib(roll, 1.0f, 1000);

    // After amp LPF settles (~250 ms), roll should equal cos(2*pi*10*t)
    // and pitch should equal sin(...). At any time t after settle, the
    // identity sin^2 + cos^2 = amp^2 must hold.
    for (size_t i = 500; i < trace_p.size(); ++i) {
        float sumsq = trace_p[i] * trace_p[i] + trace_r[i] * trace_r[i];
        TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, sumsq);
    }
}

void test_syncvib_amplitude_smoothing(void) {
    SyncVib vib;
    float ratios[1] = {1.0f};
    vib.set_config((float)M_PI / 2.0f, ratios, 1);  // cos so output starts at amp at phase=0
    vib.on_sync(0.0f, 0.001f);  // tiny fundamental so phase barely moves
    float amps[1] = {1.0f};
    vib.set_amplitudes(amps, 1);

    // Drive 200 ms (4 * tau with tau=50ms) at 1 ms dt — output should be ~0.99 of amplitude
    auto trace = RunSyncVib(vib, 1.0f, 200);

    // Final sample should be close to 1.0 (cos of nearly-zero phase, with smoothed amp ~0.99)
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, trace.back());
    // First sample should be close to 0 (amp not yet smoothed up)
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, trace.front());
}

void test_oscillation_guard_ramps_damping(void) {
    Sim sim(1.0f, -100.0f, 100.0f);
    OscillationGuard guard(1.0f, 0.2f, 0.5f, 4000, 20000, 50000, 20000, 1);
    sim.add_element(&guard);
    SetSimPosition(sim, 0.0f);

    float dt = 1.0f;
    float f_in = 0.0f;
    float v = 0.0f;
    float x = 0.0f;
    for (int step = 0; step < 50; ++step) {
        v = (step % 2 == 0) ? 2.0f : -2.0f;
        x += v * dt / 1000.0f;
        sim.set_state(x, x - (v * dt / 1000.0f));
        sim.update(dt, f_in, true);
        sim.update(dt, f_in);
    }

    TEST_ASSERT_TRUE(std::isfinite(sim.get_f_sum()));
}

// --- Function-change transition (speed cap) ---------------------------------
// Collective-like axis: 1 kg, 1 N/mm spring, near-critical damping, 250 mm span.
namespace {
constexpr float kTrM = 1.0f;
constexpr float kTrK = 1.0f;
constexpr float kTrC = 0.06f;  // critical ~0.063 N*s/mm for k=1 N/mm, m=1 kg
constexpr float kTrDt = 1.0f;  // ms
constexpr float kTrVTol = 0.05f;  // mm/s, float get_x()/get_x_prev() rounding

// Speed of the step just integrated (mm/s).
float StepSpeed(Sim &sim, float dt) {
    return (sim.get_x() - sim.get_x_prev()) * 1000.0f / dt;
}

struct TrRun {
    float t_reach_ms = -1.0f;   // first time within tol of the target
    float t_end_ms = -1.0f;     // first time in_transition() went false
    float max_cap_violation = 0.0f;  // max(|v_step| - cap) while capped
    float max_dv = 0.0f;        // max |v_step - v_step_prev|
    float max_dv_after_reach = 0.0f;
    float max_overshoot = 0.0f;
    float max_speed = 0.0f;
};

TrRun RunTransition(Sim &sim, float target, float tol, int steps, float v_prev = 0.0f,
                    float (*f_user)(int) = nullptr) {
    TrRun r;
    float dt = kTrDt;
    float dir = target > sim.get_x() ? 1.0f : -1.0f;
    for (int i = 0; i < steps; ++i) {
        float f_in = f_user ? f_user(i) : 0.0f;
        sim.update(dt, f_in);
        float v = StepSpeed(sim, dt);
        float cap = sim.get_v_cap();
        float t = (i + 1) * dt;
        if (cap >= 0.0f) {
            r.max_cap_violation = std::max(r.max_cap_violation, fabsf(v) - cap);
        }
        float dv = fabsf(v - v_prev);
        r.max_dv = std::max(r.max_dv, dv);
        if (r.t_reach_ms >= 0.0f) {
            r.max_dv_after_reach = std::max(r.max_dv_after_reach, dv);
            r.max_overshoot = std::max(r.max_overshoot, (sim.get_x() - target) * dir);
        }
        r.max_speed = std::max(r.max_speed, fabsf(v));
        v_prev = v;
        if (r.t_reach_ms < 0.0f && fabsf(sim.get_x() - target) < tol) r.t_reach_ms = t;
        if (r.t_end_ms < 0.0f && !sim.in_transition()) r.t_end_ms = t;
    }
    return r;
}
}  // namespace

void test_transition_defaults_from_zero_config(void) {
    Sim sim(1.0f, 0.0f, 100.0f);
    TEST_ASSERT_FALSE(sim.in_transition());
    TEST_ASSERT_TRUE(sim.get_v_cap() < 0.0f);
    sim.set_transition_params(0.0f, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(150.0f, sim.get_transition_v_max());
    TEST_ASSERT_EQUAL_FLOAT(300.0f, sim.get_transition_ramp_ms());
    sim.set_transition_params(80.0f, 500.0f);
    TEST_ASSERT_EQUAL_FLOAT(80.0f, sim.get_transition_v_max());
    TEST_ASSERT_EQUAL_FLOAT(500.0f, sim.get_transition_ramp_ms());
    sim.set_transition_params(0.0f, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(150.0f, sim.get_transition_v_max());
    TEST_ASSERT_EQUAL_FLOAT(300.0f, sim.get_transition_ramp_ms());
}

void test_transition_long_travel_capped(void) {
    Sim sim(kTrM, 0.0f, 250.0f);
    Spring spring(20.0f, kTrK);
    Damper damper(kTrC);
    sim.add_element(&spring);
    sim.add_element(&damper);
    SetSimPosition(sim, 20.0f);

    // New function: rest point 200 mm away. 200 N of spring force at start.
    spring.set_offset(220.0f);
    sim.start_transition();
    TrRun r = RunTransition(sim, 220.0f, 0.5f, 8000);
    printf("long: reach=%.0f ms end=%.0f ms viol=%.4f max_v=%.2f overshoot=%.3f max_dv=%.3f\n",
           r.t_reach_ms, r.t_end_ms, r.max_cap_violation, r.max_speed, r.max_overshoot, r.max_dv);

    TEST_ASSERT_TRUE(r.max_cap_violation <= kTrVTol);
    TEST_ASSERT_TRUE(r.max_speed <= 150.0f + kTrVTol);
    // distance / v_max + ramp/2 = 1333 + 150 ms; allow up to (d/v_max + ramp)
    // plus the spring's final approach.
    TEST_ASSERT_TRUE(r.t_reach_ms > 1300.0f);
    TEST_ASSERT_TRUE(r.t_reach_ms < 1333.0f + 300.0f + 300.0f);
    TEST_ASSERT_TRUE(r.max_overshoot < 5.0f);
    // Ended by settling, not by the 5 s timeout.
    TEST_ASSERT_TRUE(r.t_end_ms > 0.0f);
    TEST_ASSERT_TRUE(r.t_end_ms < 5000.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 220.0f, sim.get_x());
}

void test_transition_short_correction_smooth(void) {
    Sim sim(kTrM, 0.0f, 250.0f);
    Spring spring(100.0f, kTrK);
    Damper damper(kTrC);
    sim.add_element(&spring);
    sim.add_element(&damper);
    SetSimPosition(sim, 100.0f);

    spring.set_offset(105.0f);
    sim.start_transition();
    TrRun r = RunTransition(sim, 105.0f, 0.1f, 3000);
    printf("short: reach=%.0f ms end=%.0f ms viol=%.4f max_v=%.2f overshoot=%.3f max_dv=%.3f\n",
           r.t_reach_ms, r.t_end_ms, r.max_cap_violation, r.max_speed, r.max_overshoot, r.max_dv);

    TEST_ASSERT_TRUE(r.max_cap_violation <= kTrVTol);
    // The cap ramp (0.5 mm/s per ms) bounds the start; afterwards the free
    // dynamics (5 N / 1 kg -> 5 mm/s per ms at most) apply. No steps.
    TEST_ASSERT_TRUE(r.max_dv < 5.5f);
    TEST_ASSERT_TRUE(r.t_reach_ms > 0.0f && r.t_reach_ms < 600.0f);
    TEST_ASSERT_TRUE(r.max_overshoot < 0.5f);
    TEST_ASSERT_TRUE(r.t_end_ms > 0.0f && r.t_end_ms < 1500.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 105.0f, sim.get_x());
}

void test_transition_restart_mid_transition(void) {
    Sim sim(kTrM, 0.0f, 250.0f);
    Spring spring(20.0f, kTrK);
    Damper damper(kTrC);
    sim.add_element(&spring);
    sim.add_element(&damper);
    SetSimPosition(sim, 20.0f);

    spring.set_offset(220.0f);
    sim.start_transition();
    TrRun first = RunTransition(sim, 220.0f, 0.5f, 800);
    TEST_ASSERT_TRUE(first.max_cap_violation <= kTrVTol);
    TEST_ASSERT_TRUE(sim.in_transition());
    float v_before = StepSpeed(sim, kTrDt);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, v_before);  // riding the cap

    // Another function change: rest point back at 20 mm.
    spring.set_offset(20.0f);
    sim.start_transition();
    float dt = kTrDt;
    float f_in = 0.0f;
    sim.update(dt, f_in);
    // Restarted from the current speed, not from 0: no dead stop. The
    // plunger keeps moving the same way and only decelerates at the new
    // spring's natural rate (110 N / 1 kg = 110 mm/s per ms). The cap bounds
    // speed, not acceleration, so the reversal itself follows the spring.
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 150.0f, sim.get_v_cap());
    TEST_ASSERT_TRUE(StepSpeed(sim, dt) > 0.0f);
    TEST_ASSERT_TRUE(v_before - StepSpeed(sim, dt) < 115.0f);

    TrRun second = RunTransition(sim, 20.0f, 0.5f, 8000, StepSpeed(sim, dt));
    printf("restart: reach=%.0f ms end=%.0f ms viol=%.4f max_v=%.2f max_dv=%.3f\n",
           second.t_reach_ms, second.t_end_ms, second.max_cap_violation, second.max_speed, second.max_dv);
    TEST_ASSERT_TRUE(second.max_cap_violation <= kTrVTol);
    TEST_ASSERT_TRUE(second.max_speed <= 150.0f + kTrVTol);
    TEST_ASSERT_TRUE(second.t_reach_ms > 0.0f);
    TEST_ASSERT_TRUE(second.t_end_ms > 0.0f && second.t_end_ms < 5000.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 20.0f, sim.get_x());
}

void test_transition_settle_releases_without_jump(void) {
    Sim sim(kTrM, 0.0f, 250.0f);
    Spring spring(20.0f, kTrK);
    Damper damper(kTrC);
    sim.add_element(&spring);
    sim.add_element(&damper);
    SetSimPosition(sim, 20.0f);

    spring.set_offset(220.0f);
    sim.start_transition();
    TrRun r = RunTransition(sim, 220.0f, 0.5f, 6000);
    TEST_ASSERT_TRUE(r.t_end_ms > r.t_reach_ms);
    TEST_ASSERT_TRUE(r.t_end_ms < 5000.0f);
    TEST_ASSERT_FALSE(sim.in_transition());
    TEST_ASSERT_TRUE(sim.get_v_cap() < 0.0f);
    // Settling ends the phase at < 3 mm/s and the cap is ramped away, so
    // nothing moves at release: no velocity step after reaching the target.
    TEST_ASSERT_TRUE(r.max_dv_after_reach < 1.0f);
    TEST_ASSERT_TRUE(fabsf(sim.get_v()) < 0.5f);
}

namespace {
// A user working the axis continuously (+-40 N at 1 Hz, peak ~250 mm/s on the
// 1 N/mm spring) so it never settles.
float UserPush(int i) {
    return 40.0f * sinf(2.0f * (float)M_PI * 1.0f * (float)i / 1000.0f);
}
}  // namespace

void test_transition_timeout_while_user_pushes(void) {
    float dt = kTrDt;
    // Reference: same scenario, no transition.
    Sim ref(kTrM, 0.0f, 250.0f);
    Spring ref_spring(100.0f, kTrK);
    Damper ref_damper(kTrC);
    ref.add_element(&ref_spring);
    ref.add_element(&ref_damper);
    SetSimPosition(ref, 100.0f);
    TrRun free_run = RunTransition(ref, 1000.0f, 0.0f, 7000, 0.0f, UserPush);

    Sim sim(kTrM, 0.0f, 250.0f);
    Spring spring(100.0f, kTrK);
    Damper damper(kTrC);
    sim.add_element(&spring);
    sim.add_element(&damper);
    SetSimPosition(sim, 100.0f);
    sim.start_transition();
    TrRun r = RunTransition(sim, 1000.0f, 0.0f, 7000, 0.0f, UserPush);
    printf("timeout: end=%.0f ms viol=%.4f max_v=%.2f max_dv=%.3f (free: max_v=%.2f max_dv=%.3f)\n",
           r.t_end_ms, r.max_cap_violation, r.max_speed, r.max_dv, free_run.max_speed, free_run.max_dv);
    TEST_ASSERT_TRUE(r.max_cap_violation <= kTrVTol);
    TEST_ASSERT_TRUE(free_run.max_speed > 200.0f);  // the cap was actually hit
    // 5 s timeout + 300 ms release ramp.
    TEST_ASSERT_TRUE(r.t_end_ms > 5000.0f && r.t_end_ms < 5400.0f);
    // Neither the cap nor its release adds a velocity step: per-step dv stays
    // within the free dynamics, or the release ramp slope where the plunger
    // rides the rising cap ((10-1) * 150 mm/s over 300 ms = 4.5 mm/s per ms).
    TEST_ASSERT_TRUE(r.max_dv <= std::max(free_run.max_dv, 4.5f) + 0.1f);
}

void test_transition_moves_limits_at_cap(void) {
    // Plunger outside the new limit window: it is brought in at the ramped
    // limit rate, not snapped by the hard clamp and not crawled in at 20 mm/s.
    Sim sim(kTrM, 0.0f, 250.0f);
    Damper damper(kTrC);
    sim.add_element(&damper);
    SetSimPosition(sim, 200.0f);

    sim.set_x_min(0.0f);
    sim.set_x_max(100.0f);
    sim.start_transition();
    TrRun r = RunTransition(sim, 100.0f, 0.5f, 3000);
    printf("limits: reach=%.0f ms viol=%.4f max_v=%.2f max_dv=%.3f overshoot=%.3f\n",
           r.t_reach_ms, r.max_cap_violation, r.max_speed, r.max_dv, r.max_overshoot);
    TEST_ASSERT_TRUE(r.max_cap_violation <= kTrVTol);
    TEST_ASSERT_TRUE(r.max_speed <= 150.0f + kTrVTol);
    // The ramp start (0.5 mm/s per ms) is smooth. When the limit stops at
    // 100 mm the plunger coasts on and the damper brakes it
    // (0.06 N*s/mm * 150 mm/s / 1 kg = 9 mm/s per ms) -- no stop by the clamp.
    TEST_ASSERT_TRUE(r.max_dv < 9.5f);
    TEST_ASSERT_TRUE(r.max_overshoot < 3.0f);
    // 100 mm at 150 mm/s + ramp/2 ~ 820 ms (was 5 s at 20 mm/s).
    TEST_ASSERT_TRUE(r.t_reach_ms > 700.0f && r.t_reach_ms < 1000.0f);
    // Widening is immediate: x_min was already 0.
    TEST_ASSERT_TRUE(r.t_end_ms > 0.0f);
}

void test_no_transition_limit_slew_unchanged(void) {
    // Outside a transition, limit changes still slew at 20 mm/s (the
    // StaticBalancer and other accum overrides rely on this) and the
    // plunger speed is not capped.
    Sim sim(kTrM, 0.0f, 250.0f);
    SetSimPosition(sim, 200.0f);
    sim.set_x_max(100.0f);
    float dt = kTrDt;
    float f_in = 0.0f;
    // 250 -> 200 (2.5 s, free) then pushes the plunger to 180 (1 s).
    for (int i = 0; i < 3500; ++i) sim.update(dt, f_in);
    TEST_ASSERT_FALSE(sim.in_transition());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 180.0f, sim.get_x());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -20.0f, StepSpeed(sim, dt));

    Sim free_sim(kTrM, 0.0f, 250.0f);
    Spring spring(20.0f, kTrK);
    free_sim.add_element(&spring);
    SetSimPosition(free_sim, 20.0f);
    spring.set_offset(220.0f);
    float max_v = 0.0f;
    for (int i = 0; i < 100; ++i) {
        free_sim.update(dt, f_in);
        max_v = std::max(max_v, fabsf(StepSpeed(free_sim, dt)));
    }
    TEST_ASSERT_TRUE(max_v > 1000.0f);
}

void test_sync_position(void) {
    Sim sim(kTrM, 0.0f, 250.0f);
    SetSimPosition(sim, 100.0f);
    // Moving at 50 mm/s; the published (float) position matches -> untouched.
    sim.set_state(100.05f, 100.0f);
    sim.sync_position(sim.get_x());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 100.0f, sim.get_x_prev());
    // Sim drifted while the axis followed another one -> re-anchored at rest.
    sim.sync_position(150.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 150.0f, sim.get_x());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 150.0f, sim.get_x_prev());
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_energy_conservation_spring_only);
    RUN_TEST(test_damper_clamped_to_stable_limit);
    RUN_TEST(test_integrator_comparison_spring_only);
    RUN_TEST(test_integrator_comparison_stiff_spring);
    RUN_TEST(test_friction_no_input_no_drift);
    RUN_TEST(test_friction_static_holds_under_threshold);
    RUN_TEST(test_friction_kinetic_moves_above_threshold);
    RUN_TEST(test_damper_and_friction_settle_velocity);
    RUN_TEST(test_friction_order_agnostic);
    RUN_TEST(test_friction_no_creep_with_small_alternating_force);
    RUN_TEST(test_combined_damping_clamp);
    RUN_TEST(test_dt_jitter_stability);
    RUN_TEST(test_limit_clamp_no_nan);
    RUN_TEST(test_damping_map_negative_entries_clamped);
    RUN_TEST(test_oscillation_guard_ramps_damping);
    RUN_TEST(test_syncvib_continuity_at_10hz);
    RUN_TEST(test_syncvib_phase_offset_90_degrees);
    RUN_TEST(test_syncvib_amplitude_smoothing);
    RUN_TEST(test_transition_defaults_from_zero_config);
    RUN_TEST(test_transition_long_travel_capped);
    RUN_TEST(test_transition_short_correction_smooth);
    RUN_TEST(test_transition_restart_mid_transition);
    RUN_TEST(test_transition_settle_releases_without_jump);
    RUN_TEST(test_transition_timeout_while_user_pushes);
    RUN_TEST(test_transition_moves_limits_at_cap);
    RUN_TEST(test_no_transition_limit_slew_unchanged);
    RUN_TEST(test_sync_position);
    // RUN_TEST(test_integrator_comparison_stiff_damped_friction);
    return UNITY_END();
}
