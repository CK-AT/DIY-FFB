#pragma once

#include <math.h>

// Constant-velocity Kalman filter: 2 states (value, rate of change), 1 scalar
// measurement. Written out instead of the generic KALMAN<2,1,1> template (Kalman +
// BasicLinearAlgebra): same equations in the same order (predict x = F x + B u,
// P = F P F' + Q; gain K = P H' / (H P H' + R); x += K (z - H x); P = (I - K H) P,
// with F = [1 dt; 0 1], H = [1 0], B = [1 0], Q = q [dt^4/4 dt^3/2; dt^3/2 dt^2]),
// but as plain float arithmetic without matrix temporaries: the axis loop's "flt"
// section was ~50-70 us. Header-only, no Arduino dependency (native tests).
struct KalmanCV {
    float x0 = 0.0f;  // value
    float x1 = 0.0f;  // rate of change per second
    float p00 = 0.0f, p01 = 0.0f, p10 = 0.0f, p11 = 0.0f;

    // z: measurement, u: command added to the value, dt in s, q: model noise,
    // r: measurement noise variance. Returns the filtered value.
    float update(float z, float u, float dt, float q, float r) {
        if (!(z == z) || fabsf(z) > 3.0e38f) return x0;  // NaN / inf: skip, like the library
        // predict
        x0 += dt * x1 + u;
        const float dt2 = dt * dt;
        const float dt3 = dt2 * dt;
        const float dt4 = dt2 * dt2;
        const float n00 = p00 + dt * (p10 + p01) + dt2 * p11 + q * 0.25f * dt4;
        const float n01 = p01 + dt * p11 + q * 0.5f * dt3;
        const float n10 = p10 + dt * p11 + q * 0.5f * dt3;
        const float n11 = p11 + q * dt2;
        // estimate
        const float s = n00 + r;
        if (s == 0.0f) {  // library: S not invertible -> P reset, no correction
            p00 = p01 = p10 = p11 = 0.0f;
            return x0;
        }
        const float k0 = n00 / s;
        const float k1 = n10 / s;
        const float y = z - x0;
        x0 += k0 * y;
        x1 += k1 * y;
        p00 = (1.0f - k0) * n00;
        p01 = (1.0f - k0) * n01;
        p10 = n10 - k1 * n00;
        p11 = n11 - k1 * n01;
        return x0;
    }
};
