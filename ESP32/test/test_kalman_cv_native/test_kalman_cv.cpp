// KalmanCV (include/KalmanCV.h) against the plain 2x2 matrix form of the same
// constant-velocity Kalman filter, i.e. what the KALMAN<2,1,1> template computed:
// predict x = F x + B u, P = F P F' + Q; S = H P H' + R; K = P H' S^-1;
// x += K (z - H x); P = (I - K H) P.
#include <unity.h>

#include <cmath>
#include <cstdlib>

#include "KalmanCV.h"

namespace {

struct Ref {
    double x[2] = {0, 0};
    double P[2][2] = {{0, 0}, {0, 0}};
    double update(double z, double u, double dt, double q, double r) {
        const double F[2][2] = {{1, dt}, {0, 1}};
        const double Q[2][2] = {{q * dt * dt * dt * dt / 4, q * dt * dt * dt / 2}, {q * dt * dt * dt / 2, q * dt * dt}};
        double xn[2] = {F[0][0] * x[0] + F[0][1] * x[1] + u, F[1][0] * x[0] + F[1][1] * x[1]};
        double FP[2][2], Pn[2][2];
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 2; j++) FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j];
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 2; j++) Pn[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + Q[i][j];
        const double S = Pn[0][0] + r;
        const double K[2] = {Pn[0][0] / S, Pn[1][0] / S};
        const double y = z - xn[0];
        x[0] = xn[0] + K[0] * y;
        x[1] = xn[1] + K[1] * y;
        const double IKH[2][2] = {{1 - K[0], 0}, {-K[1], 1}};
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 2; j++) P[i][j] = IKH[i][0] * Pn[0][j] + IKH[i][1] * Pn[1][j];
        return x[0];
    }
};

double frand(double lo, double hi) {
    return lo + (hi - lo) * (double)rand() / (double)RAND_MAX;
}

}  // namespace

void setUp(void) {}
void tearDown(void) {}

// Same output as the matrix form over a noisy ramp-and-sine with jittered dt.
void test_matches_matrix_form(void) {
    srand(1234);
    KalmanCV kf;
    Ref ref;
    const double r = 0.0092;                                   // axis 3 boot R
    const double w = 2 * M_PI * 20.0, q = w * w * w * w * r;  // 20 Hz bandwidth
    double max_err = 0.0, max_val = 0.0;
    for (int n = 0; n < 20000; n++) {
        const double t = n * 0.00096;
        const double dt = 0.00096 + frand(-0.00005, 0.00005);
        const double z = 5.0 * sin(2 * M_PI * 1.5 * t) + 0.3 * t + frand(-0.15, 0.15);
        const double a = kf.update((float)z, 0.0f, (float)dt, (float)q, (float)r);
        const double b = ref.update(z, 0.0, dt, q, r);
        max_err = fmax(max_err, fabs(a - b));
        max_val = fmax(max_val, fabs(b));
    }
    // float vs double: well below the 0.1 g resolution of the debug stream
    TEST_ASSERT_TRUE(max_err < 1e-3 * fmax(1.0, max_val));
}

// Converges to a constant input, rate to ~0.
void test_converges_on_constant(void) {
    KalmanCV kf;
    const float r = 0.01f, w = 2.0f * (float)M_PI * 10.0f, q = w * w * w * w * r;
    float y = 0.0f;
    for (int n = 0; n < 3000; n++) y = kf.update(7.5f, 0.0f, 0.00096f, q, r);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 7.5f, y);
    TEST_ASSERT_FLOAT_WITHIN(1e-2f, 0.0f, kf.x1);
}

// NaN / inf measurements are skipped without touching the state.
void test_skips_non_finite(void) {
    KalmanCV kf;
    const float r = 0.01f, q = 1000.0f;
    for (int n = 0; n < 500; n++) kf.update(2.0f, 0.0f, 0.001f, q, r);
    const float before = kf.x0;
    TEST_ASSERT_EQUAL_FLOAT(before, kf.update(NAN, 0.0f, 0.001f, q, r));
    TEST_ASSERT_EQUAL_FLOAT(before, kf.update(INFINITY, 0.0f, 0.001f, q, r));
    TEST_ASSERT_TRUE(std::isfinite(kf.x0) && std::isfinite(kf.p00));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_matches_matrix_form);
    RUN_TEST(test_converges_on_constant);
    RUN_TEST(test_skips_non_finite);
    return UNITY_END();
}
