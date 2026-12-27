#include "SignalFilter.h"

KalmanFilter::KalmanFilter(float variance_estimate) : _time_last_observation(micros()), _variance_estimate(variance_estimate) {
    // evolution matrix. Size is <Nstate,Nstate>
    _kalman.F = {(float)1.0, 0.0, 0.0, (float)1.0};

    // command matrix.  Size is <Nstate,Ncom>
    _kalman.B = {1.0, 0.0};

    // measurement matrix. Size is <Nobs,Nstate>
    _kalman.H = {1.0, 0.0};

    // model covariance matrix. Size is <Nstate,Nstate>
    _kalman.Q = {1.0, 0.0, 0.0, 1.0};

    // measurement covariance matrix. Size is <Nobs,Nobs>
    _kalman.R = {variance_estimate};
}

// Model noise q (white-noise acceleration, (kg/s^2)^2) for the constant-velocity
// model. In steady state this filter behaves like a 2nd-order low-pass with natural
// frequency w = (q / R)^(1/4) (valid while w * dt << 1), gain peaking ~20 % near w
// and -3 dB at about 2 w, so q = w^4 * R gives the same speed on every axis
// whatever its noise level R. (Measured with debug streaming, 2026-12-27: the old
// noise_scaling setting, q = scaling * 3200, ran at ~2.7 Hz on a quiet axis and
// ~1.2 Hz on a noisy one with 25-80 ms delay; 20 Hz gives < 2 ms up to 5 Hz.)
float KalmanFilter::model_noise(float bandwidth_hz) const {
    const float w = 2.0f * (float)M_PI * effective_bandwidth_hz(bandwidth_hz);
    const float w2 = w * w;
    return w2 * w2 * _variance_estimate;
}

float KalmanFilter::filtered_value(float observation, float command, float bandwidth_hz) {
    // obtain time
    unsigned long current_time = micros();
    unsigned long elapsed_time = current_time - _time_last_observation;
    const float q = model_noise(bandwidth_hz);
    if (elapsed_time < 1) {
        elapsed_time = 1;
    }
    _time_last_observation = current_time;

    // update state transition and system covariance matrices
    float delta_t = ((float)elapsed_time) / 1000000.0f;  /// 1000000.0f; // convert to seconds
    float delta_t_pow2 = delta_t * delta_t;
    float delta_t_pow3 = delta_t_pow2 * delta_t;
    float delta_t_pow4 = delta_t_pow2 * delta_t_pow2;

    _kalman.F = {(float)1.0, delta_t, 0.0, (float)1.0};

    _kalman.B = {1.0, 0.0};

    float k_q_11 = q * (float)0.5f * delta_t_pow3;
    _kalman.Q = {q * (float)0.25f * delta_t_pow4, k_q_11, k_q_11, q * delta_t_pow2};

    // APPLY KALMAN FILTER
    _kalman.update({observation}, {command});
    return _kalman.x(0, 0);
}

float KalmanFilter::change_velocity() {
    return _kalman.x(0, 1) / 1.0f;
}
