#include "SignalFilter.h"

#include <Arduino.h>  // micros(); came in through Kalman.h before

KalmanFilter::KalmanFilter(float variance_estimate) : _time_last_observation(micros()), _variance_estimate(variance_estimate) {
    // state and covariance start at 0, as with the KALMAN<> template before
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
    unsigned long current_time = micros();
    unsigned long elapsed_time = current_time - _time_last_observation;
    if (elapsed_time < 1) {
        elapsed_time = 1;
    }
    _time_last_observation = current_time;
    const float delta_t = ((float)elapsed_time) * 1.0e-6f;  // s
    return _cv.update(observation, command, delta_t, model_noise(bandwidth_hz), _variance_estimate);
}

float KalmanFilter::change_velocity() {
    return _cv.x1;
}
