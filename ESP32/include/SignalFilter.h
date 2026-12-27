#pragma once

#include <Kalman.h>

static constexpr int k_n_obs = 1;    // 1 filter input:   observed value
static constexpr int k_n_state = 2;  // 2 filter outputs: change & velocity
static constexpr int k_n_com = 1;    // Number of commands, u vector

class KalmanFilter {
    private:
        KALMAN<k_n_state, k_n_obs, k_n_com> _kalman;
        unsigned long _time_last_observation;
        float _variance_estimate;  // R, measurement noise variance (kg^2)
        float model_noise(float bandwidth_hz) const;

    public:
        KalmanFilter(float variance_estimate);

        // Default natural frequency when the config says 0.
        static constexpr float k_default_bandwidth_hz = 10.0f;
        // bandwidth_hz: natural frequency in Hz (<= 0 -> k_default_bandwidth_hz).
        float filtered_value(float observation, float command, float bandwidth_hz);
        float change_velocity();
        static float effective_bandwidth_hz(float bandwidth_hz) {
            return bandwidth_hz > 0.0f ? bandwidth_hz : k_default_bandwidth_hz;
        }
        float variance_estimate() const {
            return _variance_estimate;
        }
};
