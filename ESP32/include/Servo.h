#include <Arduino.h>

class Servo {
    public:
        enum class State {
            Disabled,
            Enabled,
            Homing
        };
        enum class HomingDirection {
            Negative,
            Positive
        };
        enum class HomingState {
            HomeUnknown,
            Pending,
            Homed,
            LockedIn,
            LockingError,
            LockingBlocked
        };
        virtual bool setup(uint32_t steps_per_mm, uint32_t mm_per_rev, bool autohome = true);
        virtual bool home(void);
        virtual bool enable(void);
        virtual bool disable(void);
        virtual bool move_to(float position, bool blocking = false);
        virtual void move_to_slow(float position);
        virtual float get_min_pos(void);
        virtual float get_max_pos(void);
        virtual void periodic_task_func(void);
        virtual void set_reversed(bool reversed) {
            (void)reversed;
        }
        virtual void set_homing_direction(HomingDirection homing_dir) {
            (void)homing_dir;
        }
        // Step drift diagnostic: our step counter vs the pulses the drive received.
        // drift = change of that difference since lock-in (0 = no step lost or
        // gained); drift_ref = the same against the drive's (filtered) position
        // reference, for comparison; false if the servo has no such diagnostic.
        virtual bool get_step_drift(int32_t &drift, int32_t &drift_ref, int32_t &max_abs_drift, uint32_t &checks) {
            (void)drift;
            (void)drift_ref;
            (void)max_abs_drift;
            (void)checks;
            return false;
        }
        // AxisConfig.servo_continuous_steps: keep the step generator running and
        // spread each sample's steps over the sample period instead of a burst.
        virtual void set_continuous_steps(bool on) {
            (void)on;
        }
        // AxisConfig.servo_cmd_filter_01ms: drive position reference low-pass filter
        // time constant in 0.1 ms (0 = off). Applied asynchronously by the servo.
        virtual void set_cmd_filter(uint16_t tenth_ms) {
            (void)tenth_ms;
        }
        State get_state(void) {
            return _state;
        }
        HomingState get_homing_state(void) {
            return _homing_state;
        }
        void pause(void) {
            if (_locking_blocked) return;
            _locking_blocked = true;
            if (_homing_state == HomingState::LockedIn) {
                _homing_state = HomingState::LockingBlocked;
            }
        }
        void pause(uint32_t pause_time) {
            pause();
            ti_pause_end = esp_timer_get_time() + (pause_time * 1000);
        }
        void resume(void) {
            if (!_locking_blocked) return;
            _locking_blocked = false;
            if (_homing_state == HomingState::LockingBlocked) {
                _homing_state = HomingState::Homed;
            }
        }
        bool is_locked_in(void) {
            return _homing_state == HomingState::LockedIn;
        }

    protected:
        float _curr_pos = 0.0;
        bool _curr_pos_valid = false;
        bool _locking_blocked = false;
        State _state = State::Disabled;
        HomingState _homing_state = HomingState::HomeUnknown;
        int64_t ti_pause_end = 0;
};
