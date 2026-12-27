#include "FastNonAccelStepper.h"

#include <driver/mcpwm.h>
#include <driver/pcnt.h>
#include <esp_timer.h>
#include <hal/gpio_ll.h>
#include <hal/mcpwm_ll.h>
#include <hal/pcnt_ll.h>
#include <soc/gpio_struct.h>
#include <soc/mcpwm_struct.h>
#include <soc/pcnt_struct.h>

#include "LogOutput.h"

/************************************************************************/
/*								Defines */
/************************************************************************/
#define MAX_SPEED_IN_HZ (int32_t)500000
#define MAX_ALLOWED_POSITION_CHANGE_PER_CYCLE (int32_t)32767
#define PWM_DUTY_CYCLE 50.0f
#define PCNT_MIN_MAX_THRESHOLD 32767  // INT16_MAX = (2^15)-1 = 32767
#define POSITION_TRIGGER_THRESHOLD 1
#define PCNT_FILTER_VALUE 1
#define MCPWM_PCNT_MAX_ALLOWED_MOVEMENT_IN_OPPOSITE_DIR_TILL_STOP 50
// Continuous mode: lowest pulse rate. 2.5 kHz = 400 us period, so a stop requested
// in one sample has always finished (STOP_EMPTY lets the period run out) before
// the next sample, where a direction change may then switch DIR.
#define CONT_MIN_SPEED_IN_HZ (uint32_t)2500
// DIR setup time before the first STEP edge after a direction change
#define DIR_SETUP_US 5

/************************************************************************/
/*								Implementation */
/************************************************************************/
FastNonAccelStepper::FastNonAccelStepper(uint8_t step_pin, uint8_t dir_pin, bool invert_motor_dir)
    : _step_pin(step_pin),
      _dir_pin(dir_pin),
      _target_position(0),
      _max_speed(MAX_SPEED_IN_HZ),
      _overflow_count(0),
      _pcnt_queue(nullptr),
      _invert_motor_direction(invert_motor_dir),
      _zero_position_i32(0) {
    begin(_step_pin, _dir_pin, _invert_motor_direction);
}

void FastNonAccelStepper::begin(uint8_t step_pin, uint8_t dir_pin, bool invert_motor_dir) {
    // set dir logic for counting
    // 1) If invert_motor_dir == false, the DIR_PIN == HIGH, when motor moving forward and DIR_PIN == LOW, when motor moving backwards
    // 2) If invert_motor_dir == false, the PCNT counter should go up, when DIR_PIN == HIGH
    if (false == invert_motor_dir) {
        _dir_level_forward_b = LOW;
        _dir_level_backward_b = HIGH;
        _dir_pcnt_lctrl_mode_b = PCNT_MODE_KEEP;
        _dir_pcnt_hctrl_mode_b = PCNT_MODE_REVERSE;
    } else {
        _dir_level_forward_b = HIGH;
        _dir_level_backward_b = LOW;
        _dir_pcnt_lctrl_mode_b = PCNT_MODE_REVERSE;
        _dir_pcnt_hctrl_mode_b = PCNT_MODE_KEEP;
    }

    // init MCPWM and PCNTs
    init_mcpwm();
    init_pcnt_multiturn();
    init_pcnt_control();

    pinMode(_step_pin, OUTPUT);
    pinMode(_dir_pin, OUTPUT);
    digitalWrite(_step_pin, LOW);
    digitalWrite(_dir_pin, LOW);

    // configure pin modes
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, _step_pin);

    // connect PCNT to GPIO pin
    gpio_iomux_in(_step_pin, PCNT_SIG_CH0_IN0_IDX);
    gpio_iomux_in(_step_pin, PCNT_SIG_CH0_IN1_IDX);

    // reset pcnt counters
    pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_counter_clear(PCNT_UNIT_1);

    // make sure mcpwm is stopped
    force_stop();
}

void FastNonAccelStepper::set_max_speed(uint32_t speed) {
    // Constrain the speed to valid limits
    _max_speed = constrain(speed, 1, MAX_SPEED_IN_HZ);

    // Update the MCPWM timer with the new frequency
    if (_max_speed > 0) {
        set_pwm_frequency(_max_speed);
        force_stop();
    } else {
        force_stop();
    }
}

void FastNonAccelStepper::move(long steps_to_move, bool blocking) {
    // stop previous move
    force_stop();
    // coming from continuous mode: back to immediate register updates and max rate
    if (_cont_period_us > 0 || _pwm_freq != _max_speed) {
        wait_period_done();
        set_update_on_tez(false);
        if (_pwm_freq != _max_speed) set_pwm_frequency(_max_speed);
    }
    _run_dir = 0;  // this path sets DIR itself
    _reversing = false;

    long abs_steps_to_move = abs(steps_to_move);

    if (abs_steps_to_move > POSITION_TRIGGER_THRESHOLD) {
        // calculate number of required pcnt wraps
        long numb_wraps = 0;  // abs_steps_to_move / PCNT_MIN_MAX_THRESHOLD;

        long abs_steps_to_move_helper = abs_steps_to_move;
        for (uint8_t idx = 0; idx < 100; idx++) {
            if (abs_steps_to_move_helper > PCNT_MIN_MAX_THRESHOLD) {
                abs_steps_to_move_helper -= PCNT_MIN_MAX_THRESHOLD;
                numb_wraps++;
            } else {
                break;
            }
        }

        long limit;
        if (numb_wraps > 0) {
            limit = abs_steps_to_move / numb_wraps;
        } else {
            limit = abs_steps_to_move;
        }

        int16_t limit_i16 = constrain(limit, 0, PCNT_MIN_MAX_THRESHOLD);

        int16_t high_limit;
        int16_t low_limit;
        // 1) set DIR pin
        // 2) define upper limit for control pcnt
        // 3) define lower limit for control pcnt
        if (steps_to_move > 0) {
            set_dir(true);  // writes DIR (+ setup time) only when it changes
            high_limit = limit_i16;  // absPositionChange - 1;
            low_limit = -MCPWM_PCNT_MAX_ALLOWED_MOVEMENT_IN_OPPOSITE_DIR_TILL_STOP;
        } else {
            set_dir(false);
            high_limit = MCPWM_PCNT_MAX_ALLOWED_MOVEMENT_IN_OPPOSITE_DIR_TILL_STOP;
            low_limit = -limit_i16;  //-(absPositionChange - 1);
        }

        // parameterize control pcnt
        arm_limits(high_limit, low_limit, numb_wraps);

        // Serial.printf("Hlim: %d,    LLim: %d,    wraps: %d\n", high_limit, low_limit, numb_wraps);

        // start mcpwm (the DIR setup wait is in set_dir(), only after a change)
        _is_running = true;
        mcpwm_ll_timer_set_start_stop_command(&MCPWM0, 0, MCPWM_TIMER_START_NO_STOP);

        if (blocking) {
            while (is_running()) {
                delay(1);

                /*int16_t pulse_count_local = 0;
                pcnt_get_counter_value(PCNT_UNIT_1, &pulse_count_local);
                Serial.printf( "CurPos: %d,    CtrlPos:%d,    overfl: %d\n", get_current_position(), pulse_count_local, _overflow_count_control);
                delay(30);*/
            }
        }
    }
}

// mcpwm_set_frequency() keeps the duty cycle by scaling the previous compare value
// by new/old period with truncation; with the legacy driver's 1 MHz timer clock the
// max speed is a 2-tick period, so frequent changes (continuous mode: one per
// sample) let it decay to 0 % duty, i.e. no pulses at all (seen in 0.4.25).
// Re-set the duty cycle explicitly after every change.
void FastNonAccelStepper::set_pwm_frequency(uint32_t freq) {
    mcpwm_set_frequency(MCPWM_UNIT_0, MCPWM_TIMER_0, freq);
    mcpwm_set_duty(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, PWM_DUTY_CYCLE);
    _pwm_freq = freq;
}

// Period and compare value: update at the end of the running period (TEZ) or at
// once. The legacy driver's mcpwm_set_frequency() may apply a shorter period at
// once while the counter is already past it; the counter then runs to the end of
// its 16-bit range (up to ~65 ms without pulses) before the catch-up: continuous
// mode (0.4.31) felt "extremely jittery and abrupt". In continuous mode the rate
// is therefore written directly, latched at TEZ.
void FastNonAccelStepper::set_update_on_tez(bool on_tez) {
    if (on_tez) {
        mcpwm_ll_timer_enable_update_period_on_tez(&MCPWM0, 0, true);
        mcpwm_ll_operator_enable_update_compare_on_tez(&MCPWM0, 0, 0, true);
    } else {
        mcpwm_ll_timer_update_period_at_once(&MCPWM0, 0);
        mcpwm_ll_operator_update_compare_at_once(&MCPWM0, 0, 0);
    }
}

// After force_stop() the running period still completes (STOP_EMPTY). Before the
// period may be changed "at once" (back to the legacy burst path), wait for that,
// for the same reason as above. At most one period: <= 400 us in continuous mode.
void FastNonAccelStepper::wait_period_done() {
    if (_pwm_freq == 0) return;
    const int64_t period_us = (int64_t)(1000000UL / _pwm_freq) + 2;
    const int64_t elapsed = esp_timer_get_time() - _stop_time_us;
    if (elapsed < period_us) delayMicroseconds((uint32_t)(period_us - elapsed));
}

// Continuous mode rate change (timer 0, operator 0, comparator A, 50 % duty).
void FastNonAccelStepper::set_pwm_frequency_on_tez(uint32_t freq) {
    uint32_t peak = _timer_hz / freq;
    if (peak < 2) peak = 2;
    if (peak > 65535) peak = 65535;
    // Always latched at the end of the running period, never "at once": the pulses
    // are spread over the whole sample period, so the last period of a sample often
    // still runs out (STOP_EMPTY) when the next sample starts, although the control
    // ISR has already cleared _is_running. 0.4.36/37 wrote "at once" when not
    // _is_running; whenever the timer was already past the new, shorter period it
    // counted on to 65535 (up to ~65 ms without pulses at 1 MHz) and then caught
    // up: "jumps at irregular intervals". Set every time: a blocking burst move in
    // between switches to "at once".
    set_update_on_tez(true);
    mcpwm_ll_timer_set_peak(&MCPWM0, 0, peak, false);
    mcpwm_ll_operator_set_compare_value(&MCPWM0, 0, 0, peak / 2);
    _pwm_freq = freq;
}

// Control counter (PCNT unit 1): stop the generator after the given number of
// pulses. Register access instead of the legacy driver (7 calls with a spinlock
// each). The new limits are only loaded by a counter reset, so the clear comes
// after setting them.
void FastNonAccelStepper::arm_limits(int16_t high_limit, int16_t low_limit, int wraps) {
    _overflow_count_control = wraps;
    pcnt_ll_stop_count(&PCNT, 1);
    pcnt_ll_set_high_limit_value(&PCNT, 1, high_limit);
    pcnt_ll_set_low_limit_value(&PCNT, 1, low_limit);
    pcnt_ll_enable_high_limit_event(&PCNT, 1, true);
    pcnt_ll_enable_low_limit_event(&PCNT, 1, true);
    pcnt_ll_clear_count(&PCNT, 1);
    pcnt_ll_start_count(&PCNT, 1);
}

void FastNonAccelStepper::arm_control_counter(int8_t dir, int16_t steps) {
    const int16_t high_limit = dir > 0 ? steps : (int16_t)MCPWM_PCNT_MAX_ALLOWED_MOVEMENT_IN_OPPOSITE_DIR_TILL_STOP;
    const int16_t low_limit = dir > 0 ? (int16_t)-MCPWM_PCNT_MAX_ALLOWED_MOVEMENT_IN_OPPOSITE_DIR_TILL_STOP : (int16_t)-steps;
    arm_limits(high_limit, low_limit, 0);
}

// DIR output: written only when the level changes, then the setup time before
// the next STEP edge (burst mode used to rewrite DIR and wait 5 us on every
// move). Every DIR write must go through here, or _dir_out goes stale.
bool FastNonAccelStepper::set_dir(bool forward) {
    const int8_t level = forward ? (_dir_level_forward_b ? 1 : 0) : (_dir_level_backward_b ? 1 : 0);
    if (level == _dir_out) return false;
    gpio_ll_set_level(&GPIO, (gpio_num_t)_dir_pin, (uint32_t)level);
    _dir_out = level;
    delayMicroseconds(DIR_SETUP_US);
    return true;
}

void FastNonAccelStepper::set_continuous_mode(uint32_t period_us) {
    if (period_us == _cont_period_us) return;
    _cont_period_us = period_us;
    // either way, start from a clean state at the max rate
    force_stop();
    wait_period_done();
    set_update_on_tez(false);
    if (_pwm_freq != _max_speed) set_pwm_frequency(_max_speed);
    if (period_us > 0) set_update_on_tez(true);
    _run_dir = 0;
    _reversing = false;
}

// Continuous mode (first spread attempt 0.4.22-0.4.26 stopped and restarted the
// generator every sample and cut moves off mid-pulse whenever the next sample came
// early, which made the axis erratic). Here the generator keeps running: each call
// only re-targets it (stop counter re-armed, rate latched at the end of the running
// period). The position counter (PCNT unit 0) tracks every real pulse, so the
// remaining steps are always exact and timing errors self-correct in the next
// sample. The output is never forced: the 0.4.31 version forced STEP low on a
// direction change, which cut a just-started pulse short; our PCNT counted it, the
// drive (input filter) did not, and the step drift wandered by +-10. Now a direction
// change only requests the stop (STOP_EMPTY: the running period completes) and
// switches DIR in a later sample, once that period is over plus the setup time.
void FastNonAccelStepper::stream_to(long target_pos) {
    const long pos = get_current_position();
    const long remaining = constrain(target_pos - pos, -(long)PCNT_MIN_MAX_THRESHOLD, (long)PCNT_MIN_MAX_THRESHOLD);
    _target_position = pos + remaining;
    const long abs_remaining = remaining < 0 ? -remaining : remaining;
    const int8_t dir = remaining > 0 ? 1 : -1;
    // Stall detector (user report 0.4.38: the axis stayed mid-travel with the target
    // far away and only moved again once the direction flipped). Snapshot of the
    // generator state after 20 samples (~20 ms) without any position change.
    if (abs_remaining > 20 && pos == _stall_last_pos) {
        if (++_stall_samples == 20) {
            int16_t ctrl = 0;
            ctrl = (int16_t)pcnt_ll_get_count(&PCNT, 1);
            _stall.remaining = remaining;
            _stall.dir = dir;
            _stall.run_dir = _run_dir;
            _stall.running = _is_running;
            _stall.freq = _pwm_freq;
            _stall.timer_peak = mcpwm_ll_timer_get_peak(&MCPWM0, 0, false);
            _stall.timer_count = mcpwm_ll_timer_get_count_value(&MCPWM0, 0);
            _stall.timer_start_cmd = MCPWM0.timer[0].timer_cfg1.timer_start;
            _stall.ctrl_count = ctrl;
            _stall.since_stop_us = (int32_t)(esp_timer_get_time() - _stop_time_us);
            _stall.events++;
        }
    } else {
        _stall_samples = 0;
    }
    _stall_last_pos = pos;
    // _is_running is not trusted here (0.4.39 stall snapshots: flag 1 while the
    // timer was stopped, so the generator was never restarted and the axis stayed
    // mid-travel until the direction flipped). The hardware state is driven
    // explicitly instead: stop at the target, start on every moving sample.
    if (abs_remaining <= POSITION_TRIGGER_THRESHOLD) {
        force_stop();  // at target; a running period completes (STOP_EMPTY)
        _reversing = false;
        return;
    }
    if (dir != _run_dir) {
        if (!_reversing) {
            force_stop();  // let the period run out; reverse in a later sample
            _reversing = true;
            return;
        }
        const int64_t period_us = _pwm_freq ? (int64_t)(1000000UL / _pwm_freq) + 1 : 1000;
        if (esp_timer_get_time() - _stop_time_us < period_us + DIR_SETUP_US) return;  // still finishing
        set_dir(dir > 0);
        _run_dir = dir;
        _reversing = false;
    }
    arm_control_counter(dir, (int16_t)abs_remaining);
    const uint64_t rate = (uint64_t)abs_remaining * 1000000ULL / _cont_period_us;
    const uint32_t freq = (uint32_t)constrain(rate, (uint64_t)CONT_MIN_SPEED_IN_HZ, (uint64_t)_max_speed);
    if (freq != _pwm_freq) set_pwm_frequency_on_tez(freq);
    // every moving sample: harmless while running (START_NO_STOP keeps it running),
    // restarts a timer that stopped whatever the flag says
    _is_running = true;
    mcpwm_ll_timer_set_start_stop_command(&MCPWM0, 0, MCPWM_TIMER_START_NO_STOP);
}

void FastNonAccelStepper::move_to(long target_pos, bool blocking) {
    if (_cont_period_us > 0 && !blocking) {
        stream_to(target_pos);
        return;
    }
    long current_pos = get_current_position();
    long position_change = constrain(target_pos - current_pos, -MAX_ALLOWED_POSITION_CHANGE_PER_CYCLE, MAX_ALLOWED_POSITION_CHANGE_PER_CYCLE);
    _target_position = current_pos + position_change;
    // long position_change = target_pos - current_pos;
    // _target_position = target_pos;
    move(position_change, blocking);
}

void FastNonAccelStepper::move_to_verbose(long target_pos, bool blocking) {
    long current_pos = get_current_position();
    long position_change = constrain(target_pos - current_pos, -MAX_ALLOWED_POSITION_CHANGE_PER_CYCLE, MAX_ALLOWED_POSITION_CHANGE_PER_CYCLE);
    _target_position = current_pos + position_change;
    // long position_change = target_pos - current_pos;
    // _target_position = target_pos;
    LogOutput::printf("%i -> %i (%i)\n", current_pos, _target_position, position_change);
    move(position_change, blocking);
}

long FastNonAccelStepper::get_current_position() const {
    // The hardware counter resets to 0 at +-PCNT_MIN_MAX_THRESHOLD and the ISR then
    // bumps _overflow_count. Reading the counter and the overflow count separately
    // could pair a freshly reset counter with the old overflow count (or the other
    // way round): a one-read error of 32767 steps, and move_to() would command that
    // as a full-speed move until the next loop corrected it. Read the overflow count
    // before and after the counter and retry if the ISR ran in between. The ISR is
    // allocated on the core that constructed us (setup(), core 1), the same core as
    // the physics task, so a pending wrap interrupt is taken as soon as interrupts
    // are enabled again, i.e. before the second read.
    int overflow_before;
    int overflow_after;
    int16_t pulse_count = 0;
    do {
        overflow_before = _overflow_count;
        pulse_count = (int16_t)pcnt_ll_get_count(&PCNT, 0);  // register read, no driver lock
        overflow_after = _overflow_count;
    } while (overflow_before != overflow_after);
    return ((long)overflow_after * (long)PCNT_MIN_MAX_THRESHOLD) + (long)pulse_count - _zero_position_i32;
}

void FastNonAccelStepper::init_mcpwm() {
    mcpwm_config_t pwm_config;
    pwm_config.frequency = _max_speed;
    pwm_config.cmpr_a = PWM_DUTY_CYCLE;
    pwm_config.cmpr_b = 0.0;
    pwm_config.counter_mode = MCPWM_UP_COUNTER;
    pwm_config.duty_mode = MCPWM_DUTY_MODE_0;

    mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);
    _pwm_freq = _max_speed;
    // timer clock, for the direct period writes in continuous mode (the legacy
    // driver sets it up; 500 kHz at its 1 MHz default is a 2-tick period)
    _timer_hz = mcpwm_ll_timer_get_peak(&MCPWM0, 0, false) * _max_speed;
}

void FastNonAccelStepper::init_pcnt_multiturn() {
    pcnt_config_t pcnt_config;
    pcnt_config.pulse_gpio_num = _step_pin;
    pcnt_config.ctrl_gpio_num = _dir_pin;
    pcnt_config.channel = PCNT_CHANNEL_0;
    pcnt_config.unit = PCNT_UNIT_0;
    pcnt_config.pos_mode = PCNT_COUNT_INC;
    pcnt_config.neg_mode = PCNT_COUNT_DIS;
    pcnt_config.lctrl_mode = (pcnt_ctrl_mode_t)_dir_pcnt_lctrl_mode_b;
    pcnt_config.hctrl_mode = (pcnt_ctrl_mode_t)_dir_pcnt_hctrl_mode_b;
    pcnt_config.counter_h_lim = PCNT_MIN_MAX_THRESHOLD;
    pcnt_config.counter_l_lim = -PCNT_MIN_MAX_THRESHOLD;

    pcnt_unit_config(&pcnt_config);

    pcnt_set_filter_value(PCNT_UNIT_0, PCNT_FILTER_VALUE);
    pcnt_filter_enable(PCNT_UNIT_0);

    // Activate pcnt
    pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_counter_resume(PCNT_UNIT_0);

    // PCNT event
    pcnt_event_enable(PCNT_UNIT_0, PCNT_EVT_H_LIM);
    pcnt_event_enable(PCNT_UNIT_0, PCNT_EVT_L_LIM);

    pcnt_isr_service_install(0);
    pcnt_isr_handler_add(PCNT_UNIT_0, multiturn_pcnt_isr, this);
    pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_counter_resume(PCNT_UNIT_0);
}

void FastNonAccelStepper::init_pcnt_control() {
    pcnt_config_t pcnt_config;
    pcnt_config.pulse_gpio_num = _step_pin;
    pcnt_config.ctrl_gpio_num = _dir_pin;
    pcnt_config.channel = PCNT_CHANNEL_0;
    pcnt_config.unit = PCNT_UNIT_1;
    pcnt_config.pos_mode = PCNT_COUNT_INC;
    pcnt_config.neg_mode = PCNT_COUNT_DIS;
    pcnt_config.lctrl_mode = (pcnt_ctrl_mode_t)_dir_pcnt_lctrl_mode_b;
    pcnt_config.hctrl_mode = (pcnt_ctrl_mode_t)_dir_pcnt_hctrl_mode_b;
    pcnt_config.counter_h_lim = PCNT_MIN_MAX_THRESHOLD;
    pcnt_config.counter_l_lim = -PCNT_MIN_MAX_THRESHOLD;

    pcnt_unit_config(&pcnt_config);
    pcnt_set_filter_value(PCNT_UNIT_1, PCNT_FILTER_VALUE);
    pcnt_filter_enable(PCNT_UNIT_1);

    // Activate pcnt
    pcnt_counter_clear(PCNT_UNIT_1);
    pcnt_counter_resume(PCNT_UNIT_1);

    // PCNT event
    pcnt_event_enable(PCNT_UNIT_1, PCNT_EVT_H_LIM);
    pcnt_event_enable(PCNT_UNIT_1, PCNT_EVT_L_LIM);

    pcnt_isr_handler_add(PCNT_UNIT_1, control_pcnt_isr, this);
    pcnt_counter_clear(PCNT_UNIT_1);
    pcnt_counter_resume(PCNT_UNIT_1);
}

void IRAM_ATTR FastNonAccelStepper::multiturn_pcnt_isr(void* arg) {
    FastNonAccelStepper* instance = static_cast<FastNonAccelStepper*>(arg);
    uint32_t status;
    pcnt_get_event_status(PCNT_UNIT_0, &status);

    if (status & PCNT_EVT_H_LIM) {
        instance->_overflow_count++;
    }
    if (status & PCNT_EVT_L_LIM) {
        instance->_overflow_count--;
    }
}

void IRAM_ATTR FastNonAccelStepper::control_pcnt_isr(void* arg) {
    FastNonAccelStepper* instance = static_cast<FastNonAccelStepper*>(arg);
    uint32_t status;
    pcnt_get_event_status(PCNT_UNIT_1, &status);

    // Serial.println("X\n");
    if (status & PCNT_EVT_H_LIM || status & PCNT_EVT_L_LIM) {
        if (instance->_overflow_count_control < 1) {
            instance->force_stop();
        }
        instance->_overflow_count_control--;
    }
}

void FastNonAccelStepper::force_stop() {
    // stop mcpwm (STOP_EMPTY: the running period completes, no pulse is cut short)
    mcpwm_ll_timer_set_start_stop_command(&MCPWM0, 0, MCPWM_TIMER_STOP_EMPTY);  // = mcpwm_stop(), without lock/checks
    _is_running = false;
    _stop_time_us = esp_timer_get_time();
}

void FastNonAccelStepper::set_current_position(int32_t new_position_i32) {
    // set new position
    // new_position_i32 = (get_current_position + old_zero_pos) - (new_zero_pos)
    // new_zero_pos = (get_current_position + old_zero_pos) - new_position_i32
    int32_t new_zero_pos_i32 = (get_current_position() + _zero_position_i32) - new_position_i32;
    _zero_position_i32 = new_zero_pos_i32;
}

void FastNonAccelStepper::force_stop_and_new_position(int32_t new_position_i32) {
    // stop mcpwm
    force_stop();

    // set new position
    set_current_position(new_position_i32);
}

bool FastNonAccelStepper::is_running() {
    return _is_running;
}

void FastNonAccelStepper::keep_running_in_dir(bool forward_dir, uint32_t speed) {
    force_stop();
    wait_period_done();
    set_update_on_tez(false);
    _run_dir = 0;
    _reversing = false;

    pcnt_counter_pause(PCNT_UNIT_1);
    pcnt_counter_clear(PCNT_UNIT_1);

    pcnt_event_disable(PCNT_UNIT_1, PCNT_EVT_H_LIM);
    pcnt_event_disable(PCNT_UNIT_1, PCNT_EVT_L_LIM);

    pcnt_counter_clear(PCNT_UNIT_1);
    pcnt_counter_resume(PCNT_UNIT_1);

    set_max_speed(speed);

    set_dir(forward_dir);
    _is_running = true;
    mcpwm_ll_timer_set_start_stop_command(&MCPWM0, 0, MCPWM_TIMER_START_NO_STOP);
}

void FastNonAccelStepper::keep_running_forward(uint32_t speed) {
    keep_running_in_dir(true, speed);
}

void FastNonAccelStepper::keep_running_backward(uint32_t speed) {
    keep_running_in_dir(false, speed);
}

int32_t FastNonAccelStepper::get_position_after_commands_completed() {
    return _target_position;
}
