#pragma once

#include <esp_timer.h>
#include "LogOutput.h"

static const int MAX_CYCLES = 1000;

// Average loop runtime and period over MAX_CYCLES iterations, enabled by
// DEBUG_INFO_0_CYCLE_TIMER. Plan 32 phase 0: printed with
// LogOutput::printf_local, i.e. out this device's own USB only and never over
// CAN, so measuring the loop adds no bus traffic. (It used RTDebugOutput
// before, whose queue is never created, so it printed nothing.) One line per
// MAX_CYCLES iterations, ~1 s at 1 kHz; the snprintf runs on the caller's
// task, so keep the format integer-only and short.
class CycleTimer {
    private:
        const char *_name;
        int64_t _time_first = 0;
        int64_t _time_start = 0;
        int64_t _time_last_end = 0;
        int64_t _delta_acc = 0;
        int64_t _delta_max = 0;
        unsigned int _cycle_count = 0;

    public:
        explicit CycleTimer(const char *timer_name) : _name(timer_name) {
        }

        void reset_timer() {
            _cycle_count = 0;
            _delta_acc = 0;
            _delta_max = 0;
        }

        void bump_start() {
            _time_start = esp_timer_get_time();
            // First call, or the flag was off for a while: start a fresh window
            // so the period is not averaged over the time it was disabled.
            if (_cycle_count == 0 || (_time_start - _time_last_end) > 100000) {
                reset_timer();
                _time_first = _time_start;
            }
            _cycle_count++;
        }

        void bump_end() {
            int64_t time_end = esp_timer_get_time();
            _time_last_end = time_end;
            int64_t delta = time_end - _time_start;
            _delta_acc += delta;
            if (delta > _delta_max) _delta_max = delta;
            if (_cycle_count >= (unsigned)MAX_CYCLES) {
                // Period from the first start to this end over n iterations; the
                // last iteration's runtime stands in for its own trailing gap.
                int64_t elapsed = time_end - _time_first;
                LogOutput::printf_local("%s: runtime avg %u max %u us, period avg %u us (n=%u)", _name,
                                        (unsigned)(_delta_acc / _cycle_count), (unsigned)_delta_max,
                                        (unsigned)(elapsed / _cycle_count), _cycle_count);
                reset_timer();
            }
        }
};
