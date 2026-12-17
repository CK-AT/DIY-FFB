#pragma once

// Reference model: the pre-Plan-30 GripController loop (GripController/src/
// Main.cpp + include/GripConfig.h at commit 053891cc), copied as literally as
// possible with Arduino I/O replaced by FakeHal. The MD500 default config on
// the element engine must produce exactly what this produces, tick by tick.
// Do NOT "fix" anything here: it is the spec of the old behaviour.

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "fake_hal.h"

namespace grip_ref {

namespace grip {
static constexpr uint8_t BUTTON_PINS[] = {8, 9, 10, 11};
static constexpr uint8_t BUTTON_COUNT = sizeof(BUTTON_PINS) / sizeof(BUTTON_PINS[0]);
static constexpr uint32_t BUTTON_DEBOUNCE_MS = 5;
static constexpr float AXIS_BUTTON_THRESHOLD = 0.75f;
static constexpr float AXIS_BUTTON_HYSTERESIS = 0.02f;
static constexpr bool AXIS_INVERT = false;
static constexpr int32_t ENCODER_COUNTS = 4096;
static constexpr int32_t MAX_ANGLE_STEP = 512;
static constexpr uint16_t HID_AXIS_MIN = 0;
static constexpr uint16_t HID_AXIS_MAX = 65535;
}  // namespace grip

struct Grip {
    FakeHal &hal;
    explicit Grip(FakeHal &h) : hal(h) {}

    struct ButtonState {
        bool stable = false;
        bool last_raw = false;
        uint32_t last_change_ms = 0;
    };
    ButtonState button_state[grip::BUTTON_COUNT];

    int32_t observed_min = INT32_MAX;
    int32_t observed_max = INT32_MIN;
    int32_t accumulated = 0;
    uint16_t last_raw = 0;
    bool have_sample = false;
    uint16_t last_angle = 0;
    uint16_t last_output = (grip::HID_AXIS_MIN + grip::HID_AXIS_MAX) / 2;
    float last_travel = 0.5f;
    bool axis_button = false;

    bool g_have_stored = false;
    int32_t g_stored_min_abs = 0;
    int32_t g_stored_span = 0;

    // HID report as the grip set it.
    bool buttons[grip::BUTTON_COUNT + 1] = {};
    uint16_t x = (grip::HID_AXIS_MIN + grip::HID_AXIS_MAX) / 2;

    uint16_t read_as5600_angle(bool *ok) {
        uint8_t buf[2];
        if (!hal.i2c_read(0, 0x36, 0x0C, buf, 2)) {
            if (ok) *ok = false;
            return last_angle;
        }
        uint16_t hi = buf[0];
        uint16_t lo = buf[1];
        last_angle = ((hi << 8) | lo) & 0x0FFF;
        if (ok) *ok = true;
        return last_angle;
    }

    void reset_calibration() {
        observed_min = INT32_MAX;
        observed_max = INT32_MIN;
        have_sample = false;
    }

    void save_calibration() {
        if (!have_sample || observed_max <= observed_min) return;
        int32_t min_abs = ((observed_min % grip::ENCODER_COUNTS) + grip::ENCODER_COUNTS) % grip::ENCODER_COUNTS;
        int32_t span = observed_max - observed_min;
        g_stored_min_abs = min_abs;
        g_stored_span = span;
        g_have_stored = true;
    }

    uint16_t read_axis() {
        bool ok = false;
        uint16_t raw = read_as5600_angle(&ok);
        if (!ok) return last_output;

        if (!have_sample) {
            if (g_have_stored) {
                int32_t rel = ((int32_t)raw - g_stored_min_abs) % grip::ENCODER_COUNTS;
                if (rel < 0) rel += grip::ENCODER_COUNTS;
                accumulated = g_stored_min_abs + rel;
                observed_min = g_stored_min_abs;
                observed_max = g_stored_min_abs + g_stored_span;
            } else {
                accumulated = raw;
            }
            last_raw = raw;
            have_sample = true;
        } else {
            int32_t delta = (int32_t)raw - (int32_t)last_raw;
            if (delta > grip::ENCODER_COUNTS / 2) {
                delta -= grip::ENCODER_COUNTS;
            } else if (delta < -grip::ENCODER_COUNTS / 2) {
                delta += grip::ENCODER_COUNTS;
            }
            if (abs(delta) <= grip::MAX_ANGLE_STEP) {
                accumulated += delta;
                last_raw = raw;
                if (!g_have_stored) {
                    if (accumulated < observed_min) observed_min = accumulated;
                    if (accumulated > observed_max) observed_max = accumulated;
                }
            }
        }

        float t = 0.5f;
        if (observed_max > observed_min) {
            t = float(accumulated - observed_min) / float(observed_max - observed_min);
            if (t < 0.0f) t = 0.0f;
            else if (t > 1.0f) t = 1.0f;
        }
        if (grip::AXIS_INVERT) t = 1.0f - t;
        last_travel = t;
        last_output = (uint16_t)lroundf(grip::HID_AXIS_MIN + t * (grip::HID_AXIS_MAX - grip::HID_AXIS_MIN));
        return last_output;
    }

    bool axis_button_state(float travel) {
        if (axis_button) {
            if (travel < grip::AXIS_BUTTON_THRESHOLD - grip::AXIS_BUTTON_HYSTERESIS) axis_button = false;
        } else {
            if (travel >= grip::AXIS_BUTTON_THRESHOLD) axis_button = true;
        }
        return axis_button;
    }

    // One loop() pass that passed the REPORT_INTERVAL_MS gate.
    void tick() {
        uint32_t now = hal.millis();
        for (uint8_t i = 0; i < grip::BUTTON_COUNT; ++i) {
            bool raw = (hal.pin_read(grip::BUTTON_PINS[i]) == false);  // LOW
            ButtonState &b = button_state[i];
            if (raw != b.last_raw) {
                b.last_raw = raw;
                b.last_change_ms = now;
            } else if (b.stable != raw && (now - b.last_change_ms) >= grip::BUTTON_DEBOUNCE_MS) {
                b.stable = raw;
            }
            buttons[i] = b.stable;
        }
        x = read_axis();
        buttons[grip::BUTTON_COUNT] = axis_button_state(last_travel);
    }
};

}  // namespace grip_ref
