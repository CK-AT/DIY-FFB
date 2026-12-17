#pragma once

// Compiled-in configs (Plan 30 §11). Platform-independent: native-tested.

#include <stdint.h>

#include "diy_input_controller.pb.h"

namespace defaults {

// Identity used when nothing is stored and in safe mode. Equal to the MD500
// config's identity, which is what the pre-Plan-30 grip firmware enumerated as,
// so the existing grip keeps its Windows device name across the update.
void identity(InputControllerIdentity &out);

// The MD500 collective grip, i.e. exactly what GripController hard-wired:
//   GPIO 8/9/10/11, active low, pull-up, 5 ms debounce -> buttons 0..3
//   AS5600 on I2C bus 0 (SDA 1 / SCL 2, 100 kHz, internal pull-ups),
//     glitch reject 512 counts -> AxisProc -> axis X, auto-calibrating
//   ThresholdButton on 0.75 / off 0.73 of X travel -> button 4
// This is the first-boot config when NVS `ctrl/cfg` is empty.
void md500_collective(InputControllerConfig &out);

// Migration from the grip firmware (Plan 30 §5.2): its NVS namespace `grip`
// held the AS5600 calibration as `min` (absolute angle) + `span`. Puts that
// range into the MD500 config's AxisProc as a stored calibration. False (and
// cfg untouched) if the values aren't a usable calibration.
bool apply_grip_calibration(InputControllerConfig &cfg, int32_t min_abs, int32_t span);

// Element ids used by md500_collective() (exposed for tests).
static constexpr uint32_t kMd500ButtonIdFirst = 1;  // 1..4
static constexpr uint32_t kMd500As5600Id = 10;
static constexpr uint32_t kMd500AxisId = 20;

}  // namespace defaults
