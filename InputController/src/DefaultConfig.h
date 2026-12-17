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

// Example (Plan 30 §11), NOT a first-boot default: the Thrustmaster Warthog
// grip on a dedicated S3-Zero, with the PCB-13 GripReader settings:
//   ShiftRegChain, 3 x 74HC165 = 24 bits, HSPI, 500 kHz, MODE0, active low,
//     3-poll debounce, all-zero read = grip unplugged
//     CS GPIO 4 / SCK GPIO 5 / MISO GPIO 6 (PCB 13: CS 8 / SCK 9 / MISO 10,
//     which are the MD500's button pins)
//   bit n -> button n (0..23). PCB 13 puts them at 24 + n only because its
//     buttons 0..23 belong to the FFB functions; here they start at 0, inside
//     the 32 buttons WinMM games see.
// No hats yet: which bits form the Warthog's hats isn't documented anywhere
// in the repo (Plan 30 §12); read them from the live view, then replace those
// button maps with HatMaps.
// Identity DIY-FFB-Grip-Warthog / 0x8231, so it never shares the MD500's PID.
void warthog_grip(InputControllerConfig &out);

static constexpr uint32_t kWarthogChainId = 1;
static constexpr uint32_t kWarthogCs = 4;
static constexpr uint32_t kWarthogSck = 5;
static constexpr uint32_t kWarthogMiso = 6;
static constexpr uint32_t kWarthogBytes = 3;

}  // namespace defaults
