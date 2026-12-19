#pragma once

// Compiled-in configs (Plan 30 §11). Platform-independent: native-tested.

#include <stdint.h>

#include "Board.h"
#include "diy_input_controller.pb.h"

namespace defaults {

// The MD500 config's identity: the S3-Zero's identity when nothing is stored
// and in safe mode (see board_default_identity()). It is what the pre-Plan-30
// grip firmware enumerated as, so the existing grip keeps its Windows device
// name across the update.
void identity(InputControllerIdentity &out);

// The MD500 collective grip, i.e. exactly what GripController hard-wired:
//   GPIO 8/9/10/11, active low, pull-up, 5 ms debounce -> buttons 0..3
//   AS5600 on I2C bus 0 (SDA 1 / SCL 2, 100 kHz, internal pull-ups),
//     glitch reject 512 counts -> AxisProc -> axis X, auto-calibrating
//   ThresholdButton on 0.75 / off 0.73 of X travel -> button 4
// This is the S3-Zero's first-boot config when NVS `ctrl/cfg` is empty.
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

// First-boot default of the ESP32-S3-DevKitC-1 build (board::s3_devkitc): the
// Warthog grip as wired on gateway 2, which used to read it with the FFB
// firmware's GripReader (ESP32/include/Main.h HAS_GRIP_SPI):
//   ShiftRegChain CS GPIO 8 / SCK GPIO 9 / MISO GPIO 10, 3 bytes, 500 kHz,
//     MODE0, active low, all-zero read = grip unplugged
//   debounce_polls = 8 (see kWarthogDevkitcDebouncePolls)
//   bit n -> button n (0..23, joy.cpl 1..24)
// No hats (Plan 30 §12). Identity DIY-FFB-HOTAS-Warthog / 0x8231.
void warthog_s3_devkitc(InputControllerConfig &out);

static constexpr uint32_t kWarthogDevkitcCs = 8;
static constexpr uint32_t kWarthogDevkitcSck = 9;
static constexpr uint32_t kWarthogDevkitcMiso = 10;
// GripReader's 3 reads, but at the rate PCB 13 / gateway 2 read them: the FFB
// firmware polled the grip from its ~100 Hz joystick update (3 reads ~ 33 ms),
// the InputController every 4 ms tick (3 reads ~ 12 ms). 8 x 4 ms keeps the
// time constant the grip has been used with (Plan 30 §13.2).
static constexpr uint32_t kWarthogDevkitcDebouncePolls = 8;
static constexpr uint32_t kWarthogDevkitcPid = 0x8231;
static constexpr const char *kWarthogDevkitcProduct = "DIY-FFB-HOTAS-Warthog";

// The board's built-in config (board::BuiltinConfig): what runs when nothing
// is stored, after "clear config", and as the fallback config in safe mode.
void board_default(board::BuiltinConfig which, InputControllerConfig &out);

// Identity of board_default(): what USB enumerates with in safe mode.
void board_default_identity(board::BuiltinConfig which, InputControllerIdentity &out);

// Whether the old GripController's `grip` calibration (§5.2) applies to the
// board's default. Only the MD500 default has the AxisProc it migrates into;
// on any other board a stray `grip` namespace must not be looked at.
bool board_default_migrates_grip(board::BuiltinConfig which);

}  // namespace defaults
