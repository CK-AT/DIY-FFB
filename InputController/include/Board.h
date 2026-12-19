#pragma once

// Board knowledge: one namespace per supported board, the one this build runs
// on selected by a build define (platformio.ini). Header-only and
// platform-independent so the native tests validate against every policy, not
// only the one they happen to be compiled for.
//
//   input-controller-s3-zero    (no define)                       board::s3_zero
//   input-controller-s3-devkitc -DINPUT_CONTROLLER_BOARD_S3_DEVKITC board::s3_devkitc

#include <stdint.h>

#include "InputElementsValidate.h"

namespace board {

static constexpr uint16_t kUsbVid = 0x303B;
static constexpr const char *kUsbManufacturer = "OpenSource";

static constexpr uint64_t pin_bit(unsigned pin) { return (uint64_t)1 << pin; }
static constexpr uint64_t range_bits(unsigned first, unsigned last) {
    return first > last ? 0 : (pin_bit(first) | range_bits(first + 1, last));
}

// What a board runs when nothing is stored (and after "clear config"); see
// defaults::board_default(). Each board's default is the controller it exists
// for, so a freshly flashed board works as a joystick without the plugin.
enum class BuiltinConfig : uint8_t {
    MD500_COLLECTIVE,    // defaults::md500_collective()
    WARTHOG_S3_DEVKITC,  // defaults::warthog_s3_devkitc()
};

// Pins no board may ever allow: USB D-/D+ (the only way into a sealed board)
// and the strapping pins (boot mode, JTAG source, VDD_SPI voltage).
static constexpr uint64_t kNeverAllowed =
    pin_bit(0) | pin_bit(3) | pin_bit(19) | pin_bit(20) | pin_bit(45) | pin_bit(46);

// ---- Waveshare ESP32-S3-Zero ---------------------------------------------------------
// ESP32-S3FH4R2: 4 MB flash, 2 MB quad PSRAM in package, native USB-C, WS2812
// on GPIO21.
namespace s3_zero {

// .ffbota board name, also reported in InputControllerInfo.board. Must match
// custom_ota_board in platformio.ini: the plugin's USB Flash dialog uses it to
// tell controller firmware from FFB firmware.
static constexpr const char *kBoardName = "DIY-FFB-InputController-S3-Zero";

// GPIOs a config may use (Plan 30 §6.1). Everything else is refused, because a
// config that drives one of these can take USB or the boot away:
//   19/20      USB D-/D+ (the only way into a board inside a grip)
//   0,3,45,46  strapping pins (boot mode, JTAG source, VDD_SPI voltage)
//   22..25     not bonded out on the ESP32-S3
//   26..32     in-package flash / PSRAM SPI
//   21         the on-board WS2812 LED data line
// 43/44 (UART0 TX/RX) stay allowed: they are plain GPIOs once booted; the ROM
// only drives TX during the boot log.
static constexpr uint64_t kAllowedPins = (range_bits(1, 18) | range_bits(33, 44) | pin_bit(47) | pin_bit(48)) &
                                         ~(pin_bit(3));

static constexpr ie::BoardPolicy kPolicy{kAllowedPins};

// The board the MD500 grip has always run on.
static constexpr BuiltinConfig kBuiltinConfig = BuiltinConfig::MD500_COLLECTIVE;

static_assert(!(kAllowedPins & (kNeverAllowed | pin_bit(21))), "USB, strapping and LED pins must never be allowed");
static_assert(!(kAllowedPins & range_bits(22, 32)), "flash/PSRAM pins must never be allowed");

}  // namespace s3_zero

// ---- Espressif ESP32-S3-DevKitC-1 ------------------------------------------------------
// ESP32-S3-WROOM-1 module, native USB on the "USB" connector (19/20), a
// USB-UART bridge on the "UART" connector (UART0 43/44), WS2812 on GPIO48
// (v1.0) or GPIO38 (v1.1). Gateway 2 of the HOTAS setup: a bare DevKitC with
// only the Warthog grip's SPI wired (CS 8 / SCK 9 / MISO 10), formerly running
// the FFB firmware's env esp32s3usbotg-ck-at.
namespace s3_devkitc {

static constexpr const char *kBoardName = "DIY-FFB-InputController-S3-DevKitC";

// Allowed: 1, 2, 4..18, 21, 39..42, 47. Refused, besides kNeverAllowed:
//   22..25     not bonded out on the ESP32-S3
//   26..32     module flash / PSRAM SPI
//   33..37     octal PSRAM data lines on the R8/R16 module variants (N8R8,
//              N16R8, ...). Nothing on the board says which module is fitted,
//              so they are refused everywhere: a config that grabs them on an
//              R8 board would kill the PSRAM bus.
//   38, 48     the RGB LED data line: GPIO48 on DevKitC-1 v1.0 (the stock
//              variant's PIN_RGB_LED), GPIO38 on v1.1. Both, because the board
//              doesn't report its revision.
//   43/44      UART0 TX/RX, wired to the on-board USB-UART bridge (unlike on
//              the S3-Zero): the bridge drives RX, so neither is a free GPIO.
// 47 stays allowed, but on modules with 1.8 V flash/PSRAM (the "V" parts)
// it runs in the 1.8 V VDD_SPI domain.
static constexpr uint64_t kAllowedPins =
    pin_bit(1) | pin_bit(2) | range_bits(4, 18) | pin_bit(21) | range_bits(39, 42) | pin_bit(47);

static constexpr ie::BoardPolicy kPolicy{kAllowedPins};

// This board exists for the Warthog grip: it boots straight into it.
static constexpr BuiltinConfig kBuiltinConfig = BuiltinConfig::WARTHOG_S3_DEVKITC;

static_assert(!(kAllowedPins & kNeverAllowed), "USB and strapping pins must never be allowed");
static_assert(!(kAllowedPins & range_bits(22, 37)), "flash/PSRAM pins must never be allowed");
static_assert(!(kAllowedPins & (pin_bit(38) | pin_bit(48) | pin_bit(43) | pin_bit(44))),
              "LED and UART0 pins must never be allowed");
static_assert((kAllowedPins & (pin_bit(8) | pin_bit(9) | pin_bit(10))) == (pin_bit(8) | pin_bit(9) | pin_bit(10)),
              "the Warthog grip is wired to GPIO 8/9/10");

}  // namespace s3_devkitc

// ---- The board this build runs on ------------------------------------------------------
#if defined(INPUT_CONTROLLER_BOARD_S3_DEVKITC)
namespace active = s3_devkitc;
#else
namespace active = s3_zero;
#endif

static constexpr const char *kBoardName = active::kBoardName;
static constexpr ie::BoardPolicy kPolicy = active::kPolicy;
static constexpr BuiltinConfig kBuiltinConfig = active::kBuiltinConfig;

}  // namespace board
