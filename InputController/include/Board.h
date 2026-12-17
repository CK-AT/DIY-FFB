#pragma once

// Board knowledge for the Waveshare ESP32-S3-Zero (ESP32-S3FH4R2: 4 MB flash,
// 2 MB quad PSRAM in package, native USB-C, WS2812 on GPIO21). Header-only and
// platform-independent so the native tests validate against the same policy.

#include <stdint.h>

#include "InputElementsValidate.h"

namespace board {

// .ffbota board name, also reported in InputControllerInfo.board. Must match
// custom_ota_board in platformio.ini: the plugin's USB Flash dialog uses it to
// tell controller firmware from FFB firmware.
static constexpr const char *kBoardName = "DIY-FFB-InputController-S3-Zero";

static constexpr uint16_t kUsbVid = 0x303B;
static constexpr const char *kUsbManufacturer = "OpenSource";

// GPIOs a config may use (Plan 30 §6.1). Everything else is refused, because a
// config that drives one of these can take USB or the boot away:
//   19/20      USB D-/D+ (the only way into a board inside a grip)
//   0,3,45,46  strapping pins (boot mode, JTAG source, VDD_SPI voltage)
//   22..25     not bonded out on the ESP32-S3
//   26..32     in-package flash / PSRAM SPI
//   21         the on-board WS2812 LED data line
// 43/44 (UART0 TX/RX) stay allowed: they are plain GPIOs once booted; the ROM
// only drives TX during the boot log.
static constexpr uint64_t pin_bit(unsigned pin) { return (uint64_t)1 << pin; }
static constexpr uint64_t range_bits(unsigned first, unsigned last) {
    return first > last ? 0 : (pin_bit(first) | range_bits(first + 1, last));
}
static constexpr uint64_t kAllowedPins = (range_bits(1, 18) | range_bits(33, 44) | pin_bit(47) | pin_bit(48)) &
                                         ~(pin_bit(3));

static constexpr ie::BoardPolicy kPolicy{kAllowedPins};

static_assert(!(kAllowedPins & (pin_bit(0) | pin_bit(3) | pin_bit(19) | pin_bit(20) | pin_bit(21) | pin_bit(45) |
                                pin_bit(46))),
              "USB, strapping and LED pins must never be allowed");
static_assert(!(kAllowedPins & range_bits(22, 32)), "flash/PSRAM pins must never be allowed");

}  // namespace board
