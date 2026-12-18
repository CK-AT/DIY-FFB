#pragma once

// Native-USB plumbing shared by the DIY-FFB firmwares (ESP32-S3, arduino-esp32
// 3.3.x, TinyUSB): a composite HID + CDC device whose identity is set at
// runtime, whose every interface is named after the product, and which drops
// into the ROM bootloader on a 1200 baud open of the CDC port.
//
// Usage, in this order (USB identity is frozen once USB.begin() has run):
//   DiyUsb::begin_cdc(...);                  // in setup()
//   ... register HID interfaces (Joystick begin()) ...
//   DiyUsb::start(vid, pid, product, mfr);   // USB.begin()
//
// Requires ARDUINO_USB_MODE=0 and ARDUINO_USB_CDC_ON_BOOT=0: with CDC-on-boot
// the core starts USB from app_main before setup(), with its own CDC instance
// and a frozen identity.

#include <Arduino.h>
#include <USBCDC.h>

namespace DiyUsb {

// The application's CDC interface. Constructed on first call; constructing it
// is what adds the CDC function to the descriptor, so it must happen before
// start().
USBCDC &cdc();

// True while a USB host has our CDC port open, i.e. asserts DTR. Use THIS for
// every "is the plugin listening?" decision, never `(bool)cdc()`:
//  - USBCDC::operator bool returns the core's `connected` flag, which
//    _onLineState sets only when DTR AND RTS are both high (and clears on !DTR).
//  - The SimHub plugin deliberately raises DTR only (AsyncSerial.cs: toggling
//    RTS is half of the esptool reset sequence), so RTS is whatever the previous
//    user of the port left behind. With RTS low, `(bool)cdc()` stays false
//    forever: no Info on open, replies suppressed -- plugin stuck at
//    "connecting" until a replug (hardware-proven 2026-12-18, grip 0.2.4).
//  - USBCDC::write() gates on tud_cdc_n_connected() (DTR only), so this matches
//    exactly when bytes can actually reach the host.
bool host_connected();

// Brings the CDC interface up:
//  - non-blocking TX (a host that has the port open but doesn't read must cost
//    a dropped frame, not a 250 ms busy-wait),
//  - the core's built-in reboot triggers OFF (its DTR/RTS-sequence trigger
//    fires on an ordinary port open/close),
//  - 1200 baud line coding -> ROM bootloader (esptool / PlatformIO / the
//    plugin's USB flasher).
void begin_cdc(size_t rx_buffer_size, uint32_t read_timeout_ms);

// Applies the identity and starts USB. Strings are copied by the core.
// Returns false if USB was already started (identity unchanged then).
bool start(uint16_t vid, uint16_t pid, const char *product, const char *manufacturer);

// Reboots into the ROM download mode (same path as the 1200 baud touch).
void restart_to_bootloader();

}  // namespace DiyUsb
