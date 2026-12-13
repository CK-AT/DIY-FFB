# GripController

Standalone USB HID joystick firmware for a stick grip — **push buttons + one
AS5600 rotary axis** — running on a *Waveshare ESP32-S3-Zero* board. It
enumerates on the PC as its own gamepad (`DIY-FFB-Grip-MD500-Collective`); it
does **not** talk to the FFB / CAN-gateway firmware in [`../ESP32`](../ESP32).

## Hardware

- Waveshare ESP32-S3-Zero (ESP32-S3FH4R2: 4 MB flash, 2 MB PSRAM, native USB-C).
  Built against the `lolin_s3_mini` profile — the electrical match.
- Buttons wired between a GPIO and GND (active-low, internal pull-up).
- AS5600 magnetic rotary encoder on the I²C bus (addr `0x36`, SDA/SCL default to
  GP1/GP2). 12-bit angle read from the RAW ANGLE register.
- Note: on the S3-Zero, GP1–GP13 are the easy edge pins; GP35/36 are underside
  pads — keep I²C and buttons on edge pins.

All pin assignments, button count, and the I²C/axis config live in
[`include/GripConfig.h`](include/GripConfig.h) — that's the only file you edit to
match your wiring. `src/Main.cpp` is generic.

The axis **auto-calibrates**: it tracks the observed angle min/max and scales the
HID output to that span, so sweep the grip end-to-end once after power-up. The
raw angle is **unwrapped** first, so the travel may cross the encoder's 0/4095
seam (consecutive samples that jump more than half-scale are treated as a wrap).

If a calibration has been **saved to NVS** (serial command `s`), it takes over on boot
as a **fixed** range — auto-calibration no longer grows it, and over-travel
saturates at the ends. Clear it (`c`) to return to live auto-calibration.

A **virtual button** is reported after the physical ones (at HID index
`BUTTON_COUNT`): it turns **on above 75 % of axis travel** and stays on until
travel drops below 73 % (a 2 % hysteresis band, so it doesn't chatter near the
threshold). Threshold and hysteresis are in `GripConfig.h`.

## USB serial port (logging / calibration)

The grip enumerates as a composite **HID + CDC** device on every boot: the
joystick plus a USB serial port. Both show the product name
(`DIY-FFB-Grip-MD500-Collective`) — a custom string-descriptor callback names
every interface after the product, so the joystick doesn't appear as
`TinyUSB HID`. Open the port in a serial monitor (115200) for:

- **Magnet air-gap readout** (when `MAGNET_DEBUG`): every 500 ms it prints
  `magnet OK` / `too WEAK` / `too STRONG` / `NO MAGNET` + AGC. Adjust the gap
  until OK with AGC mid-range. Output only flows while a monitor has the port
  open, so the HID loop never waits on it.
- **Commands:**
  - `s` — save the current axis calibration to NVS (persists across reboots).
  - `r` — reset the live auto-calibration range (regrows from the next sweep).
  - `c` — erase the stored calibration; next boot auto-calibrates fresh.

## Build & flash

```sh
pio run -e grip-s3-mini            # build -> ../OTA/firmware_grip-s3-mini.ffbota
pio run -e grip-s3-mini -t upload  # flash from PlatformIO
```

Opening the serial port at 1200 baud reboots the grip into the ESP32-S3
bootloader, so no button is needed either way:

- **SimHub plugin:** System → OTA → **USB Flash...**, pick the `Grip` device
  and *Local .ffbota* → `OTA/firmware_grip-s3-mini.ffbota`. *Update* keeps the
  stored calibration (NVS); *Factory reset* erases it.
- **PlatformIO:** `-t upload` uses the same 1200 bps touch. Follow it with a
  plain `pio run`: the `.ffbota` is only written by a normal build.

Each successful build bumps the patch number in [`version`](version) (shared
scripts in `../ESP32/scripts/`). The package is **not** added to
`OTA/update_info.json` — that file is read by the FFB boards for WiFi OTA, and
the grip has no OTA.

**First flash from older firmware** (core 2.0.17, HID-only normal boot): that
firmware only has a serial port in its old cal mode, so hold the first grip
button while plugging in, then flash. Afterwards the port is always there.

## Notes

- Built on arduino-esp32 **3.3.12** (pioarduino platform, same as the FFB
  firmware): 3.3.8+ fixed the composite HID + CDC stall
  ([arduino-esp32#10307](https://github.com/espressif/arduino-esp32/issues/10307))
  that kept older builds HID-only.
- USB descriptor is **compile-time** (build flags in `platformio.ini`), applied
  when `setup()` calls `USB.begin()`. `VID 0x303b / PID 0x8230`, product
  `DIY-FFB-Grip-MD500-Collective`, following the FFB firmware's PID scheme
  (gateways `0x8210+N`, axes `0x8220+N`, grip `0x8230`) so every device is
  distinct on one PC. The stock `lolin_s3_mini` variant hard-defines `USB_VID/PID`
  unguarded, so we use a project-local variant
  ([`variants/grip_s3_mini`](variants/grip_s3_mini/pins_arduino.h)) — a copy that
  `#ifndef`-guards them — selected via `board_build.variant`.
- One axis (X) for now, fed by the AS5600. To add axes, enable them in the
  `Joystick_` constructor and extend the read path. Hats / rudder / throttle are
  disabled.
