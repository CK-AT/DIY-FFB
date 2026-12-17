# InputController

Firmware for a **configurable USB HID input device** on a *Waveshare
ESP32-S3-Zero*: grips, button boxes and the like. Inputs, processing and the USB
identity come from a config stored on the device and edited from the SimHub
plugin, so one image serves every controller. Design and phasing:
[Plan 30](../docs/plans/30_input_controller.md). It does **not** talk to the FFB /
CAN-gateway firmware in [`../ESP32`](../ESP32).

Formerly `GripController/`, which hard-wired the MD500 collective grip. That
grip is now just the built-in default config, with unchanged behaviour.

## What it does

- **Fixed HID report** on every controller: 128 buttons, 2 hats, 8 axes
  (X, Y, Z, Rx, Ry, Rz, Rudder, Throttle; 16 bit). Unused slots stay at rest.
  Games bind by index, so the layout never changes with the config.
- **Elements** (engine in [`../firmware_libs/InputElements`](../firmware_libs/InputElements)):
  - digital pins (pull, active-low, debounce) -> buttons / hats,
  - AS5600 magnetic angle sensors on one of two I2C buses -> axes, with
    unwrap across the 0/4095 seam, glitch rejection and auto or stored
    calibration,
  - threshold buttons on an axis (two switch points, hysteresis),
  - 4-way hats from four digital channels.
  - 74HC165 shift-register chains (the Warthog grip), up to 2 (one per SPI
    controller), 1-4 bytes each: a port of the FFB firmware's `GripReader`
    (500 kHz, MODE0, MSB first, CS low + 5 us settle, 3-poll per-bit
    debounce, active low, all-zero read = unplugged -> released).
- **USB identity from the config**: product name + PID (`0x8230`..`0x823F`).
  Changing it saves the config and restarts the app so Windows re-enumerates
  (new COM port, game bindings for the device are lost).
- **Protocol** on the CDC port: COBS + CRC16 + protobuf,
  [`proto/diy_input_controller.proto`](../proto/diy_input_controller.proto).
  Info, get/set config, calibration commands, live state (only while the
  plugin asks for it), log.

## Built-in config: MD500 collective

Used on first boot (nothing in NVS `ctrl`), identity
`DIY-FFB-Grip-MD500-Collective` / `0x8230`:

| Element | Setting |
|---|---|
| Buttons 0-3 | GPIO 8, 9, 10, 11, active low, pull-up, 5 ms debounce |
| Axis X | AS5600 on I2C bus 0 (SDA 1, SCL 2, 100 kHz, internal pull-ups), glitch reject 512 counts, auto-calibration |
| Button 4 | on at 75 % of X travel, off below 73 % |

**Migration:** if the old grip firmware saved a calibration (NVS `grip`), it
becomes the AxisProc's stored calibration, so an update that keeps NVS keeps
the calibration. The native tests run this config against a verbatim model of
the old grip loop and require identical buttons and axis tick by tick.

## Example config: Warthog grip

`defaults::warthog_grip()` in [`src/DefaultConfig.cpp`](src/DefaultConfig.cpp),
for a dedicated S3-Zero (not a first-boot default; load it from the plugin),
identity `DIY-FFB-Grip-Warthog` / `0x8231`:

| Element | Setting |
|---|---|
| Shift chain | 3 x 74HC165 (24 bits): CS GPIO 4, SCK GPIO 5, MISO GPIO 6; 500 kHz, MODE0, active low, 3-poll debounce, all-zero = unplugged |
| Buttons 0-23 | chain bit *n* -> button *n* (bit 0 = MSB of the first byte) |

Grip connector (from `docs/thrustmaster_grip_pinout.xlsx`, Mini-DIN-5): 1 VDD,
2 CS, 3 CLK, 4 SDO (-> MISO), 5 GND. On PCB 13 the same chain runs on CS 8 /
SCK 9 / MISO 10 with 3.3 V GPIO; VDD must not drive SDO above 3.3 V, so check
what PCB 13 feeds VDD before wiring (Plan 30 §14). The hats are still plain
buttons: which bits they are is not known yet (Plan 30 §12).

## Safety (a config must never take USB away)

- **Validation** before anything is stored or applied: allowed pins only (not
  USB 19/20, strapping 0/3/45/46, flash/PSRAM 26-32, LED 21), no pin twice, one
  AS5600 per bus, one writer per axis/hat, ids and references, ranges, identity.
  A rejected config is answered with the field and the reason; the old one
  keeps running.
- **Boot order:** NVS read + validation, then USB + CDC, and only then the
  configured pins and buses. A hanging sensor can cost inputs, never the port.
- **Safe mode:** a boot counter in RTC memory. Three boots in a row that end
  within 10 s (panic, watchdog, brownout) and the next one starts without the
  stored config and with the default identity, USB + CDC up. A stored config
  that doesn't decode or validate also starts safe mode. A new valid config or
  *clear config* leaves it.
- **Bootloader:** opening the port at 1200 baud always enters the ROM
  bootloader, whatever the config; `enter_bootloader` is a second path.

## Build, test & flash

```sh
pio run                     # -> ../OTA/firmware_input-controller-s3-zero.ffbota
pio test -e native          # engine, validation, codec, MD500 vs. old grip, chain vs. GripReader
pio run -t upload           # flash from PlatformIO (1200 bps touch)
```

- **SimHub plugin:** System -> OTA -> **USB Flash...**, pick the controller and
  *Local .ffbota* -> `OTA/firmware_input-controller-s3-zero.ffbota`. *Update*
  keeps NVS (config, old grip calibration); *Factory reset* erases it.
- **PlatformIO:** follow `-t upload` with a plain `pio run`: the `.ffbota` is
  only written by a normal build.

Each successful build bumps the patch number in [`version`](version) (shared
scripts in `../ESP32/scripts/`). The package is **not** added to
`OTA/update_info.json`: that file is read by the FFB boards for WiFi OTA, and
the controller has no OTA. `.ffbota` board name: `DIY-FFB-InputController-S3-Zero`.

**First flash over the old grip firmware:** expect to rebind the grip once in
games: the HID descriptor grows from 5 buttons / 1 axis to 128 / 2 hats / 8.
If `joy.cpl` shows stale data, uninstall the device with its hidden children in
Device Manager.

## Notes

- Built on arduino-esp32 **3.3.12** (pioarduino platform, same as the FFB
  firmware), composite HID + CDC on every boot via
  [`firmware_libs/DiyUsb`](../firmware_libs/DiyUsb).
- The stock `lolin_s3_mini` variant hard-defines `USB_VID/PID`, so a
  project-local copy ([`variants/s3_zero`](variants/s3_zero/pins_arduino.h))
  `#ifndef`-guards them. The build-flag identity is only the default.
- Board knowledge (allowed pins, board name) is in
  [`include/Board.h`](include/Board.h).
