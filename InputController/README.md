# InputController

Firmware for a **configurable USB HID input device** on a *Waveshare
ESP32-S3-Zero* or an *Espressif ESP32-S3-DevKitC-1*: grips, button boxes and
the like. Inputs, processing and the USB
identity come from a config stored on the device and edited from the SimHub
plugin, so one image serves every controller. Design and phasing:
[Plan 30](../docs/plans/30_input_controller.md). It does **not** talk to the FFB /
CAN-gateway firmware in [`../ESP32`](../ESP32).

Formerly `GripController/`, which hard-wired the MD500 collective grip. That
grip is now just the built-in default config, with unchanged behaviour.

## Boards

| Env | Board | Board policy | First-boot config | `.ffbota` board name |
|---|---|---|---|---|
| `input-controller-s3-zero` (default) | Waveshare ESP32-S3-Zero | `board::s3_zero` | MD500 collective (`0x8230`) | `DIY-FFB-InputController-S3-Zero` |
| `input-controller-s3-devkitc` | ESP32-S3-DevKitC-1 (N8 profile: 8 MB QIO, no PSRAM used) | `board::s3_devkitc` | Warthog HOTAS grip (`0x8231`) | `DIY-FFB-InputController-S3-DevKitC` |

One source tree; the env picks the board (`-DINPUT_CONTROLLER_BOARD_S3_DEVKITC`
selects the DevKitC in [`include/Board.h`](include/Board.h)), its allowed pins
and the config it boots into when nothing is stored. Any config can still be
loaded onto either board, as long as its pins are allowed there.

The DevKitC build is for "gateway 2" of the HOTAS setup: a bare DevKitC with
only the Warthog grip's SPI wired, which used to read the grip with the FFB
firmware (old env `esp32s3usbotg-ck-at`, `HAS_GRIP_SPI`). It replaces Plan 30
phase 5 (see [Plan 30 §13.6](../docs/plans/30_input_controller.md)).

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

## Built-in config: MD500 collective (S3-Zero)

Used on first boot of the S3-Zero (nothing in NVS `ctrl`), identity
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

## Built-in config: Warthog HOTAS grip (DevKitC)

`defaults::warthog_s3_devkitc()`, the DevKitC's first-boot default, identity
`DIY-FFB-HOTAS-Warthog` / `0x8231`. The same config as a file, for the
plugin's *Import JSON* (or the editor's *Warthog (DevKitC)* button):
[`configs/hotas_warthog_s3_devkitc.json`](configs/hotas_warthog_s3_devkitc.json).

| Element | Setting |
|---|---|
| Shift chain | 3 x 74HC165 (24 bits): CS GPIO 8, SCK GPIO 9, MISO GPIO 10 (the old FFB firmware's `HAS_GRIP_SPI` wiring); 500 kHz, MODE0, active low, **8-poll** debounce, all-zero = unplugged |
| Buttons 0-23 | chain bit *n* -> button *n* (joy.cpl 1-24) |

- **Debounce 8, not 3:** the FFB firmware read the grip from its ~100 Hz
  joystick update, so its 3 reads took ~33 ms. This firmware reads every 4 ms
  tick; 8 reads keep the ~33 ms the grip has been used with.
- **Button numbers changed:** the FFB firmware put bit *n* at button 24 + *n*
  (joy.cpl 25-48), because its low buttons belonged to the FFB functions. Here
  they start at 1. The board is a new USB device anyway (new PID), so every
  binding has to be redone either way.
- **No hats** yet (Plan 30 §12).
- The old grip firmware's `grip` calibration (MD500 migration) is never
  looked at on this board.

## Example config: Warthog grip on an S3-Zero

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

- **Validation** before anything is stored or applied: allowed pins only, no pin twice, one
  AS5600 per bus, one writer per axis/hat, ids and references, ranges, identity.
  A rejected config is answered with the field and the reason; the old one
  keeps running. Allowed pins (`InputControllerInfo.limits.allowed_pins`):
  - **S3-Zero:** 1, 2, 4-18, 33-44, 47, 48. Not USB 19/20, strapping
    0/3/45/46, flash/PSRAM 26-32, LED 21.
  - **DevKitC-1:** 1, 2, 4-18, 21, 39-42, 47. Not USB 19/20, strapping
    0/3/45/46, flash 26-32, octal PSRAM 33-37 (R8 modules; refused on every
    module since the board can't tell), RGB LED 38 (v1.1) and 48 (v1.0),
    UART0 43/44 (wired to the on-board USB-UART bridge).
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
pio run                                # S3-Zero -> ../OTA/firmware_input-controller-s3-zero.ffbota
pio run -e input-controller-s3-devkitc # DevKitC -> ../OTA/firmware_input-controller-s3-devkitc.ffbota
pio test -e native                     # engine, validation, codec, board policies, built-in configs,
                                       # MD500 vs. old grip, chain vs. GripReader
pio run -t upload                      # flash from PlatformIO (1200 bps touch)
```

- **SimHub plugin:** System -> OTA -> **USB Flash...**, pick the controller and
  *Local .ffbota* -> the env's package in `OTA/`. *Update*
  keeps NVS (config, old grip calibration); *Factory reset* erases it.
- **PlatformIO:** follow `-t upload` with a plain `pio run`: the `.ffbota` is
  only written by a normal build.

Each successful build bumps the patch number in [`version`](version) (shared
scripts in `../ESP32/scripts/`). Both envs share that file, so building them
back to back gives the second env the next patch number. To give both the same
version, touch `version` between the two builds (any change of its mtime counts
as "set by hand"), e.g.
`pio run -e input-controller-s3-zero && touch version && pio run -e input-controller-s3-devkitc`. The package is **not** added to
`OTA/update_info.json`: that file is read by the FFB boards for WiFi OTA, and
the controller has no OTA. `.ffbota` board names: see [Boards](#boards); the
plugin takes any `DIY-FFB-InputController-*` as controller firmware.

**First flash over the old grip firmware:** expect to rebind the grip once in
games: the HID descriptor grows from 5 buttons / 1 axis to 128 / 2 hats / 8.
If `joy.cpl` shows stale data, uninstall the device with its hidden children in
Device Manager.

**Converting HOTAS gateway 2 (DevKitC, FFB firmware) to the InputController:**

1. Plug the DevKitC's **USB** connector (native USB, not *UART*) in. It shows
   up as gateway 2 (`303B:8212`).
2. Build `pio run -e input-controller-s3-devkitc`, then in SimHub System -> OTA
   -> **USB Flash...** pick gateway 2, *Local .ffbota* ->
   `OTA/firmware_input-controller-s3-devkitc.ffbota`, preferably *Factory
   reset* (the FFB firmware's settings in NVS are useless to the controller).
   The dialog warns that the port runs FFB firmware: confirm. (Or:
   `pio run -e input-controller-s3-devkitc -t upload --upload-port COMx`.)
3. The board restarts as a new device: `303B:8231` "DIY-FFB-HOTAS-Warthog",
   a joystick plus a new COM port, and appears on the plugin's input
   controller tab. The grip works right away (built-in config).
4. Rebind the grip in games and SimHub: buttons are now 1-24 (were 25-48 on
   gateway 2), on a different device.

## Notes

- Built on arduino-esp32 **3.3.12** (pioarduino platform, same as the FFB
  firmware), composite HID + CDC on every boot via
  [`firmware_libs/DiyUsb`](../firmware_libs/DiyUsb).
- The stock `lolin_s3_mini` and `esp32s3` variants hard-define `USB_VID/PID`,
  so project-local copies ([`variants/s3_zero`](variants/s3_zero/pins_arduino.h),
  [`variants/s3_devkitc`](variants/s3_devkitc/pins_arduino.h)) `#ifndef`-guard
  them. The build-flag identity is only the default.
- Board knowledge (allowed pins, board name, built-in config) is in
  [`include/Board.h`](include/Board.h).
