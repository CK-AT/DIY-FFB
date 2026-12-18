# firmware_libs

PlatformIO libraries shared by the DIY-FFB firmwares (`ESP32/` and
`InputController/`, Plan 30). Projects pick them up with:

```ini
lib_extra_dirs = ../firmware_libs
```

| Library | What | Platforms |
|---|---|---|
| `DiyFraming` | COBS + CRC16-Modbus framing (`DiyFraming.h`, platform-independent) and a mutex-guarded COBS stream over an Arduino `Stream` (`DiyFrameStream.h`). Host side: `SimHubPlugin/FrameSerial.cs`. | any; stream part ESP32 only |
| `DiyUsb` | Native USB composite HID + CDC: runtime VID/PID/product, every interface named after the product, 1200 baud → ROM bootloader. `host_connected()` = host has the CDC port open (DTR only, `tud_cdc_n_connected`); never use `(bool)cdc()` for that, it also needs RTS, which the plugin doesn't raise. | ESP32-S3, arduino-esp32 3.3.x |
| `InputElements` | The InputController's element engine: sources (digital pins, 74HC165 shift-register chains, AS5600) → processors (axis, threshold, button, hat) → HID output slots, plus config validation. Plain config structs, static allocation, hardware behind `ie::Hal` (`ArduinoHal` on ESP32). Linked by `InputController/` only (FFB gateway: Plan 30 phase 5). | any; `ArduinoHal` ESP32 only |

Rules:
- **arduino-esp32 3.3.12 only.** Every hardware env in the repo is on that
  platform; a new board env goes on it too.
- **No protobuf types here.** Message encode/decode stays in each firmware,
  on top of `DiyFraming`.
- **Native tests** for platform-independent code: `DiyFraming` in
  `ESP32/test/test_framing_native` (`pio test -e native` in `ESP32/`);
  `InputElements` in `InputController/test/` (`pio test -e native` in
  `InputController/`), because its config tests need the controller proto,
  which the FFB firmware must not compile.
- A change here rebuilds and affects every firmware that links it; test them all.
