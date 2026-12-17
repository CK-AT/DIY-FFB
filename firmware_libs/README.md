# firmware_libs

PlatformIO libraries shared by the DIY-FFB firmwares (`ESP32/`, and the
InputController from Plan 30 phase 1). Projects pick them up with:

```ini
lib_extra_dirs = ../firmware_libs
```

| Library | What | Platforms |
|---|---|---|
| `DiyFraming` | COBS + CRC16-Modbus framing (`DiyFraming.h`, platform-independent) and a mutex-guarded COBS stream over an Arduino `Stream` (`DiyFrameStream.h`). Host side: `SimHubPlugin/FrameSerial.cs`. | any; stream part ESP32 only |
| `DiyUsb` | Native USB composite HID + CDC: runtime VID/PID/product, every interface named after the product, 1200 baud → ROM bootloader. | ESP32-S3, arduino-esp32 3.3.x |

Rules:
- **arduino-esp32 3.3.12 only.** Every hardware env in the repo is on that
  platform; a new board env goes on it too.
- **No protobuf types here.** Message encode/decode stays in each firmware,
  on top of `DiyFraming`.
- **Native tests** for platform-independent code live with the FFB firmware:
  `ESP32/test/test_framing_native` (`pio test -e native` in `ESP32/`).
- A change here rebuilds and affects every firmware that links it; test them all.
