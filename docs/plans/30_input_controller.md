# Plan 30 — InputController: a configurable USB input device

Turn `GripController/` from a hard-wired grip (pins and behaviour in
`GripConfig.h`) into **InputController**: a **generic USB HID input device whose inputs, processing and
USB identity are configured at runtime from the SimHub plugin**, over the same
COBS + CRC16 + protobuf transport the FFB boards use. One firmware image serves
every controller: the MD500 collective grip, a Thrustmaster HOTAS grip, a button
box, and so on. Only the stored config differs.

**Naming.** The project folder becomes `InputController/`, the `.ffbota` board
`DIY-FFB-InputController-S3-Zero`, the plugin's port role `InputController`.
In this document "controller" means an InputController.

**Related:**
- [Plan 29](29_usb_port_detection_and_flasher.md): VID/PID scheme, `UsbDeviceScanner`, USB Flash dialog.
- [Plan 11](11_grip_actions_migration.md) / [Plan 25](25_unified_msfs_input_binding.md): how grip inputs reach SimHub and MSFS today.

---

## 1. Why

- **Every new controller is a firmware fork today.** Wiring, button order, the
  virtual axis button, product name and PID are compile-time constants in
  `GripController/include/GripConfig.h` and `GripController/platformio.ini`
  (both replaced in phase 1).
- **The HOTAS grip is tied to an FFB board.** It works, but only through
  `GripReader` on PCB 13 configured as gateway 2
  ([GripReader.cpp](../../ESP32/src/GripReader.cpp),
  [Main.h:461](../../ESP32/include/Main.h#L461)). It costs a full FFB board for
  24 buttons, and its button indices (24–47) are hard-coded in
  [CommManager.cpp:847](../../ESP32/src/CommManager.cpp#L847).
- **The building blocks already exist:**
  - The grip firmware runs composite HID + CDC on every boot and can be flashed
    with a 1200 bps touch.
  - [ProtobufSerial<T>](../../SimHubPlugin/ProtobufSerial.cs) is already generic
    over the message type.
  - The FFB firmware already sets PID and product name at runtime
    ([CommManager.cpp:113](../../ESP32/src/CommManager.cpp#L113)).

## 2. Goals / non-goals

**Goals**
- One firmware, configured at runtime: inputs, processing, HID mapping, **USB
  product name and PID**.
- Phase-1 element types: digital pins, AS5600 magnetic angle sensor,
  74HC165 shift-register chain, threshold (virtual) buttons, 4-way hats.
- A config can never take USB away (§6). The board is often inside a grip with
  no reachable BOOT button.
- Today's MD500 grip and the PCB-13 HOTAS grip are both expressible as configs
  with unchanged behaviour.

**Non-goals (v1)**
- Profile-dependent controller configs. A controller has **one** config, outside
  the Hardware → Profile → User layering.
- Running on the FFB boards. Keep the element engine portable (§9) so the
  gateway could replace `HAS_GRIP_SPI` later, but don't do it in this plan.
- Per-config HID descriptors (see §4).
- OTA. The controller has no WiFi path; USB flashing only.

## 3. Architecture: sources → processors → outputs

```
 Sources (hardware)          Processors                    Outputs (HID slots)
 ─────────────────           ──────────                    ───────────────────
 DigitalPin      ─ bit ─┐
 ShiftRegChain   ─ bits ┼──► ButtonMap (invert) ─────────► button[0..127]
                        ├──► HatMap (4 bits → 8-way) ────► hat[0..1]
 AS5600          ─ angle┼──► AxisProc (unwrap, cal, ──────► axis[X..]
 (later: ADC, …)        │      invert, deadzone)    └─ val ─► ThresholdButton
                        │                                    (on/off, hysteresis)
                        │                                      └────► button[n]
```

- **Sources** produce *channels*: digital channels (one per pin or shift-register
  bit) and analog channels (a raw value per sensor). Each source has a small
  numeric `id` that processors reference. No string lookups at runtime.
- **Processors** read channels and write output slots. Several digital mappings
  may target the same button: they are OR-ed. Two processors writing the same
  axis is a validation error.
- **One fixed tick** (4 ms, as today): poll all sources → run processors →
  `sendState()`. With a few elements this stays far below 1 ms per tick.

### 3.1 Phase-1 element types

| Element | Config fields | Notes / source of truth |
|---|---|---|
| **I2cBus** | `bus` (0/1), `sda`, `scl`, `freq_hz`, `internal_pullups` | 2 hardware controllers on the S3. Today's grip runs 100 kHz on internal pull-ups. |
| **DigitalPin** | `pin`, `pull` (up/down/none), `active_low`, `debounce_ms` | From today's `BUTTON_PINS` handling (5 ms debounce). |
| **As5600** | `bus`, `invert`, `max_step` | Port of today's grip code: 0/4095 unwrap, glitch reject (`MAX_ANGLE_STEP` 512), auto-calibration. The AS5600 has a **fixed address 0x36**, so at most one per I2C bus (two per board) until a mux or an AS5600L is supported. |
| **ShiftRegChain** | `sck`, `miso`, `cs`, `bytes` (1–4), `freq_hz`, `spi_mode`, `debounce_polls`, `active_low`, `disconnect_on_all_zero` | Direct port of [GripReader](../../ESP32/src/GripReader.cpp), proven with the Warthog grip on PCB 13: HSPI, 500 kHz, MODE0, MSB first, CS drives CE, 5 µs settle, per-bit debounce of 3 polls, an all-zero read means the grip is unplugged. Defaults = those values (proto3 has no defaults: `freq_hz`/`debounce_polls` 0 mean 500 kHz / 3; the bools are set explicitly). Bit *n* = MSB of byte 0 first, same as `isPressed()`. At most **2** chains, one per general-purpose SPI controller (chain 0 on HSPI like GripReader, chain 1 on FSPI); details §13.2. |
| **AxisProc** | `source`, `output_axis`, calibration (`auto` \| `stored min/span`), `invert`, `deadzone_low/high` | Calibration replaces NVS namespace `grip` (§5.2). |
| **ThresholdButton** | `source` (an AxisProc), `on`, `off`, `output_button` | Generalises today's `AXIS_BUTTON_THRESHOLD`/`HYSTERESIS`. Two thresholds rather than threshold + hysteresis: `on > off` fires on rising travel, `on < off` on falling. Uses the processed 0..1 travel, like today. |
| **ButtonMap** | `source` (digital channel), `output_button`, `invert` | |
| **HatMap** | `up/right/down/left` channels, `output_hat` | The HOTAS hats are 4 switches. Diagonals from adjacent pairs; opposite pairs cancel. |

**Later:** ADC axis, rotary encoder (pulse per detent), toggle/latch,
pulse-on-press, shift layers, other magnetic sensors (AS5048, TLV493D, MLX90393).

## 4. Fixed HID descriptor (deliberately *not* configurable)

The HID report layout is the **same superset on every controller**, built once
at boot: **128 buttons, 2 hats, 8 axes**.
- **Why fixed:** games bind by device + button/axis index. A layout that changed
  with the config would need USB re-enumeration on every edit and would silently
  shift bindings. Unused slots simply stay at rest.
- **Library limits:** Joystick_ESP32S2 takes the button count as a constructor
  argument and supports at most 2 hats.
- **Axes (from the library source, phase 1):** Joystick_ESP32S2 can emit at
  most 11 16-bit axes: Generic Desktop **X, Y, Z, Rx, Ry, Rz** (usages
  0x30–0x35) and Simulation Controls **Rudder, Throttle**, Accelerator, Brake,
  Steering (0xBA, 0xBB, 0xC4, 0xC5, 0xC8). It has no Slider/Dial/Wheel usages.
  The 8 axes are therefore **X, Y, Z, Rx, Ry, Rz, Rudder, Throttle**, output
  index 0–7 in that order. Descriptor: 121 of the library's 150-byte buffer;
  report 33 bytes (16 button + 1 hat + 16 axis). Still to confirm on hardware
  in `joy.cpl`/DirectInput that Rudder and Throttle show up as two separate
  axes (DirectInput maps Simulation usages onto its fixed axis set). If they
  don't, replace the library's descriptor with Slider + Dial **before anyone
  binds**; changing it later breaks bindings.
- **Known limit:** WinMM games (`joyGetPosEx`) only see 32 buttons and 6 axes.
  Map important controls into the low indices; the UI should hint at that.

## 5. USB identity and config storage

### 5.1 Identity is part of the config
`InputControllerConfig.identity` = `{ product_name, pid }`. VID stays `0x303B`;
manufacturer stays `OpenSource`.
- **When it applies:** read from NVS in `setup()` and applied with
  `USB.PID()`/`USB.productName()` before `USB.begin()`, the same pattern as the
  FFB firmware. The build-flag `USB_PID`/`USB_PRODUCT` become **defaults only**,
  used without a stored identity and in safe mode.
- **PID range:** restricted to the grip block **`0x8230`–`0x823F`**, so the
  plugin and the flasher always recognise the device as a controller. Reject
  anything else.
- **Product name:** printable ASCII only (the string callback widens `char` to
  UTF-16 one byte at a time), 1–48 chars.
- **Changing identity needs a USB reconnect.** The firmware acks, saves, then
  reboots (normal app restart, not the bootloader). Windows then sees a new
  device: new COM port number, new joystick instance, **game bindings for that
  controller are lost**, and Windows caches the product name per VID/PID.
  The UI must say this before applying.
- **Uniqueness:** give each controller its own PID. Two identical PIDs still
  work (Windows separates them by the MAC-based serial number), but they share
  the cached name.

### 5.2 Storage
- **NVS namespace `ctrl`:**
  - `cfg`: the encoded `InputControllerConfig` protobuf;
  - `ver`: the schema version.
  - Write order: encode → validate → write `cfg` → commit. A failed validation
    never touches NVS.
- **Calibration lives inside the config** (AxisProc `stored min/span`). There's
  no separate calibration key. "Save calibration" writes the measured values into
  the live config, persists it, and pushes the updated config to the plugin.
- **Migration from today's grip firmware:** on first boot, with no `ctrl/cfg`
  but an existing `grip` calibration, build the built-in MD500 default config
  (§11) with that calibration filled in. The keep-config flash of the new
  firmware therefore keeps the current calibration.
- **Plugin backup:** the plugin keeps the last config it read from each
  controller, keyed by USB serial number, so a factory reset or a new board can
  be restored in one click. **The device stays the authority**; the plugin copy
  is only a backup.

## 6. Safety: a config must never take USB away

USB is the only way in. A config is not allowed to break it.

1. **Validation on the device** (reject the whole config and keep the old one):
   - pins not on the board's allowed list. On the S3-Zero reject at least:
     - USB D−/D+ **19/20**;
     - strapping pins **0, 3, 45, 46**;
     - in-package flash/PSRAM pins **26–32**;
     - the RGB LED pin, if used.
   - a pin used twice; more than 2 I2C buses; two AS5600 on one bus;
   - two writers on one axis; output indices out of range;
   - an identity outside §5.1;
   - list sizes above the nanopb `max_count` limits.

   Rejection returns a typed `ApplyResult` with the field and the reason.
2. **Safe mode:** a boot counter in `RTC_NOINIT` memory. It survives panics and
   watchdog resets, so it costs no flash wear.
   - Increment the counter early in `setup()`; clear it after 10 s of stable
     running.
   - **After 3 crashed boots in a row,** start without the stored config and
     with the **default identity**, but with USB + CDC up. Report
     `safe_mode = true` and the reason in `InputControllerInfo`.
   - Only the plugin's "Clear config" or a new valid config leaves safe mode.
3. **Setup order:** USB comes up before any configured source is initialised.
   Only NVS read + validation + identity run before `USB.begin()`. A hanging
   sensor or bus can then cost inputs, never the serial port.
4. **Bootloader entry stays unconditional:** the 1200 bps line-coding handler
   (now in [DiyUsb](../../firmware_libs/DiyUsb/src/DiyUsb.cpp)) is registered
   before the CDC interface begins, independent of the config. A `InputControllerCommand.enter_bootloader`
   is added as a second path.
5. **Never block on the CDC port:** `setTxTimeoutMs(0)` stays. State streaming
   only runs while the plugin asks for it (§7).

## 7. Protocol

**New file `proto/diy_input_controller.proto`**, not part of `diy_ffb_protocol.proto`.
Why separate, and how the FFB side can still carry it later: §10. Framing is
unchanged: COBS + CRC16-Modbus + 0x00 delimiter.
- **Firmware:** `DiyFraming` (`FrameStream` + `check_crc`/`append_crc`), the
  same library the FFB [SerialManager](../../ESP32/src/SerialManager.cpp) uses.
- **Plugin:** `ProtobufSerial<InputControllerMessage>`.
- **C# namespace:** set `option csharp_namespace` so generated types can't clash
  with the FFB protocol.

```proto
message InputControllerMessage {
  oneof payload {
    InputControllerInfo    info          = 1;  // device → plugin, on connect + on request
    InputControllerConfig  config        = 2;  // both directions (get reply / set)
    ConfigRequest     get_config    = 3;  // plugin → device
    ApplyResult       apply_result  = 4;  // device → plugin, reply to a set
    InputControllerState   state         = 5;  // device → plugin, only while streaming
    InputControllerCommand command       = 6;  // plugin → device
    InputControllerLog     log           = 7;  // device → plugin
  }
}
```

- **`InputControllerInfo`:**
  - firmware version and board name;
  - MAC serial;
  - schema version;
  - `safe_mode` and its reason;
  - limits (max elements per type, button/axis/hat counts, allowed pins), so the
    UI never hard-codes board knowledge.
- **`InputControllerConfig`:** `identity`, then repeated `i2c_buses`, `digital_pins`,
  `as5600`, `shift_chains`, `axis_procs`, `threshold_buttons`, `button_maps`,
  `hat_maps`.
- **`InputControllerState`:**
  - raw source values (pin bits, shift-chain bits as read and debounced,
    AS5600 raw angle + AGC + magnet status);
  - processed axis values and the output button/hat/axis state.
  - **Streamed at 20–30 Hz only between `command.start_stream` /
    `stop_stream`**, with a 5 s keep-alive from the plugin. This is a lesson from
    the gateway: never flood the link or the UI by default.
- **`InputControllerCommand`:**
  - `start_stream`, `stop_stream`;
  - `reset_calibration(axis)`, `save_calibration`;
  - `clear_config` (the "factory reset" of the config only);
  - `reboot`, `enter_bootloader`.
- **`InputControllerLog`:** level + text. Replaces the free-text CDC prints (magnet
  health and so on). The plain-text debug output goes away once the protocol
  owns the port.

**Port ownership:** once the protocol is live, the CDC port is the plugin's. A
serial monitor can still connect when the plugin is closed. The device should
ignore bytes that don't decode as frames, so stray typing can't harm it.

## 8. Plugin

- **`UsbDeviceScanner`** ([UsbDeviceScanner.cs:68](../../SimHubPlugin/UsbDeviceScanner.cs#L68)):
  - Rename the role `Grip` → `InputController` and match the PID range
    `0x8230..0x823F`, not just `== 0x8230`.
  - Label ports with the product name.
  - Track controllers by **USB serial number** (from the composite parent, see
    Plan 29 §2), since PID and COM port change when the identity changes.
- **`InputControllerConnection`:** one per detected controller, independent of the
  gateway connection.
  - Auto-connects and reads `InputControllerInfo` + config.
  - Releases the port for the flasher, the same way the gateway yields
    (Plan 29 §4.5).
  - Message handling stays off the UI thread. State goes through a
    "latest-value" slot drained by a UI timer, the same pattern as the gateway
    fix in 4d2d76cf.
- **UI: "Input Controllers" tab**
  - Device list: name, PID, firmware, safe-mode badge.
  - Identity editor, with the "bindings will be lost" warning.
  - Element editor: lists per element type, pin pickers limited to
    `InputControllerInfo.allowed_pins`, conflicts shown before sending.
  - **Live view:** raw and processed values next to each element. Shift-chain
    bits as a grid, magnet AGC and status, threshold state. This is what makes
    calibration and threshold setup quick.
  - Calibration buttons, apply/revert, JSON import/export, "restore backup".
- **Flash dialog:** the grip-vs-FFB board-name check in
  [UsbFlashDialog.xaml.cs:259](../../SimHubPlugin/UsbFlashDialog.xaml.cs#L259)
  accepts both `DIY-FFB-Grip-S3-Zero` and `DIY-FFB-InputController-S3-Zero`
  as controller firmware during the transition.
- **Future, not this plan:** the plugin already receives controller state over
  CDC, so it could expose buttons as SimHub input mappings directly (Plan 11
  style) without going through DirectInput.

## 9. Firmware structure

- `GripController/` is renamed to `InputController/` (phase 1).
- **Element engine** in the shared `InputElements` library (§10.2):
  - one class per source type, with `begin()` / `poll()` / channels;
  - one per processor type, with `run()`.
- **`InputController/src/Main.cpp`** shrinks to: USB/CDC setup (via `DiyUsb`),
  protocol pump (via `DiyFraming`), config load/validate/apply, tick.
- **Keep the element engine free of USB and protocol code.** It takes a decoded
  config and writes into an output struct. That keeps it unit-testable as native
  tests and lets the FFB gateway adopt it later in place of `HAS_GRIP_SPI`.
- **Applying a config at runtime:** stop the tick, tear down all sources
  (`Wire.end()`, `spi->end()`, pins back to input), build the new set, restart.
  No reboot needed unless the identity changed.
- nanopb with `max_count` options in `proto/diy_input_controller.options`, and
  static allocation for elements. No heap churn on config apply.

## 10. Shared codebase and protocol

Two separate questions: does the InputController share the **protocol** with the
FFB firmware, and does it share **firmware code**? The plugin side needs no
decision: `FrameSerial` and `ProtobufSerial<T>` are already generic, and
`UsbDeviceScanner` and the flasher already serve both device families.

### 10.1 Protocol

| | **A. Separate proto** | **B. One proto, one `Message`** | **C. Separate proto, importable** |
|---|---|---|---|
| Codegen | 2nd `protoc` call in the csproj pre-build (today it compiles one file), own `custom_nanopb_protos` in the controller project | nothing new | as A, plus an `import` in the FFB proto in phase 5 |
| Plugin | 2nd envelope type, 2nd dispatcher | one dispatcher | as A |
| FFB firmware RAM | unaffected | **grows**: see below | unaffected until phase 5, then only by a reference |
| Controller firmware | small generated code | carries ~730 lines of FFB types it never uses | small |
| Releases | independent | a schema change touches both firmwares and the shared options file (`--error-on-unmatched`) | independent; the FFB side picks up changes when it chooses |
| Gateway hosting inputs (phase 5) | needs an extra envelope then | free | one `import` + one field |
| Shared small messages (log, device info) | duplicated (~20 lines) | shared | can share via a tiny common file if it matters |

**The deciding cost of B is nanopb's static layout.** `Message` is a oneof, so
nanopb makes it a union sized by its largest member. The FFB firmware places
`Message` on task stacks in many places (`CommManager.cpp`, `Main.cpp`) and keeps
long-lived copies (`CommManager::_state_message`, `ConfigManager::_temp_message`,
`SerialManager::state_message`). An input config with static repeated fields
(tens of elements, ~1–2 KB) would grow every one of those, plus the 1024-byte
serial RX buffer, for a feature most FFB boards never use. Stack overflows in the
realtime tasks are the likely symptom, and they're hard to trace back to a proto
change.

**Recommendation: C.** `diy_input_controller.proto` stands alone, with its own
`InputControllerMessage` envelope on the controller's USB port. All type names
carry the `InputController` prefix, so both files can later live in one
compilation without clashes; set `option csharp_namespace` too. If phase 5
happens, `diy_ffb_protocol.proto` imports it and adds one `Message` field for
the input config. That field must not inline the config into the union: carry it
as a separately decoded payload (for example a nanopb callback field) so the FFB
`Message` stays its current size. Settle the exact mechanism in phase 5.

### 10.2 Firmware code

What's already duplicated or near-duplicate between the two firmwares:

| Piece | FFB firmware | GripController today |
|---|---|---|
| USB string descriptor callback (product name on every interface string, MAC serial) | `ESP32/src/Main.cpp` | `GripController/src/Main.cpp`, copied |
| 1200 bps → bootloader handler, `enableReboot(false)` | `ESP32/src/Main.cpp` | copied |
| COBS + CRC16 framing | `SerialManager` + `MessageTools` | — (needed in phase 1) |
| Shift-register reader | `GripReader` | ported in phase 2 (`InputElements` ShiftRegChain) |
| Version + `.ffbota` scripts | `ESP32/scripts/` | already shared via `../ESP32/scripts` |

**Pros of sharing**
- Fix once. The USB descriptor quirks and the COBS framing are exactly where the
  subtle bugs have been (the .NET COBS encoder corrupted every frame ≥ 255 bytes;
  Windows naming the device "TinyUSB HID"). Two copies drift.
- Phase 5 becomes "link the library" instead of "port again".
- One framing implementation (and one nanopb version) across both.

**Cons / costs**
- **One platform only.** Both firmwares build on arduino-esp32 3.3.12 (the FFB
  legacy 2.0.17 envs were removed 2026-12), so shared libs target 3.3.12 and
  nothing else. Keep it that way: a new board env goes on the same platform.
- **The FFB framing is bound to the FFB protocol.** `SerialManager` and
  `MessageTools` take `const Message &` and include `diy_ffb_protocol.pb.h`.
  Sharing them means splitting a byte-level layer (COBS + CRC, frames in/out)
  from the message layer. That is a refactor of working FFB code, so it needs a
  hardware regression test on PCB 13.
- **Realtime budget.** In the FFB firmware the element engine would run inside
  the comm task. Its `poll()` must stay bounded: an AS5600 read at 100 kHz costs
  ~0.3 ms.
- **Ownership.** A change to a shared lib means rebuilding and testing both
  firmwares.

**Recommendation: share the low-level pieces, keep the apps separate.**
- New top-level `firmware_libs/`, added to both projects with `lib_extra_dirs`.
  It holds three PlatformIO libraries:
  - **`DiyUsb`:** string descriptor callback, 1200 bps handler, identity setup
    (VID/PID/product before `USB.begin()`).
  - **`DiyFraming`:** COBS + CRC16 on byte buffers, no protobuf types.
    `SerialManager`/`MessageTools` keep the `Message` encode/decode on top.
  - **`InputElements`:** the element engine (sources, processors, output struct),
    built for the InputController from day one but only linked into the FFB
    firmware in phase 5. Stays free of USB and protocol code (§9).
- `DiyUsb` and `DiyFraming` are phase 0: small, already proven, and the
  InputController needs them in phase 1 anyway.
- **Not shared:** `CommManager`, `ConfigManager`, the FFB `Main.cpp`, the
  InputController's `Main.cpp`. They differ in purpose, and keeping them apart is
  what lets each firmware evolve on its own.
- **Native tests:** `InputElements` and `DiyFraming` have no hardware
  dependencies beyond thin wrappers, so they can run in the existing `[env:native]`
  test setup (the COBS round trip with the 1–1600-byte payloads that caught the
  .NET bug belongs there).

## 11. Built-in configs (defaults and examples)

Ship these as JSON in the plugin and one compiled-in default in the firmware:
- **MD500 collective** (today's grip):
  - 4 digital pins (8–11, active low, 5 ms) → buttons 0–3;
  - AS5600 on bus 0 (SDA 1 / SCL 2, 100 kHz, internal pull-ups) → AxisProc
    → axis X;
  - ThresholdButton on 0.75/0.73 → button 4;
  - identity `DIY-FFB-Grip-MD500-Collective` / `0x8230`.

  This is also the firmware's first-boot default (§5.2).
- **Warthog HOTAS grip** (`defaults::warthog_grip()`, phase 2; an example,
  not a first-boot default):
  - ShiftRegChain with the PCB-13 settings (3 bytes, 500 kHz, MODE0, active
    low, 3-poll debounce, all-zero = unplugged);
  - pins on a dedicated S3-Zero: **CS 4 / SCK 5 / MISO 6** (header pins, not
    forbidden, clear of the MD500's 1/2/8–11; PCB 13 uses CS 8 / SCK 9 /
    MISO 10). Grip connector per `docs/thrustmaster_grip_pinout.xlsx`
    (Mini-DIN-5): 1 VDD, 2 CS, 3 CLK, 4 SDO, 5 GND;
  - bit *n* → button *n* (0–23). PCB 13 uses 24 + *n* only because its low
    buttons belong to the FFB functions; a dedicated controller starts at 0,
    inside WinMM's 32 buttons;
  - **no HatMaps yet:** the hat bits are unknown (§12). Once read from the
    live view, replace those button maps with HatMaps;
  - identity `DIY-FFB-Grip-Warthog` / `0x8231`.

- **Warthog HOTAS grip on the ESP32-S3-DevKitC-1** (`defaults::warthog_s3_devkitc()`,
  §13.6; **the first-boot default of the `input-controller-s3-devkitc` env**,
  also `InputController/configs/hotas_warthog_s3_devkitc.json` and the editor's
  *Warthog (DevKitC)* button):
  - the same chain on the old gateway-2 wiring **CS 8 / SCK 9 / MISO 10**,
    with **`debounce_polls = 8`** (≈ 33 ms at the 4 ms tick, the time constant
    the grip was used with, §13.2);
  - bit *n* → button *n* (the FFB firmware used 24 + *n*); no HatMaps;
  - identity `DIY-FFB-HOTAS-Warthog` / `0x8231` (same PID as the S3-Zero
    example: same device role, only one exists).

## 12. Open questions

- ~~**Exact 8-axis set** exposed by Joystick_ESP32S2 (§4).~~ Answered in
  phase 1 from the library source: X, Y, Z, Rx, Ry, Rz, Rudder, Throttle (§4).
  Only the DirectInput view of Rudder/Throttle is left for the hardware test.
- **Warthog hat bits:** which of the 24 bits form the hats. Still open after
  phase 2: nothing in the repo says. `docs/thrustmaster_grip_pinout.xlsx` is
  the connector wiring (RJ45 / ribbon / Mini-DIN-5 → VDD, CS, CLK, SDO, GND),
  not a bit map, and PCB 13 maps all 24 bits as plain buttons. Read them with
  the plugin's live view (phase 3: `InputControllerState.shift_chain_bits`) or
  in `joy.cpl` with the phase-2 Warthog config, then add the HatMaps to §11.
- ~~**Does the HOTAS stay on PCB 13 once a dedicated controller exists?**~~
  Answered 2026-12-19: the HOTAS was never on PCB 13 but on "gateway 2", a bare
  ESP32-S3-DevKitC-1 with only the grip's SPI wired. That board now runs the
  InputController (§13.6), so phase 5 is dropped and `GripReader` can be
  retired.

## 13. Phasing

| Phase | Scope | Exit criterion |
|---|---|---|
| **0** ✅ | Shared firmware libs (§10.2): extract `DiyFraming` and `DiyUsb` from the FFB firmware, switch the FFB main env to them | FFB firmware behaves unchanged on PCB 13 (protocol, HID name, 1200 bps flash). **Done 2026-12-17, compile + native tests only** (`test_framing_native`: CRC check value, COBS vectors, 1–1600 B round trips, overflow/truncation); hardware check deferred to the end of the plan. `DiyFraming` has its own COBS (PacketSerial and FastCRC dropped): its decoder never delivers empty, overflowed or truncated frames, which PacketSerial did |
| **1** ✅ | Rename `GripController/` → `InputController/`. Firmware core: element engine (DigitalPin, As5600, AxisProc, ThresholdButton, ButtonMap, HatMap), fixed 128/2/8 descriptor, `diy_input_controller.proto`, NVS storage + validation + safe mode, runtime identity, migration from the `grip` namespace, built-in MD500 default | MD500 grip flashed with keep-config behaves exactly as before (same buttons, axis, threshold, calibration kept); a corrupt config forces safe mode with USB alive; a 1200 bps re-flash works from safe mode. **Done 2026-12-17, compile + native tests only; hardware test deferred to the end of the plan.** Deviations: §13.1 |
| **2** ✅ | ShiftRegChain (port of `GripReader`) + Warthog config on a dedicated S3-Zero | all 24 bits and both hats correct in `joy.cpl`; disconnecting the grip releases all buttons. **Done 2026-12-17, compile + native tests only; hardware test deferred to the end of the plan.** Hats not mapped yet (§12). Deviations: §13.2 |
| **3** ✅ | Plugin: scanner range + serial tracking, `InputControllerConnection`, minimal tab (info, identity, JSON import/export, live view, calibration commands), backups | change PID + name from the plugin → device re-enumerates, plugin finds it again by serial, config intact. **Done 2026-12-17, build only** (plus a scratch harness: max-size config frame and JSON round trips, CfgMgr serial lookup on other USB devices); hardware test deferred to the end of the plan. Deviations: §13.3 |
| **4** ✅ | Full element editor UI with pin/conflict checks | build the MD500 config from scratch in the UI without touching JSON. **Done 2026-12-17, build only** (plus scratch harnesses: client validation diffed against the firmware validator, templates against `DefaultConfig.cpp`, and the MD500-from-scratch clicks replayed on the real control); hardware test deferred to the end of the plan. Deviations: §13.4 |
| ~~**5** (opt.)~~ **replaced** | ~~FFB gateway links `InputElements` in place of `HAS_GRIP_SPI`; FFB proto imports the input config (§10.1)~~ → the InputController runs on the HOTAS gateway's ESP32-S3-DevKitC-1 instead (user decision 2026-12-19) | **Done 2026-12-19, compile + native tests + plugin build only.** §13.6 |
| **later** | ADC, encoders, toggle/pulse, shift layers, more sensors, I2C mux | — |

### 13.1 Phase 1 notes and deviations

Where the implementation differs from or adds to the text above:

- **Layout:** env `input-controller-s3-zero` (was `grip-s3-mini`), variant
  `variants/s3_zero`, package `OTA/firmware_input-controller-s3-zero.ffbota`.
  App sources: `Main.cpp` (boot order, protocol, tick), `ConfigCodec`
  (proto ↔ `ie::Config`), `DefaultConfig` (MD500 + migration), `ConfigStore`
  (NVS), `BootGuard` (safe-mode counter), `include/Board.h` (allowed pins).
- **`InputElements` has its own plain config structs** (`ie::Config`), not the
  nanopb types: `firmware_libs` carries no protobuf types. The app translates
  losslessly (full wire widths) and `ie::validate()` judges the values, so the
  phase-5 gateway can link the engine without this proto.
- **Proto names:** every type has the `InputController` prefix, also the ones §7
  writes without it (`InputControllerConfigRequest`,
  `InputControllerApplyResult`), and every enum value the `INPUT_CONTROLLER_`
  prefix (proto3 enum values are file-global; nanopb `long_names:false`).
  `InputControllerCommand` is `type` enum + `target` + `stream_interval_ms`
  instead of a oneof; the keep-alive is resending `START_STREAM`; a
  `GET_INFO` command was added for "info on request". `InputControllerConfig`
  field numbers 1–9 in §7 order; `InputControllerShiftRegChain` is defined
  (field 5) but rejected with `NOT_SUPPORTED` until phase 2, and
  `limits.max_shift_chains` reports 0.
- **References:** one id namespace (ids ≥ 1) across digital pins, shift chains,
  AS5600s and AxisProcs; digital channels are `{source id, bit}`. Missing
  HatMap directions are allowed (never pressed); a hat with none is rejected.
- **Where the grip logic lives:** unwrap, glitch reject and calibration run in
  `AxisProc` (generic over a wrapping source); `As5600` only reads the angle and
  supplies modulus 4096 + `max_step`. `As5600.invert` reverses the sensor
  (`4095 - raw`), `AxisProc.invert` the travel. AGC/STATUS are read only while
  streaming.
- **Calibration commands:** `RESET_CALIBRATION(target = AxisProc id)` switches
  that axis to auto-calibration in RAM and restarts it; `SAVE_CALIBRATION`
  writes every measured auto range into the config as stored, validates,
  persists, adopts it without an output jump (like the grip's `s`), replies and
  pushes the config.
- **Migration** (§5.2) is not written back: the MD500 default + `grip`
  calibration is re-derived each boot until a config is stored, and the `grip`
  keys stay (downgrade still works). `CLEAR_CONFIG` erases `ctrl` **and** `grip`,
  so a factory reset doesn't resurrect the old calibration.
- **Storage order:** `ver` is written (only when it differs) before `cfg`, so an
  interrupted save never leaves a `cfg` without a version. A missing/other `ver`
  is safe mode `SCHEMA_MISMATCH`.
- **Safe mode** counts every boot that doesn't reach 10 s (power-on resets the
  sequence; deliberate restarts clear it first); the 4th such boot is safe mode.
  The loop task runs under the task watchdog (5 s, panics) so a hang counts too.
  A stored config that doesn't decode/validate also starts safe mode. In safe
  mode `get_config` returns the stored config if it decodes, so the plugin can
  fix it.
- **CDC TX:** DiyUsb's 0 ms TX timeout plus TinyUSB's 64-byte TX FIFO lets one
  `write()` deliver only ~128 bytes. The controller wraps the CDC port in a
  writer that keeps going while the host drains and gives up after 20 ms
  without progress. (The FFB firmware writes frames the same single-`write()`
  way; worth checking that its larger frames aren't cut.)
- **I2C:** 10 ms transaction timeout (core default 50 ms) to bound a hung bus;
  `internal_pullups = false` disables the core's always-on pull-ups.
- **Tests:** `InputController/[env:native]` (not `ESP32/`): they need the
  controller proto. `test_engine_native` (validation + processing, 21 tests),
  `test_config_native` (codec, MD500, board policy, and the MD500 config on the
  engine against a verbatim model of the old grip loop over 220k random ticks
  with bounces, seam crossings, glitches and read errors: identical buttons and
  axis every tick).
- **Hardware checks left for the end of the plan:** the §13 phase-1 exit
  criterion; Rudder/Throttle in `joy.cpl` (§4); safe-mode entry with a config
  that crashes in `begin()` on a board with a reachable BOOT button (§14);
  1200 baud flash from safe mode.

### 13.2 Phase 2 notes and deviations

- **Element:** `ShiftChainCfg` / `ShiftChainState` in `InputElements`; the
  engine reads every chain once per 4 ms tick, before the AS5600s. The
  inversion, all-zero rule and per-bit debounce are `GripReader::poll()` line
  for line, generalised by `active_low` and `disconnect_on_all_zero`. The
  all-zero test is on the bus bytes *before* inversion (as GripReader), and the
  release still goes through the debounce (3 reads), as on PCB 13.
- **Hal:** `spi_begin(host, sck, miso, cs)`, `spi_end(host)`,
  `spi_read(host, cs, freq, mode, settle_us, out, len)`. The bus sequence (CS
  as a GPIO driven LOW, 5 µs settle, `transfer(0x00)` per byte MSB first, CS
  HIGH) is in `ArduinoHal`, verbatim from GripReader; no MOSI, no hardware CS.
  Static `SPIClass` objects instead of GripReader's `new` (no heap on apply).
  A controller that fails to start reads all zeros = released.
- **`max_shift_chains = 2`:** the S3 has two general-purpose SPI controllers
  (GPSPI2 = FSPI, GPSPI3 = HSPI; SPI0/1 run the in-package flash/PSRAM), and
  nothing else in the InputController uses SPI. Chain *i* owns controller *i*
  (0 = HSPI, the one GripReader uses, so a one-chain config runs on the same
  peripheral; 1 = FSPI). Sharing one bus between chains (common SCK/MISO,
  separate CS) would allow more, but isn't needed and isn't supported: all
  three pins of a chain are exclusive.
- **Validation:** ids in the shared namespace; sck/miso/cs claimed against
  every other element incl. I2C and the board policy; `bytes` 1–4;
  `freq_hz` 0 or 100 kHz–4 MHz (the S3 divider bottoms out near 78 kHz; above
  8× the proven 500 kHz a grip cable is the limit); `spi_mode` 0–3;
  `debounce_polls` 0–50; channel bits < `bytes × 8`. `NOT_SUPPORTED` is no
  longer produced by any element (the code stays in the enum).
- **Debounce time:** the count of reads is GripReader's, the read rate isn't.
  PCB 13 polls the grip from the joystick update at ~100 Hz (every > 10 ms),
  so 3 reads ≈ 33 ms; the InputController reads every 4 ms tick, so 3 reads ≈
  12 ms (less latency, still far above microswitch bounce). If the hardware
  test shows chatter, `debounce_polls = 8` restores the PCB-13 time constant.
- **Live view:** `InputControllerState.shift_chain_bits` (debounced, pressed =
  1) and the new field 12 `shift_chain_raw` (wire levels as clocked in, before
  inversion/disconnect/debounce; 0 = unplugged), both channel-indexed (bit *n* =
  channel *n*). Sent only while streaming; they cost no extra bus traffic.
- **Tests** (`pio test -e native` in `InputController/`): engine — chain
  validation, bit order, Hal calls + teardown, active low/high, 3-read
  debounce, all-zero disconnect, chain channels in a hat and OR-ed buttons;
  config — Warthog validates on the S3-Zero policy and round-trips through the
  codec and a frame, forbidden pins for every chain pin, and the Warthog config
  on the engine against a verbatim model of `GripReader`
  (`test/support/grip_reader_reference.h`) over 120k random ticks with
  presses, bounces, glitches, unplug periods and stuck-high reads, plus 1-, 2-
  and 4-byte chains: identical buttons and debounced bytes every tick.
- **Hardware checks left for the end of the plan:** the §13 phase-2 exit
  criterion (all 24 bits in `joy.cpl`, unplug releases everything); the
  Warthog's VDD level on the S3-Zero (§14); finding the hat bits (§12). There's
  no way to load the Warthog config before phase 3 (plugin) other than
  temporarily making it the first-boot default in a local build.

### 13.3 Phase 3 notes and deviations

- **Files:** `SimHubPlugin/InputControllers/` — `InputControllerManager` (discovery,
  one connection per board, flasher suspension), `InputControllerConnection`
  (protocol link), `InputControllerBackupStore`, `InputControllersControl.xaml`
  (the tab). The C# for the proto is generated by the same `protoc` call as the
  FFB proto (`DiyInputController.cs`, git-ignored like `DiyFfbProtocol.cs`).
- **Scanner:** role `Grip` → `InputController` for PID `0x8230..0x823F`
  (`Index` = PID − 0x8230). For controller ports only, the USB serial and the
  product string come from the composite parent via CfgMgr32
  (`CM_Get_Parent`, `DEVPKEY_Device_BusReportedDeviceDesc`); a parent instance
  id containing `&` is Windows' location-based id, not a serial, and gives
  `null`. Labels use the product string. `FlasherTool list` prints the serial.
  The flasher's "same device after reset" check uses the serial for controllers
  (their PID is configurable). `ResolveGatewayPort` no longer opens a saved COM
  name that now belongs to a controller.
- **Serial tracking:** the manager matches a port to a connection by USB serial,
  else by COM name; once `InputControllerInfo.serial` arrives it is the
  authority (a stale offline twin with the same serial is dropped). Connection
  objects are never removed, only marked offline, so the UI selection, log and
  backup follow a board through an identity change.
- **Discovery cost:** a 1 s timer services connections (keep-alive, idle ping,
  due restarts); every 2 s it scans with WMI only if the registry COM list
  changed, a board is restarting or its port was busy, or 10 s have passed.
- **Restarts:** after `reboot_pending` or `REBOOT` the connection closes its
  port 1 s later (firmware restarts at +250 ms), shows "restarting" and the
  manager reopens it by serial; 30 s without it → offline. A lost link is found
  by a `GET_INFO` every 10 s while idle (a write to a removed device fails),
  which matters when a reboot keeps the COM number.
- **Replies are not tagged** by the firmware: the plugin attributes an
  `ApplyResult` to the last config/save-calibration/clear it sent. After an OK
  without reboot it re-reads info + config, because `set_config` and
  `clear_config` don't push the config.
- **Frame size:** `FrameSerial` takes a per-port frame limit; controller links
  use 8 KB (the gateway keeps 2 KB). A maximal config is ~2.8 KB encoded,
  nanopb's bound 4.9 KB.
- **Streaming:** the tab renews a 1.5 s lease on every 50 ms refresh tick while
  it is visible, "Stream" is ticked and the device is online; the connection
  sends `START_STREAM` at once and every 2 s, `STOP_STREAM` when the lease
  lapses, the tab hides or another board is selected. Default interval (40 ms).
- **Threading:** reader threads only publish immutable protobuf objects,
  version counters, a latest-state slot and a bounded log; writes run on an
  ordered task chain (never on the caller's thread); the tab polls with one
  Input-priority `DispatcherTimer` that runs only while it is visible. No
  `Dispatcher.Invoke` anywhere.
- **Flasher:** `UsbFlashDialog` suspends the gateway **and all** controller
  links for the whole flash (not only the target: the flasher finds the board
  by role, and a ROM/CH343 port can't be tied to a connection). Controllers keep
  working as HID meanwhile.
- **Backups** (`InputControllerBackups` common settings, base64 protobuf per
  serial) record only configs with source `STORED` or `DEFAULT_MIGRATED` and
  not in safe mode, so "Clear config" can't overwrite the backup meant to undo
  it. Restore sends the backup as a normal config (validated by the device).
- **Tab header:** icon only (joystick) with a tooltip; the four text headers
  already fill the 820 px strip and a fifth would wrap it.
- **Hardware checks left for the end of the plan:** the phase-3 exit criterion;
  that Windows uses our MAC serial as the instance id (otherwise matching falls
  back to the COM name until info arrives); stream + keep-alive under a real
  device; flashing a controller while the tab is open.

### 13.4 Phase 4 notes and deviations

- **Files:** `SimHubPlugin/InputControllers/` — `InputElementEditor.xaml` (+ `.xaml.cs`:
  working copy, validation, status, live values; `.Rows.cs`: sections, rows,
  pickers, add defaults), `InputControllerConfigValidator` (client mirror of
  `ie::validate`, no WPF/serial dependencies), `InputControllerTemplates`. The
  editor is one panel ("ELEMENTS") of the existing tab.
- **Working copy:** the editor edits a clone of the device's config. Dirty =
  protobuf value inequality with the config the device last reported, so an
  accepted Apply (the connection re-reads the config) makes it clean without
  extra bookkeeping. A new device config replaces a clean copy; with edits the
  copy is kept and a notice says the device changed (e.g. Save calibration).
  A device rejection is shown in the editor too. Switching to another board asks
  before discarding; leaving the tab with edits shows a reminder with "go back"
  (the edits survive tab switches, not a SimHub restart).
- **Identity moved into the editor:** it is part of the config (§5.1), so the
  phase-3 "Apply identity" button is gone; name/PID are edited in the working
  copy and sent with Apply through the same confirmation, which names an
  identity change. Templates ask whether to take the example's identity.
- **Import JSON loads into the editor** (checked there, sent with Apply) instead
  of sending at once; Export saves the working copy (= the device's config when
  clean, a draft otherwise). Restore backup still sends directly (recovery path).
- **Client validation** mirrors `InputElementsValidate.cpp`: same checks, order,
  field paths and error codes; it collects every issue instead of stopping, and
  its first issue is the firmware's verdict. Board knowledge comes from
  `InputControllerInfo.limits` (allowed pins, counts, PID range, name length);
  until info arrives any GPIO 0–63 passes and Apply is disabled. Known
  differences: an over-long list or a product name over 48 bytes fails to
  *decode* on the device (`DECODE_FAILED`, nanopb limits), the client reports
  `TOO_MANY` / `IDENTITY_INVALID`.
- **Firmware rules worth knowing** (mirrored, not changed):
  - an invalid `deadzone_high` is reported as `deadzone_low` (one check for both;
    the editor highlights both boxes);
  - with a duplicate id the element *later in the search order* (pins, chains,
    AS5600, AxisProcs) is named, not the later one in the file: a chain with an
    AS5600's id names `as5600[0].id`;
  - a present `ChannelRef` with `source = 0` is "not a digital input", an absent
    one is "channel missing"; the editor's "none" is absent;
  - the I2C `bus` range uses the compile-time `kMaxI2cBuses`, the AS5600 check
    too; `limits.max_i2c_buses` reports the same value today.
- **Pickers:** pins list the allowed pins annotated with their user ("GPIO 8 ·
  Pin #1"; red if not usable or used twice); buttons/axes/hats list every slot
  with its writers; sources list elements by id and name, bits the source's
  channels. Values the config holds that aren't valid (imported files) are
  appended and flagged so they can be seen and fixed. Colours show in the open
  dropdown only (the lists are shared, so a row's own pin counts as "used"); a
  wrong selection gets a red field border and an inline error under the row.
- **Edits:** every keystroke updates the model and re-validates (no rebuild, so
  focus stays); text that doesn't parse blocks Apply. Renaming an id updates
  references to it when the box loses focus, if the old id is gone and the new
  one unique. "+ Add" picks a new id and free pins/slots (button map: the next
  unmapped channel → the next free button), so the MD500 is mostly clicks.
  There is no reordering: a chain's list index is its SPI controller, swap by
  removing and re-adding.
- **Live values** next to rows come from the tab's state sample and show only
  while a row equals the device's element at the same index (the state is
  indexed by the running config).
- **Templates:** C# copies of `defaults::md500_collective()` and
  `warthog_grip()` (a C++ nanopb struct and a C# protobuf object can't share a
  source at build time). The scratch harness compiles `DefaultConfig.cpp`
  natively against a stand-in nanopb header and compares both configs field by
  field (identical), and runs the C# validator and the natively compiled
  `InputElementsValidate.cpp` on the 113 cases of the native validation tests
  plus 40,000 random/mutated configs: identical first error and field for all.
- **Exit criterion, replayed on the real control off-screen:** empty config →
  identity → Add I2C bus → 4 × Add pin (GPIO 8–11) → Add AS5600 (id 10) → Add
  axis (id 20) → 4 × Add button map → Add threshold equals
  `InputControllerTemplates.Md500Collective()` with no issues.
- **Hardware / visual checks left for the end of the plan:** the editor in
  SimHub's theme (combo colours, the plain `+ Add`/`✕` buttons, row wrapping in
  the 810 px tab); Apply → accept → clean round trip and a rejection on a real
  board; live values next to rows; the tab-leave reminder.

### 13.5 Fix: host detection by DTR only (firmware 0.2.5, 2026-12-18)

- **Bug (hardware-proven):** up to 0.2.4 the send gate and the Info-on-open edge
  used `(bool)DiyUsb::cdc()`. In core 3.3.12 that is USBCDC's own `connected`
  flag, set only when DTR **and** RTS are high; `write()` itself only needs DTR
  (`tud_cdc_n_connected`). The plugin raises DTR only (`AsyncSerial.cs`), so
  with RTS low the grip never answered (probe: DTR=1/RTS=0 → 0 bytes, RTS=1 →
  Info). Symptom: HID live, tab stuck at "connecting" until a replug.
- **Firmware 0.2.5:** `DiyUsb::host_connected()` (DTR only) for the send gate
  and the connect edge. Info is sent on the DTR edge and repeated 250 ms, 1 s
  and 2.5 s later until the host sends any valid frame: a frame sent right on
  the edge can be purged by the host's open.
- **Plugin:** InputController ports open with RTS raised too, so ≤ 0.2.4 grips
  work without reflashing (safe: their reboot trigger is off via
  `enableReboot(false)`; FFB ports stay DTR-only). Safety net: no Info 3 s after
  open → GET_INFO again; 6 s → "No answer from controller, reopening COMx",
  reopens backed off 2 → 30 s.

### 13.6 Phase 5 replaced: InputController on the HOTAS DevKitC (firmware 0.2.6, 2026-12-19)

- **Decision (user, 2026-12-19):** the Warthog grip was read by "gateway 2", a
  bare ESP32-S3-DevKitC-1 with only the grip's SPI wired (old FFB env
  `esp32s3usbotg-ck-at`, removed in 0d2deaef; `303B:8212`), not by PCB 13.
  Instead of linking `InputElements` into the FFB gateway (phase 5), that
  board runs the InputController. Nothing in the FFB firmware or its proto
  changes. The FFB firmware's `HAS_GRIP_SPI` / `GripReader` and the
  grip-button block in `CommManager::update_joystick_state` stay for now and
  can be removed later.
- **Env `input-controller-s3-devkitc`:** `board = esp32-s3-devkitc-1` (N8
  profile: 8 MB QIO, `default_8MB.csv`, the same layout the old env had),
  240 MHz, project variant `variants/s3_devkitc` (stock `esp32s3` with
  `USB_VID/PID` guarded), the same USB flags as the S3-Zero
  (`ARDUINO_USB_MODE=0`, `CDC_ON_BOOT=0`, composite via DiyUsb), default
  identity `DIY-FFB-HOTAS-Warthog` / `0x8231`, `.ffbota` board
  `DIY-FFB-InputController-S3-DevKitC`, not published. Shared settings moved
  to a `[controller]` section both envs extend; `input-controller-s3-zero`
  stays the default env and builds as before.
- **Board selection:** `include/Board.h` now has one namespace per board
  (`board::s3_zero`, `board::s3_devkitc`): name, allowed pins, built-in config.
  `-DINPUT_CONTROLLER_BOARD_S3_DEVKITC` picks the active one; without it (and
  in the native tests) it is the S3-Zero. Main uses
  `defaults::board_default()` / `board_default_identity()` for first boot,
  *clear config* and safe mode. The `grip` calibration migration only runs
  where the default is the MD500 (`board_default_migrates_grip()`).
- **DevKitC pin policy:** allowed 1, 2, 4–18, 21, 39–42, 47. Refused besides
  USB 19/20 and strapping 0/3/45/46: flash 26–32, **33–37** (octal PSRAM on
  the R8 modules; the board can't tell which module it has), the RGB LED on
  **both** 48 (DevKitC-1 v1.0, the stock variant's `PIN_RGB_LED`) and 38
  (v1.1), and UART0 43/44 (the on-board USB-UART bridge drives RX).
- **Plugin:** the USB Flash dialog takes any `DIY-FFB-InputController-*`
  board name (plus the legacy `DIY-FFB-Grip-S3-Zero`) as controller firmware.
  Flashing it onto a gateway port asks for confirmation with a text about
  converting the board, and never runs the "then update the axes" step.
  Template *Warthog (DevKitC)* in the element editor.
- **Version:** both envs share `InputController/version`; the shared
  `versioning_pre.py` bumps on a build that follows a successful one, so the
  second env of a back-to-back pair gets the next patch unless `version` is
  touched in between (README).
- **Tests:** native — the DevKitC allow list exactly, every forbidden pin on
  each chain pin, the HOTAS default on the DevKitC policy (wiring, 8 polls,
  24 maps, identity = safe-mode identity, codec round trip), board defaults
  per board. Scratch C# harness: the JSON file parses with the plugin's
  `JsonParser.Default`, equals the template, and passes
  `InputControllerConfigValidator` on the DevKitC's allowed pins.
- **Hardware checks left:** flash gateway 2 from the plugin (gateway → controller
  conversion), all 24 bits in `joy.cpl` at the new numbers, unplug releases
  everything, the hat bits (§12).

### 13.7 Live-view gaps fixed; diagnostics; per-board flash check (firmware 0.2.8, 2026-12-19)

- **Symptom (hardware, HOTAS DevKitC on 0.2.6):** the live view froze for 2–5 s
  every few seconds (buttons stuck "pressed", uptime halted), HID unaffected.
  Plugin link counters showed **no frames and no CRC errors** during the gaps:
  the controller had stopped streaming.
- **Cause:** `loop()` took `now = millis()` at its top, then `frame_link.poll()`
  handled a `START_STREAM` keep-alive that stamped `stream_keepalive_ms =
  millis()`. When the millisecond ticked over in between, `now - stamp` wrapped
  to 4294967295 > 5000 and **the keep-alive itself stopped the stream** until
  the next one 2–3 s later. Proven by the 0.2.7 diagnostic log
  ("stream stopped: no keep-alive for 4294967295 ms"). Fix in 0.2.8: the age is
  computed from a fresh `millis()` after the poll.
- **Kept diagnostics** (low volume; they found this bug):
  - firmware log lines: stream started (with the previous keep-alive's age),
    stream stopped (by host / keep-alive timeout), USB TX frames cut / not sent;
  - plugin: "no data for X s" in the live status, a per-gap log line with the
    port's link counters (frames ok, CRC/decode, oversize, dropped), "UI stalled",
    "keep-alive late", "device scan took X ms"; the log wraps and has **Copy log**.
- **Robustness changes made while hunting** (not the cause, kept): the device
  scan runs on its own task so keep-alives never wait for WMI; the stream lease
  is 6 s (was 1.5 s) so UI hiccups can't stop the stream.
- **Plugin layout:** element rows dock the remove button right (no wrapping onto
  its own line); the `bit` picker is 72 px.
- **USB Flash dialog:** controller firmware is now checked per board: the board
  name the running controller reports (`InputControllerInfo.board`) must match
  the package's (`DIY-FFB-Grip-S3-Zero` ≡ `…-InputController-S3-Zero`); a
  mismatch asks for confirmation, an unknown board is noted in the flash log.
  A ROM-level flash-size check (4 MB S3-Zero vs 8 MB DevKitC) is not done.
- **Lesson:** never compare a loop-start timestamp against one taken later in the
  same iteration with unsigned subtraction.

## 14. Risks / notes

- **Bricking by config:** covered by §6. Test the safe-mode path explicitly
  (inject a config that crashes in `begin()`) **on a board with a reachable BOOT
  button** before trusting it inside a grip.
- **Lost bindings** on identity change (§5.1) and on the move from today's grip
  firmware. The descriptor changes from 5 buttons/1 axis to 128/2/8, so Windows
  and games re-read it. Expect to rebind the MD500 grip once in phase 1.
- **Changing the HID descriptor under the same PID:** Windows may keep stale
  per-VID/PID data (name and calibration). If `joy.cpl` misbehaves after phase 1,
  uninstall the device with its hidden children, or temporarily use a fresh PID
  for a clean read.
- **I2C without external pull-ups** stays at 100 kHz by default. Two AS5600s
  per tick at 100 kHz is ~0.6 ms, still well inside the 4 ms tick.
- **Shift-register electrical level:** the Warthog chain works directly on PCB 13
  at 3.3 V GPIO. Check the S3-Zero wiring gives the grip the same supply voltage
  before connecting it.
