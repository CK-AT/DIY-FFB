# ESP32 Firmware Architecture

## Overview

The ESP32 firmware is a PlatformIO/Arduino project that implements a **force-feedback controller** for DIY sim racing peripherals. It supports multiple device types including pedals (brake, throttle, clutch), flight controls, and gear shifters.

The architecture follows a **physics-based force feedback model** where a virtual mass-spring-damper simulation determines motor position based on user input force (from a load cell).

## Directory Structure

```
ESP32/
├── src/                    # Source files
│   ├── Main.cpp           # Entry point, setup/loop, physics task
│   ├── Physics.cpp        # Physics simulation elements
│   ├── ConfigManager.cpp  # Configuration storage/loading
│   ├── CommManager.cpp    # Serial/CAN communication
│   ├── A6Servo.cpp        # A6-series servo motor driver
│   ├── LoadCell.cpp       # ADS1256 load cell ADC
│   └── *Function.cpp      # Device-specific functions
├── include/               # Header files
├── proto/                 # Protocol buffer definitions (via ../proto/)
├── platformio.ini         # Build configurations
└── test/                  # Unit tests (native platform)
```

## Core Concepts

### 1. Physics Simulation (`Physics.h/cpp`)

The firmware simulates a **virtual mass** that the user pushes against. This creates realistic force feedback.

```
                     ┌─────────────────┐
  User Force ──────► │   Sim Engine    │ ──────► Motor Position
  (Load Cell)        │ (mass-spring-   │         (Servo)
                     │  damper)        │
                     └─────────────────┘
```

**Key Classes:**

| Class | Description |
|-------|-------------|
| `Sim` | Main simulation engine - manages mass, position limits, integrates forces |
| `SimElement` | Base class for force contributions |
| `CompoundElement` | Container for multiple `SimElement`s |
| `Spring` | Linear spring: `F = -k * (x - offset)` |
| `Damper` | Velocity-dependent damping: accumulates `k_damp` |
| `Friction` | Static/kinetic friction model |
| `ForceMap` | Position-dependent force lookup table |
| `DampingMap` | Position-dependent damping lookup table |
| `Cam` | Sinusoidal detent effect |
| `Buffet` | Band-limited noise for flight stick buffet |

**Simulation Update (`Sim::update`):**
1. Calculate velocity from position delta
2. Collect forces from all `SimElement`s via `SimAccumulators`
3. Apply damping (velocity-proportional, clamped for stability)
4. Apply friction (static stiction, kinetic sliding)
5. Integrate acceleration → velocity → position (Verlet-like)
6. Clamp position to limits

### 2. Function Types (`IFunction.h`)

Each device type has a corresponding "Function" that configures the physics simulation:

| Function | Description |
|----------|-------------|
| `AutomotivePedalFunction` | Brake/throttle/clutch with force curve, ABS, damping |
| `FlightPedalsFunction` | Centered flight rudder pedals |
| `FlightStickFunction` | Pitch/roll/collective axes |
| `ShifterFunction` | H-pattern/sequential shifter with gate constraints |

Functions inherit from `IFunction` (which extends `CompoundElement`) and provide:
- Position limits (`get_x_contact_point_min/max`)
- FFB action handlers (game telemetry effects)
- Configuration updates from protobuf messages

### 3. Configuration System (`ConfigManager.h`)

**Two-layer configuration:**

1. **AxisConfig** - Hardware-specific:
   - Kinematics (pedal geometry, linkage)
   - Motor settings (steps/mm, direction)
   - Load cell calibration
   - Kalman filter parameters
   - Oscillation guard tuning

2. **FunctionConfig** - Function-specific:
   - Force curves and damping
   - Position limits
   - Effect configurations (ABS, vibration, etc.)
   - Controller output mapping

Configurations are stored in ESP32 flash (`Preferences`) and communicated via protobuf.

### 4. Communication (`CommManager.h`)

**Multi-channel architecture supporting:**

- **Serial** - USB communication with SimHub plugin (host)
- **CAN Bus** - Inter-axis communication for multi-axis setups
- **ESP-NOW** - Wireless (legacy, being phased out)

**Roles:**
- **Axis** - A single force-feedback axis (pedal, stick, shifter axis)
- **Gateway** - Aggregates multiple axes, provides USB/HID output

**Protocol:** Nanopb-encoded protobuf messages (see `proto/diy_ffb_protocol.proto`)

### 5. Motor Control (`Servo.h`, `A6Servo.h`)

Supports A6-series industrial servo drives via:
- **Step/Direction** pulses (FastNonAccelStepper library)
- **Modbus RTU** for configuration and status

Key features:
- Sensorless homing (torque-limited)
- Torque limiting for safety
- Position tracking

## Task Architecture

```
┌─────────────────────────────────────────────────────────┐
│                    Core 0 (Arduino)                      │
│  ┌─────────────┐  ┌─────────────┐  ┌─────────────┐     │
│  │   loop()    │  │  CommMgr    │  │   Servo     │     │
│  │  (1Hz LED)  │  │  periodic   │  │  periodic   │     │
│  └─────────────┘  └─────────────┘  └─────────────┘     │
└─────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────┐
│                    Core 1 (Physics)                      │
│  ┌─────────────────────────────────────────────────┐   │
│  │              physics_task_func                   │   │
│  │  ISR-triggered @ 1kHz (ADC ready)               │   │
│  │  ┌─────────────────────────────────────────┐    │   │
│  │  │ 1. Read load cell (ADS1256)             │    │   │
│  │  │ 2. Kalman filter                        │    │   │
│  │  │ 3. Static balance correction            │    │   │
│  │  │ 4. CAN message processing               │    │   │
│  │  │ 5. Physics simulation (Sim::update)     │    │   │
│  │  │ 6. Send motor command (servo->move_to)  │    │   │
│  │  │ 7. Broadcast force/position via CAN     │    │   │
│  │  └─────────────────────────────────────────┘    │   │
│  └─────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────┘
```

## PCB Versions

The firmware supports multiple hardware revisions via `PCB_VERSION` define:

| Version | Description |
|---------|-------------|
| 3 | Dev PCB for regular ESP32 |
| 6 | ESP32-S3 with USB HID |
| 7 | Gilphilbert PCBA |
| 12 | CK-AT prototype (ESP32-S3, A6 servo) |
| **13** | CK-AT HW V1.0 (current default) |

## Build Environments

Default: `a6-ffb-v10-ck-at` (ESP32-S3 with A6 servo, 8MB flash)

Key environments:
- `native` - For unit testing on host machine
- `a6-ffb-v10-ck-at` - Production A6-series pedal controller

## Protocol Overview

Messages are defined in `proto/diy_ffb_protocol.proto`:

| Message | Direction | Purpose |
|---------|-----------|---------|
| `AxisConfig` | Host→Axis | Hardware configuration |
| `FunctionConfig` | Host→Axis | Function parameters |
| `FFBAction` | Host→Axis | Game telemetry (ABS, G-force, etc.) |
| `AxisState` | Axis→Host | Position/force feedback |
| `GatewayState` | Gateway→Host | Multi-axis presence |
| `AxisAction` | Host→Axis | Commands (restart, homing, etc.) |

## Firmware Updates

Gateway and axes run the same PCB 13 image. The role comes from the stored
axis ID at runtime, so the image a gateway runs is exactly the image its axes
need. There are three ways to install firmware. All are started from the
plugin's OTA tab.

| Path | Use it for | How |
|---|---|---|
| **USB flash** ([Plan 29](../docs/plans/29_usb_port_detection_and_flasher.md)) | the gateway; any single board; recovering a board that won't boot | *USB Flash...*: the plugin's own C# ROM flasher writes a `.ffbota` (published release or local file) over the board's USB port. No WiFi needed |
| **Gateway AP distribution** ([Plan 31](../docs/plans/31_gateway_ota_distribution.md)), **the default for the axes** | every axis, after the gateway was flashed | the gateway opens a short-lived access point and serves its own running image. *Update axes from gateway*, or automatically after a gateway USB flash (*Then update the axes from the gateway* in the USB Flash dialog, on by default). Needs a gateway on 0.4.8+; the axes can run any 0.4.x |
| **Household-WiFi OTA**, the fallback | a gateway too old to serve (< 0.4.8), or a board without USB access | each board joins the household network and pulls `update_info.json` + `firmware.bin` from GitHub or from the plugin's local `.ffbota` server. *Other update methods* → *Begin OTA Update* |

**Recommended flow:** USB-flash the gateway, then update the axes from it. The
household path was unreliable at the rig (household APs at −63 to −80 dBm);
the gateway is 1–2 m from the axes. The axes need no special firmware: the
gateway relays the ordinary `StartOtaUpdate` that every 0.4.x axis already
handles, pointed at its own AP.

### OTA self-test and rollback (0.4.6+)

Code: `OtaSelfTest.h` (pure decision), `OtaRollback.cpp`,
`CommManager::update_ota_self_test()` (every 250 ms on `CommManagerTask`).

- `verifyRollbackLater()` returns `true`, so an image installed by OTA boots
  `PENDING_VERIFY`. The Arduino core no longer marks it valid before `setup()`.
- It is marked valid once uptime ≥ 10 s, `setup()` is done, the role is known,
  no OTA is running, and
  - **axis:** the physics loop has run ≥ 10 s with a heartbeat < 1 s old, CAN
    is online and the gateway's pings are seen;
  - **gateway:** the USB host has the port open (DTR), or an axis is online on
    CAN.
- **Bench fallback:** without the bus/host condition, valid at uptime ≥ 120 s,
  so a board on the bench doesn't roll back at its next power cycle.
- **Any reset before confirmation rolls back** (panic, WDT, brown-out, power
  cycle, `ESP.restart()`). The bootloader marks the pending entry `ABORTED` and
  boots the previous slot. There is no second attempt.
- USB-flashed images have no otadata entry (`UNDEFINED`) and are not affected.
- While its own image is still pending, a board refuses OTA, because the
  passive slot holds the only known-good image. A gateway also refuses to serve
  an unconfirmed image (`image_unconfirmed`).
- `DeviceInfo.rolled_back` comes from otadata (the last invalid slot is not
  the running one). It is **persistent**: it means "the most recent OTA install
  was rejected" until the next OTA install.

### Gateway AP session (0.4.7+)

Code: `OtaApSession` (SoftAP, queue, relay, status), `OtaApServer` (image +
HTTP), `OtaApLogic.h`, `OtaHttp.h`, `OtaImage.h` (pure, native tests).

- **Trigger:** only the plugin, with `StartOtaUpdate{target =
  OTA_TARGET_AXES_FROM_GATEWAY, target_axis_id = k}`. `AXIS_UNDEFINED` stops
  the session. The gateway never starts one by itself (axes stop FFB and
  reboot). The UART0 `ota-ap` debug command was removed in 0.4.11.
- **Image:** the running app partition, length from `esp_image_verify` and
  checked against the own header walk, served from an `esp_partition_mmap`.
  The MD5 is computed once per uptime.
- **AP:** SSID `DIY-FFB-OTA-<gw id>-<4 hex>` (not hidden). WPA2 with a random
  16-character key per session, never stored, logged or sent to the PC; it
  only travels to the axes over ISO-TP. The channel comes from a ~1.6 s scan
  (120 ms per channel): the least occupied of 1/6/11, counting APs within ±4
  channels, with 6 on a tie or a failed scan. TX power is 8.5 dBm. Max
  stations are max(6, queued axes), capped at 8.
- **HTTP:** its own lwIP server on port 80 with `/a/<k>/update_info.json` and
  `/a/<k>/firmware.bin`. Responses are HTTP/1.0 with `Content-Length`, because
  `ESP32OTAPull` can't read chunked bodies. 4 + 1 worker tasks on core 1.
- **Batch:** by default 2 axes in flight (plugin setting 1–4, sent as
  `StartOtaUpdate.parallel_axes`). Relays are staggered by 5 s
  (`OtaAp::k_stagger_ms`), so the axes reboot and re-home at different times.
- **Offline axis:** an axis that is off CAN when its turn comes is waited for
  up to 30 s (`k_online_wait_ms`) while the others go ahead. After that it
  fails as `offline`.
- **Timeouts per axis:** join 30 s, declined 25 s, stall 15 s, confirm 60 s.
  **The session ends** after 60 s idle, at the 10 min hard cap, when the USB
  host goes away (once it was seen), on a host stop, or if it is not up within
  10 s.
- **Retries are the plugin's** (`GatewayOtaCoordinator`). The gateway never
  retries. The plugin retries every failure twice, then gives each failed axis
  a final round. It also restarts a lost session (≤ 3 per run) and waits up to
  60 s for a gateway that dropped off USB. Only an expected `declined` and a
  second `rolled_back` are final.
- **Progress:** `OtaSessionStatus` records to the host, ≤ 4 Hz.
- **FFB:** while a session runs, the gateway drops `FFBAction` to the axes
  and the plugin stops sending FFB. The axis suspends its physics task and,
  from 0.4.12, switches the servo **torque off** (`servo->disable()`) for the
  whole OTA, so the control is free and draws no holding current. If OTA ends
  without a reboot (failed/declined/aborted), it re-enables the drive and
  re-homes, since the control may have been moved by hand. Axes on 0.4.11 and
  older hold their position energized until the reboot.

### USB host detection (0.4.10+)

The gateway decides "a host has the port open" with
`DiyUsb::host_connected()`, which is `tud_cdc_n_connected()`, i.e. **DTR
only**. The Arduino core's `(bool)USBCDC` needs DTR **and** RTS. The plugin
(.NET `SerialPort`) never raises RTS, so up to 0.4.9 the gateway never saw the
plugin as a host. The self-test fell back to the 120 s rule, the AP session's
`usb_host_gone` stop could not fire, and DeviceInfo was not re-sent on a port
open. Users of the check: the DeviceInfo re-send, the gateway self-test, and
the AP session's host-gone stop.

### DeviceInfo

Besides `fw_version`, `build_timestamp`, `git_hash`, `board` and
`device_uid`:

| Field | Meaning |
|---|---|
| `reset_reason` | `esp_reset_reason()` as text (`POWERON`, `PANIC`, `TASK_WDT`, `BROWNOUT`, `USB`, …) |
| `uptime_s` | seconds since boot. Together with `reset_reason`, it tells a real reboot from a USB-only reconnect |
| `capabilities` | bitmask: `SERVES_OTA_AP` = 1, `OTA_SELF_TEST` = 2, `OTA_AP_PARALLEL` = 4. A gateway sends 7, an axis 2, firmware before 0.4.6 sends 0 |
| `rolled_back` | the most recent OTA install was rolled back (persistent, see above) |

**When it is sent:**

- An axis sends it once after boot over ISO-TP, and the gateway relays it to
  the host.
- The gateway sends its own on every DTR rising edge. It repeats it 250 ms,
  1 s and 2.5 s after the edge, until the first valid frame from the host
  arrives. The host's `Open()` may discard the first frame (.NET and pyserial
  clear their RX buffer around it).
- Any board also answers a `DeviceInfoRequest`.

## Key Algorithms

### Force Curve (Automotive Pedal)

Spline-based force mapping with:
- 6 configurable control points (0%, 20%, 40%, 60%, 80%, 100% travel)
- Cubic spline interpolation for smooth force transitions
- Direction flag (subtractive for brake pedal feel)

### Oscillation Guard

Detects and suppresses mechanical oscillations:
1. Track zero-crossings of velocity
2. Measure half-period timing
3. If frequency and amplitude exceed thresholds → engage damping
4. Smooth ramp-in/hold/ramp-out to avoid jerks

### Static Balance Compensation

Compensates for gravity-induced force offset across travel:
1. Calibration: sweep position, record force offset
2. Fit polynomial to offset curve
3. Runtime: subtract polynomial(x) from measured force

### Shifter Gate Logic

H-pattern shifter with:
- Corridor segments (lanes) with centering springs
- Detent wells at gear positions
- Lane hysteresis to prevent jitter at intersections
- Dynamic soft limits based on current position
