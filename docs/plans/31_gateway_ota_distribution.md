# Plan 31 — Gateway OTA distribution: USB-flash the gateway, it serves the axes as an access point

Rethink the firmware update path:

1. The plugin flashes the **gateway** over USB with the existing USB Flash
   dialog ([Plan 29](29_usb_port_detection_and_flasher.md)).
2. The gateway opens a short-lived **WiFi access point** with an HTTP server
   that serves **its own running image**. Over CAN it sends each axis the
   existing `StartOtaUpdate` message, pointing at itself. The axes download
   from the gateway, 1–2 m away, instead of from the household network and
   GitHub.

Gateway and axes run the same PCB 13 image. The role is runtime config
([CommManager.cpp:714-731](../../ESP32/src/CommManager.cpp#L714): `_is_gateway =
!_is_axis` from the stored axis ID), and there is one env
([platformio.ini:77](../../ESP32/platformio.ini#L77)). `HAS_GRIP_SPI` is
compiled into every PCB 13 build ([Main.h:113](../../ESP32/include/Main.h#L113)).
So the gateway's running app partition is exactly the image the axes need.

**The axes need no new firmware.** Every 0.4.x axis already handles this
message and pulls over plain HTTP (§4). Only the gateway and the plugin change.

**Related:**
- [Plan 29](29_usb_port_detection_and_flasher.md): USB flasher, `.ffbota`, gateway yield (`SuspendGateway()`).
- [Plan 30 §10.1](30_input_controller.md): nanopb static-union size concern for `Message`.

**Decisions (2026-12-18, user took the recommendations):**
- new firmware turns servo torque **off** during OTA (§6.1); 0.4.x keeps holding;
- auto-start after a gateway USB flash **on by default**, gated by the confirmation dialog (§2.1);
- v1 updates axes **one at a time**; parallel stays optional until phase 3 shows the gateway's supply copes;
- AP TX power starts at **8.5 dBm**, raised only if the RSSI axes log on join says so;
- same-version reinstall only via **`force`**;
- if `reset_reason` shows BROWNOUT, the fix is hardware (supply / bulk capacitance).

---

## 1. Why

- **WiFi OTA from the household network is unreliable at the rig.** A scan on
  the gateway with an antenna fitted saw the user's APs (`INetDist`/`Guest1`)
  at −63 to −80 dBm. That is marginal, and at the rig itself the axes don't
  connect reliably. 0.4.3–0.4.5 added diagnostics (strongest-AP join, scan log,
  disconnect reasons, [CommManager.cpp:223-300](../../ESP32/src/CommManager.cpp#L223)).
  They showed the cause is RSSI, not software.
- **The gateway is 1–2 m from the axes,** and every axis has an antenna.
  Expect about −30 to −50 dBm, which is 25–35 dB better than today.
- **One-version guarantee.** The gateway serves what it runs, so after a
  session every confirmed axis runs the gateway's image. The plugin checks this
  with DeviceInfo.
- **Offline.** No GitHub, no household SSID/password, no `LocalOtaServer` and
  no URL ACL on the PC.
- **No bootstrap.** Existing axes understand the message as they are (§4). A
  CAN transport would first need every axis updated by some other means, which
  in this rig means USB, axis by axis.

### 1.1 Transport decision

| | **Gateway AP + HTTP (chosen)** | CAN block transfer |
|---|---|---|
| Axis firmware | **unchanged** (0.4.x works) | new receiver: one USB/WiFi update per axis first |
| New code | gateway: AP, small HTTP server, session logic; plugin: mode + progress | protocol, sender, receiver, native tests on both ends |
| Medium | RF, but over 1–2 m with antennas on every axis | wired, deterministic |
| Time, 4 axes | ~2–2.5 min sequential, ~45 s parallel (§8) | ~40–45 s |
| Risk | gateway power during TX peaks (§6.2); RF in the rig | flash writes blind the CAN RX (TWAI ISR not in IRAM) |

**Decision: AP.** It reuses a path that already works end to end, and it
needs no rollout to the axes. CAN stays as the documented fallback (§10) if RF
proves unusable inside the rig.

## 2. End-to-end flow

```
Plugin                       Gateway (new image)                        Axis k (0.4.x)
  │ USB flash (Plan 29) ───►  reboot, USB re-enumerates
  │ ◄── DeviceInfo (gw + axes, relayed)
  │ compare versions; confirm dialog
  │ StartOtaUpdate{target=AXES_FROM_GATEWAY, axis k} ─►
  │                           start session: verify own image, MD5,
  │                           channel pick, SoftAP + HTTP up
  │ ◄── OtaSessionStatus AP_UP
  │                           StartOtaUpdate{AXES_ONLY, axis k,
  │                             wifi=AP creds, url=http://192.168.4.1/a/k/update_info.json} ─► (ISO-TP)
  │                                                       OTA_PREPARE_WIFI → scan → join AP
  │                           GET /a/k/update_info.json  ◄─ OTA_CHECK
  │                           GET /a/k/update_info.json  ◄─ OTA_UPDATE
  │                           GET /a/k/firmware.bin      ◄─ download, MD5, Update.end, restart
  │ ◄── OtaSessionStatus DOWNLOADING n/N … DOWNLOAD_DONE
  │                                                       boots new image, CAN online
  │ ◄── DeviceInfo(axis k, new fw_version) (relayed)
  │ next axis … / done ──────► stop session → AP + HTTP down
```

### 2.1 Trigger

The update starts only on a plugin request:

1. **Automatically after a gateway USB flash**, when the USB Flash dialog's new
   checkbox *"Then update the axes from the gateway"* is ticked. It is on by
   default when the flashed port's role is `Gateway`. Before starting, a
   confirmation dialog states the effect (§6.1).
2. **On a button** "Update axes from gateway" in the OTA area. It is
   highlighted when any axis's `DeviceInfo.fw_version` differs from the
   gateway's.

The gateway never starts a session by itself at boot. Axes stop FFB and reboot,
which must not happen with someone in the rig (for example after a brown-out
reboot of the gateway), and a developer may run a deliberately different
gateway.

### 2.2 Per-axis sequence, timeouts and end condition

v1 updates **one axis at a time**. It reuses `OtaUpdateCoordinator`'s
sequential loop with retry
([OtaUpdateCoordinator.cs:91-153](../../SimHubPlugin/OtaUpdateCoordinator.cs#L91)).
This keeps the gateway's peak load and the diagnosis simple. Parallel serving
is phase 4 (§9).

| Step | Timeout | On timeout |
|---|---|---|
| Gateway session start (verify + MD5 + scan + AP up) | 10 s | `FAILED(ap_start)`; no axis was touched |
| Axis joins the AP (first HTTP request seen) | 30 s after the request was relayed. The axis itself gives up after its 20 s WiFi timeout ([CommManager.cpp:22, 294-298](../../ESP32/src/CommManager.cpp#L294)) | axis `FAILED(no_join)`; the axis is already back in `OTA_IDLE` |
| Download progress | no bytes for 15 s. The axis aborts after 10 s ([ESP32OTAPull.h:197-201](../../ESP32/include/ESP32OTAPull.h#L197)) | `FAILED(stalled)` |
| Axis back on the expected version | 90 s from the request (plugin side; today's `RetryTimeout` is 45 s, [OtaUpdateCoordinator.cs:18](../../SimHubPlugin/OtaUpdateCoordinator.cs#L18), which is too tight) | coordinator retry (`RetryCount` = 1), then FAILED |

**End condition:** every requested axis is CONFIRMED (its DeviceInfo
`fw_version` equals the gateway's), UP_TO_DATE, or FAILED after retries. The
plugin then sends a session stop. The gateway also stops the AP by itself after
60 s without a request or client, after a 10 min hard cap, or when the USB host
disconnects.

## 3. Gateway side

### 3.1 Session request
`case Message_start_ota_update_tag`
([CommManager.cpp:599-629](../../ESP32/src/CommManager.cpp#L599)) gains a
branch for the new target `OTA_TARGET_AXES_FROM_GATEWAY` (§7.1), handled on the
gateway only. It never enters `_ota_state` and never starts the gateway's own
STA download. The existing gateway STA OTA (household network) stays as it is.
A request while that STA OTA runs is refused as `BUSY`, because the radio can't
be a STA on the household channel and an AP at the same time without
constraining the channel.

### 3.2 The image
- **Which:** `esp_ota_get_running_partition()`.
- **How long:** `esp_image_verify(ESP_IMAGE_VERIFY_SILENT, …)` → `image_len`
  (segments + padding + checksum + appended SHA-256). For 0.4.5 this must equal
  `firmware_a6-ffb-v10-ck-at.bin`, 1,261,552 B. Phase 1 checks that the MD5
  matches `OTA/update_info.json` (`d7c7b0c7…`). Never serve the whole
  3.19 MB slot.
- **Read:** `esp_partition_mmap()` of the image range (20 × 64 KB MMU pages),
  `send()` straight from the mapped pointer in ~1.4 KB slices. Reads through
  the cache never disable it, so the USB stack and the CAN RX ISR (not
  IRAM-safe, see §10) keep running. `esp_partition_read()` would disable the
  cache on every call.
- **MD5:** `ESP32OTAPull` passes the JSON's MD5 to `Update.setMD5()`, which
  checks it over the bytes written
  ([ESP32OTAPull.h:144-152, 208-221](../../ESP32/include/ESP32OTAPull.h#L144)).
  So it must be the MD5 of exactly the served bytes. Compute it once per
  gateway uptime with mbedTLS MD5 over the mmap (~0.1 s for 1.26 MB) and cache
  it.
- **Version:** `VERSION`
  ([CommManager.cpp:410](../../ESP32/src/CommManager.cpp#L410) uses the same
  macro for DeviceInfo). **Board:** `CONTROL_BOARD` = `"CK-AT_A6_V1.0"`
  ([Version_Board.h:40](../../ESP32/include/Version_Board.h#L40)).

### 3.3 SoftAP
| Setting | Decision | Why |
|---|---|---|
| Mode | `WIFI_AP` only, for the session's lifetime | gateway has no STA work during a session |
| SSID | `DIY-FFB-OTA-<gw id>-<4 hex random>`, **not hidden** | the axis's diagnostic scan logs "SSID not seen in scan" or the AP's channel/RSSI ([CommManager.cpp:256-268](../../ESP32/src/CommManager.cpp#L256)); hiding the SSID would lose that and gains nothing for a 1-min AP |
| Password | WPA2-PSK, 16 random chars from `esp_random()`, new per session | generated on the gateway, never stored, never sent to the PC; only travels over CAN/ISO-TP to the axes. Fits the 64-char `WifiInfo.password` limit ([diy_ffb_protocol.options:85](../../proto/diy_ffb_protocol.options#L85)) |
| Channel | quick STA scan (~2 s) at session start; pick the least-occupied of 1/6/11; fallback 6 | free; the user's APs sit on 1 and 11 today. The axes join with `WIFI_ALL_CHANNEL_SCAN` ([CommManager.cpp:430](../../ESP32/src/CommManager.cpp#L430)), so any channel works |
| Max connections | number of axes in the request, default 4, cap 8 (setting) | sequential v1 needs 1, but a stale axis from a retry must not lock out the next |
| TX power | **8.5 dBm** (`WIFI_POWER_8_5dBm`), setting | at 1–2 m that still gives about −45…−65 dBm at the axis, cuts the gateway's TX current peaks (§6.2) and RF in the rig |
| IP | default `192.168.4.1`, DHCP from the SoftAP | the axis uses whatever is in the URL |

AP, USB and CAN run concurrently. The WiFi/lwIP tasks run on core 0 next to
`CommManagerTask` and `SerialManagerTask`. The gateway runs no physics task
([CommManager.cpp:124-130](../../ESP32/src/CommManager.cpp#L124)), so there is
headroom. The server's own task goes on core 1.

### 3.4 HTTP server: a minimal one of our own, on lwIP sockets

`ESP32OTAPull` constrains the server:
- It requests with `useHTTP10(true)` and needs **`Content-Length`**: it reads
  `totalLength = http.getSize()` and loops `while (connected && offset <
  totalLength)` ([ESP32OTAPull.h:127, 136, 165](../../ESP32/include/ESP32OTAPull.h#L127)).
  A chunked response gives `getSize() == -1`. The loop then never runs, and the
  result is `WRITE_ERROR` ([:206, 227-231](../../ESP32/include/ESP32OTAPull.h#L206)).
- It fetches the JSON **twice**: `OTA_CHECK` with `DONT_DO_UPDATE`, then
  `OTA_UPDATE` ([CommManager.cpp:304, 335](../../ESP32/src/CommManager.cpp#L304)).

| Option | Verdict |
|---|---|
| `esp_http_server` | Streaming a 1.26 MB body means `httpd_resp_send_chunk()`, which forces `Transfer-Encoding: chunked`. A custom header path needs raw `httpd_send()`. All handlers run in one server task, so there is no parallel download without the async-handler API. Possible, but the wrong default |
| Arduino `WebServer` | Supports `setContentLength()` + `sendContent()`, but its synchronous `handleClient()` serves one client at a time and needs its own task |
| **Own server (chosen)** | Two fixed routes, `GET` only, HTTP/1.0 response with `Content-Length` and `Connection: close`. A listener task plus one worker per connection (≤ max connections). About 200 lines; full header control; parallel downloads come for free in phase 4. Request-line parsing, routing and JSON generation are pure functions, testable natively next to `firmware_libs/DiyFraming` |

**Routes** (per-axis paths, so the server knows which axis is downloading
without mapping MACs):
- `GET /a/<k>/update_info.json` →
  ```json
  {"Configurations":[{"Board":"CK-AT_A6_V1.0","Version":"0.4.6",
    "MD5":"<32 hex>","URL":"http://192.168.4.1/a/<k>/firmware.bin"}]}
  ```
  These are exactly the keys the client reads: `Configurations[]`, `Board`,
  `Device`, `Version`, `Config`, `MD5`, `URL`
  ([ESP32OTAPull.h:363-378](../../ESP32/include/ESP32OTAPull.h#L363)).
  `Device`/`Config` are omitted, which means "match any". With `force` (§4),
  `Version` is `""`.
- `GET /a/<k>/firmware.bin` → `200`, `Content-Type:
  application/octet-stream`, `Content-Length: <image_len>`, body from the mmap.
  Bytes sent per `k` feed `OtaSessionStatus` (§7.1).
- Anything else → `404`. A `k` not in the session → `403`.

### 3.5 Relay to the axis
For each axis the gateway builds a fresh `Message` with `StartOtaUpdate {
wifi_info = AP SSID/password, info_json_url = http://192.168.4.1/a/<k>/update_info.json,
allow_downgrades, target = OTA_TARGET_AXES_ONLY, target_axis_id = k }`. It sends
it with `send_message_to_axis(k, msg)`, which encodes and sends over ISO-TP
([CommManager.cpp:841-852](../../ESP32/src/CommManager.cpp#L841)). The message
is about 100 B, well under the 512 B ISO-TP buffer
([CANManager.h:11](../../ESP32/include/CANManager.h#L11)). It also arms the
existing 180 s quiet window, so the gateway doesn't request configs from an
axis that drops off CAN mid-update
([CommManager.cpp:80, 620, 738](../../ESP32/src/CommManager.cpp#L620)).

**Never itself:** the relayed target is `AXES_ONLY` with an explicit axis ID.
The gateway's own `_ota_state` is untouched, and a request naming the gateway's
own index is rejected.

## 4. Axis side: unchanged 0.4.x, what it does (verified)

1. The message arrives over ISO-TP → `on_gateway_message`
   ([CommManager.cpp:520](../../ESP32/src/CommManager.cpp#L520)) →
   `Message_start_ota_update_tag`. With `target = AXES_ONLY` and
   `target_axis_id == own ID`, the "ignoring request for axis" check passes
   ([:606-609](../../ESP32/src/CommManager.cpp#L606)). It then sets
   `AllowDowngrades`, `_wifi_info`, `_ota_url` and → `OTA_PREPARE_WIFI`
   ([:622-627](../../ESP32/src/CommManager.cpp#L622)). Other axes ignore a
   message with another target ID. They don't receive it anyway: ISO-TP is
   point to point (`0x700+k`).
2. `switch_ota_state` fires `on_ota_state_change(true)`
   ([CommManager.h:126-131](../../ESP32/include/CommManager.h#L126)): the
   physics task is suspended and `servo->pause()` is called
   ([Main.cpp:734-741](../../ESP32/src/Main.cpp#L734)).
3. Async scan, logging every AP with that SSID, then `WiFi.begin` with
   all-channel scan, strongest AP ([CommManager.cpp:241-272, 425-434](../../ESP32/src/CommManager.cpp#L241)).
   20 s join timeout.
4. `OTA_CHECK`: `OverrideBoard(CONTROL_BOARD)`, JSON fetch, decision
   ([ESP32OTAPull.h:371-383](../../ESP32/include/ESP32OTAPull.h#L371)):
   - Board differs → `NO_UPDATE_PROFILE_FOUND` → `OTA_ERROR` → WiFi off, idle,
     physics resumes. **This is the guard for an axis on another firmware
     family.**
   - `Version` empty → **update unconditionally**.
   - Served version newer (numeric per dot component,
     [:71-114](../../ESP32/include/ESP32OTAPull.h#L71)) → update.
   - Older → update only with `allow_downgrades`.
   - **Equal → never update, even with `allow_downgrades`** (`versionCmp != 0`)
     → `NO_UPDATE_AVAILABLE` → idle. Dev builds that share a version string
     therefore need `force` (served `Version: ""`).
5. `OTA_UPDATE`: JSON again → `DoOTAUpdate`: `Update.begin(UPDATE_SIZE_UNKNOWN)`,
   `setMD5`, 1280 B reads → `Update.write` (erases sector by sector as it
   goes), 10 s stall abort, `Update.end(true)` (MD5 + image check + boot
   partition), `delay(1000)`, `ESP.restart()`
   ([ESP32OTAPull.h:116-236](../../ESP32/include/ESP32OTAPull.h#L116)).
   Failures map to `WRITE_ERROR`/`MD5_ERROR`/`OTA_UPDATE_FAIL` → `OTA_ERROR`
   → idle on the old image.
6. The download **blocks `CommManagerTask`**, so CAN/ISO-TP and logs from that
   axis pause until the reboot
   ([CommManager.cpp:126-129](../../ESP32/src/CommManager.cpp#L126)). Per-axis
   progress therefore comes from the gateway's HTTP server, not from the axis.
7. After the reboot the axis comes online on CAN and sends DeviceInfo once over
   ISO-TP ([CommManager.cpp:170-172](../../ESP32/src/CommManager.cpp#L170)),
   which the gateway relays to the plugin
   ([:703-712](../../ESP32/src/CommManager.cpp#L703)). That is the plugin's
   confirmation.

**Version policy in the plugin:** the gateway is the source of truth. If an
axis is newer than the gateway, the plugin asks "downgrade axis k from X to Y?"
and sends `allow_downgrades = true` on yes. Equal versions are UP_TO_DATE and
skipped, unless the user ticks "force" (the plugin's existing *Force flash*
checkbox, [DiyFfbPluginUI.xaml.cs:1762](../../SimHubPlugin/DiyFfbPluginUI.xaml.cs#L1762)).

## 5. Phase 0 (first): real rollback

**Finding: there is no self-test. The core marks every new image valid before
`setup()` runs.** The firmware never calls
`esp_ota_mark_app_valid_cancel_rollback()` itself and doesn't override the
hooks. arduino-esp32 3.3.12's `initArduino()`
(`framework-arduinoespressif32/cores/esp32/esp32-hal-misc.c:319-334`) checks
`if (!verifyRollbackLater())` (weak, default false), and if the image is
`PENDING_VERIFY` and `verifyOta()` returns true (weak, default true), it calls
`esp_ota_mark_app_valid_cancel_rollback()`. Rollback is enabled in sdkconfig
(`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`), but it only catches a crash in the
milliseconds before `initArduino()`. A panic in `setup()` or a WDT loop later
boot-loops on the new image. The boot-diagnostic comment already assumes this
([Main.cpp:342-346](../../ESP32/src/Main.cpp#L342)). **This affects every OTA
path today.**

Phase 0, a firmware change shipped once via USB/WiFi:
- `bool verifyRollbackLater() { return true; }` keeps the image `PENDING_VERIFY`.
- Mark valid from `CommManagerTask` once uptime ≥ 10 s, `setup()` is done and,
  on an axis, the physics task has run ≥ 10 s, **and** either CAN is `ONLINE`
  with the gateway seen (axis) or the USB host has opened the CDC port / CAN is
  online (gateway).
- **Bench fallback:** with only the first conditions met, mark valid after
  120 s, so a board on the bench without a bus doesn't roll back on its next
  power cycle. Not required: the servo (may be unpowered) and FFB.
- **`rolled_back` reporting:** derived at boot (running slot `VALID`, the last
  reset was PANIC/WDT, the other slot `ABORTED`/`INVALID`). It goes on the boot
  line ([Main.cpp:361](../../ESP32/src/Main.cpp#L361)) and into DeviceInfo
  (§7.1).

Consequences for this plan:
- **The gateway can only serve what it runs.** If a freshly USB-flashed gateway
  rolls back, it serves the old image. The plugin catches this, because the
  gateway's DeviceInfo shows the old version.
- **An axis that rolls back reports the old version.** The coordinator sees the
  mismatch → FAILED (rolled back). It doesn't retry blindly.
- Axes running 0.4.x keep the old "valid immediately" behaviour until they have
  received a phase-0 image once.

### 5.1 As implemented (firmware 0.4.6)

Code: `OtaSelfTest.h` (pure decision, native test `test_ota_self_test_native`),
`OtaRollback.cpp` (hook override, otadata glue), `CommManager::update_ota_self_test()`
(polled every 250 ms on CommManagerTask).

**IDF semantics relied on** (bootloader with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`):
`Update.end()` → `esp_ota_set_boot_partition()` writes a new otadata entry in
state `NEW`. On the next boot the bootloader first turns every entry still in
`PENDING_VERIFY` into `ABORTED`, then boots the valid entry with the highest
sequence; a selected `NEW` entry becomes `PENDING_VERIFY`. So the image is
rolled back by **any** reset before it is confirmed (panic, WDT, brown-out,
power cycle, `ESP.restart()`), not by the crash as such; there is no second
attempt. USB/serial-flashed images have no otadata entry for their slot
(`esp_ota_get_state_partition` → `ESP_ERR_NOT_FOUND`, shown as `UNDEFINED`)
and never take part.

**Conditions** (all times since boot):
- *Healthy:* uptime ≥ 10 s, `setup()` returned, role known, no OTA running, and
  - axis: physics loop started ≥ 10 s ago and its per-iteration heartbeat is
    < 1 s old, CAN controller `ONLINE` (not `BUS_OFF`) and the gateway's pings
    seen (`CANManager::is_gateway_online`, 200 ms timeout);
  - gateway: USB host has the CDC port open (DTR) **or** at least one axis is
    online on CAN.
- *Bench fallback:* the same minus the bus/host condition, at uptime ≥ 120 s.
- *Never:* without `setup()` done, a known role or (axis) a live physics loop
  the image stays unconfirmed; at 120 s this is logged once ("rolls back at the
  next reset"). There is no active rollback: a running-but-broken board keeps
  running until its next reset.

**Deviations from the text above, and why:**
- *Gateway "CAN online" = an axis is online.* `CANManager`'s bus state reads
  `ONLINE` right after setup with no peer on the bus, so it proves nothing.
- *`rolled_back` comes from otadata only* (`esp_ota_get_last_invalid_partition()`
  ≠ running slot, running slot not pending), not from the reset reason: the
  reset that triggers a rollback may be a plain power cycle, and the
  rolled-back boot's own reset reason says nothing about it. An NVS/RTC flag
  can't see the bootloader's decision either. Consequence: the flag is
  **persistent** — it means "the most recent OTA install was rejected" and
  stays set across reboots until the next OTA install overwrites that otadata
  entry.
- *OTA is refused while the running image is `PENDING_VERIFY`* (new). Arduino's
  `Update` writes the passive slot directly and skips `esp_ota_begin()`'s
  pending-verify guard; that slot holds the only known-good image, so
  overwriting it before the self-test passed could leave nothing to roll back
  to. A request in the first 10–120 s after an update logs "OTA: refused …".
- *Capabilities are a proto enum* `DeviceCapability` (`SERVES_OTA_AP = 1`,
  `OTA_SELF_TEST = 2`); 0.4.6 sends 2. Bit 0 is reserved for phase 1.

**Logging:** UART0 `Boot: v… part=… ota_state=… reset_reason=… selftest=pending|n/a
rolled_back=0|1 [rejected=appN]`; an "OTA self-test: v… marked valid after X s
(…)" / "…by the 120 s bench fallback (missing: …)" line on UART0 and LogOutput;
the plugin logs `rolled_back` at Error level on every DeviceInfo.

**Bench test hook:** `-DOTA_ROLLBACK_TEST_PANIC_MS=3000` makes `loop()` call
`abort()` 3 s after boot (the §9 "panics 3 s after boot" image). A simpler
provocation needs no special build: power-cycle a board within 10 s of an OTA
install.

## 6. Safety

### 6.1 Servos during the update
0.4.x axes call `servo->pause()` ([Main.cpp:741](../../ESP32/src/Main.cpp#L741)).
That only blocks locking ([Servo.h:43-49](../../ESP32/include/Servo.h#L43)).
With the physics task suspended, the A6 drive gets no step pulses and **holds
its last position, energized**, for ~30 s. After the reboot `setup()` disables,
sets up and re-enables the servo ([Main.cpp:432-452](../../ESP32/src/Main.cpp#L432)),
and **the controls can move**. This plan cannot change 0.4.x behaviour.

**Recommendation for new firmware:** torque off (`servo->disable()`) whenever
OTA is active. Nothing gains from holding, and a held axis fights a hand or
foot. **Decided: torque off in new firmware.** The confirmation dialog says: "Axes stop force
feedback, reboot and re-home one after another. Keep hands and feet off the
controls." While a session runs the plugin stops sending FFB, and the gateway
drops FFB to axes.

### 6.2 Gateway power
The S3's TX current peaks are about 300+ mA at full power (11b, ~20 dBm). The
user has seen unexplained whole-board USB drops on the gateway. Mitigations:
- AP at 8.5 dBm (§3.3);
- one axis at a time (v1);
- DeviceInfo's `reset_reason` (0.4.3) tells a BROWNOUT reboot from a USB-only
  reconnect ([CommManager.cpp:162-169](../../ESP32/src/CommManager.cpp#L162)).

A gateway reset mid-session is a clean failure (§6.4). The axes' own TX
power is fixed by 0.4.x (default, ~20 dBm). That is today's OTA load on the
axes, so nothing new.

### 6.3 AP password and lifetime
Random per session, never stored, not shown in the plugin. The AP lives only
for the session (§2.2 end condition, 10 min hard cap). An attacker would need
to be in WiFi range during that minute, guess a 16-char WPA2 key, and could
then only *download* our image. Uploads are impossible: the server has no
write route.

### 6.4 Failures
| Event | Result |
|---|---|
| Axis power loss / reset mid-download | `Update` writes the passive slot; the boot slot switches only in `Update.end(true)` → boots the old image. FAILED, retry |
| AP lost / gateway reset mid-download | `http.connected()` false or no data for 10 s → `WRITE_ERROR`, `Update.abort()` ([ESP32OTAPull.h:165, 197-201, 230](../../ESP32/include/ESP32OTAPull.h#L165)) → axis idle on the old image. The plugin sees the gateway re-enumerate, ends the session as FAILED, and offers a retry |
| Wrong MD5 (corrupt transfer or bug) | `Update.end` → `MD5_ERROR` ([:218-219](../../ESP32/include/ESP32OTAPull.h#L218)) → old image |
| Axis on another firmware family | `Board` mismatch → `NO_UPDATE_PROFILE_FOUND` → idle (§4) |
| New image boots but is broken | phase-0 rollback; with an unpatched 0.4.x → USB recovery (Plan 29) |
| Power loss right after `Update.end` | otadata is two-sector with sequence + CRC → old or new, both complete |

## 7. Plugin

### 7.1 Proto changes (minimal)
```proto
enum OtaTarget { …; OTA_TARGET_AXES_FROM_GATEWAY = 4; }
message StartOtaUpdate { …; bool force = 6; }          // serve Version "" (same-version reinstall)

enum OtaSessionPhase {
  OTA_SESSION_IDLE = 0; OTA_SESSION_AP_STARTING = 1; OTA_SESSION_AP_UP = 2;
  OTA_SESSION_REQUEST_SENT = 3; OTA_SESSION_CLIENT_JOINED = 4; OTA_SESSION_DOWNLOADING = 5;
  OTA_SESSION_DOWNLOAD_DONE = 6; OTA_SESSION_FAILED = 7; OTA_SESSION_AP_STOPPED = 8; OTA_SESSION_BUSY = 9;
}
message OtaSessionStatus {                              // gateway → plugin, ≤ 4 Hz + on change
  AxisID axis_id = 1;                                   // AXIS_UNDEFINED = session level
  OtaSessionPhase phase = 2;
  uint32 bytes_sent = 3;
  uint32 bytes_total = 4;
  string detail = 5;                                    // max_length:32, e.g. "no_join", "stalled"
}
// Message.payload: OtaSessionStatus ota_session_status = 15;
// DeviceInfo:      uint32 capabilities = 10;  // bit0 serves OTA as AP; bit1 phase-0 self-test
//                  bool rolled_back = 11;      // both already added in phase 0 (0.4.6), see §5.1
```
- **The session stop** is a `StartOtaUpdate` with the new target and
  `target_axis_id = AXIS_UNDEFINED`. No extra message.
- **Old gateway:** for an unknown enum value 4, `target_all`, `target_axes`
  and `target_gateway` are all false
  ([CommManager.cpp:601-603](../../ESP32/src/CommManager.cpp#L601)). It neither
  relays nor starts its own OTA, so the request is **ignored safely**. nanopb
  doesn't range-check enums. The plugin also checks
  `DeviceInfo.capabilities` bit0 first (old firmware sends 0) and, failing
  that, reports "gateway firmware too old — USB-flash it first" when no
  `OtaSessionStatus` arrives within 3 s.
- **Union size (Plan 30 §10.1):** `OtaSessionStatus` is ~50 B. `Message` is
  sized by `FunctionConfig`/`AxisConfig`, so stack and long-lived `Message`
  copies don't grow. Check `Message_size` before and after. Image bytes never
  enter `Message`; they go over HTTP.

### 7.2 Coordinator and UI
- Reuse `OtaUpdateCoordinator`. Its axis sender becomes "send `StartOtaUpdate`
  with `AXES_FROM_GATEWAY` for axis k"
  ([DiyFfbPluginUI.xaml.cs:1772-1788](../../SimHubPlugin/DiyFfbPluginUI.xaml.cs#L1772)),
  `RetryTimeout` is 90 s in this mode, and the coordinator sends the session
  stop at the end. Version polling stays as is
  ([OtaUpdateCoordinator.cs:155-178](../../SimHubPlugin/OtaUpdateCoordinator.cs#L155)).
  An early fail from `OtaSessionStatus FAILED` replaces waiting out the
  timeout.
- `OtaSelectionDialog` gets a source choice: **"From gateway (local AP)"**
  (default), "Household WiFi" (today's path, URL/local `.ffbota`), and per-axis
  rows: phase + progress bar from `bytes_sent/bytes_total`.
- The USB Flash dialog checkbox (§2.1) runs the same coordinator after the
  gateway reconnects ([UsbFlashDialog.xaml.cs:311-322](../../SimHubPlugin/UsbFlashDialog.xaml.cs#L311)).
- **Coexistence:**
  - USB flash is for the gateway and for recovery.
  - Gateway AP is for the axes.
  - Household WiFi OTA remains for setups where it works, and for a gateway
    without USB access.
  - SSID/password settings are only needed for the household path.

## 8. Time estimates

Per axis, sequential:

| Step | Time |
|---|---|
| Relay + `OTA_PREPARE_WIFI` delay | 0.2 s |
| Diagnostic scan (gateway's scan test: 1.9–2.8 s) | ~2–3 s |
| Join: all-channel scan + WPA2 + DHCP | ~3–4 s |
| JSON ×2 | < 0.5 s |
| Download 1,261,552 B: **flash-bound**. At −45…−65 dBm, TCP to an S3 STA runs ≥ 1 MB/s. `Update` erases each 4 KB sector before writing it: ~45 ms typ erase + ~10–20 ms program per 4 KB → ~65–75 KB/s | **~17–20 s** |
| `Update.end` verify + `delay(1000)` + reboot to DeviceInfo | ~5–6 s |
| **Total per axis** | **~30–35 s** |

- **1 axis: ~35 s** (plus ~3–5 s session start).
- **4 axes, sequential (v1): ~2–2.5 min.**
- **4 axes, parallel (phase 4): ~45 s.** Joins and downloads overlap; the
  aggregate ~300 KB/s is far below what the AP can carry. The cost is 4×
  concurrent TX load on the gateway (§6.2), so measure before making it the
  default.
- Flash timing of the actual chip is a data-sheet estimate; phase 1 measures it.

## 9. Testing and phasing

**Native:** HTTP request-line parser/router, JSON generator (round-trip it
through ArduinoJson on the host with the client's exact key lookups), and the
session state machine with an injected clock.

**Bench (1 gateway + 1 axis on 0.4.5):**
- served MD5 = `update_info.json` MD5;
- `curl -0 -v` shows `Content-Length` and no chunking;
- 10 A→B→A cycles confirmed;
- USB link and CAN stay up on the gateway throughout.

**Rig:** all axes; log the RSSI each axis reports joining the AP. 0.4.5 already
logs the scan and RSSI ([CommManager.cpp:260, 291](../../ESP32/src/CommManager.cpp#L260)).

**Fault injection:**

| Injection | Expected |
|---|---|
| Stop the AP mid-download | axis `WRITE_ERROR` → idle, old image; FAILED, retry works |
| Reset the axis mid-download | boots old; retry works |
| Serve a wrong MD5 (debug flag) | `MD5_ERROR`, old image |
| Reset the gateway mid-session | axis aborts after ≤ 10 s; plugin ends the session FAILED |
| Axis board string differs (debug flag) | `NO_UPDATE_PROFILE_FOUND`, idle |
| Equal version without/with `force` | skipped / reinstalled |
| Image that panics 3 s after boot (phase-0 builds) | rolls back, `rolled_back` reported |

| Phase | Scope | Exit criterion |
|---|---|---|
| **0** | Self-test + valid-marking + `rolled_back` (§5, §5.1) — **done in 0.4.6, compile + native tests only; hardware test deferred** | A panicking test build installed by OTA rolls back; a good build is `VALID` after ~10 s; USB-flashed builds unaffected |
| **1** | Gateway: image verify/MD5/mmap, SoftAP (channel pick, TX power, random creds), own HTTP server, `AXES_FROM_GATEWAY` handling + relay, session timeouts. Debug serial command to trigger | One unchanged 0.4.5 axis updates from the gateway on the bench; MD5/length check; download time measured |
| **2** | Proto (§7.1) + plugin: coordinator mode, `OtaSessionStatus` progress, source choice, USB Flash dialog checkbox, confirmation dialog | From SimHub: USB-flash the gateway → all axes updated one by one → every DeviceInfo equals the gateway's; an old gateway is reported within 3 s |
| **3** | Rig validation + fault injection table | All rows pass; RSSI at the rig logged; no gateway brown-out (reset_reason) across 10 full runs |
| **4** (opt.) | Parallel serving (≤ max connections), concurrent requests | 4 axes in ≤ 60 s without gateway resets |
| **5** | Docs (`ESP32/ARCHITECTURE.md`), UI makes "From gateway" the default | — |

## 10. Fallback: CAN transport (condensed)

Use it if RF inside the rig proves unusable even at 1–2 m. The design from the
first draft of this plan, in short:

- **IDs `0x480–0x4AF`:**
  - `0x480` gateway commands, broadcast with an axis mask;
  - `0x490+a` axis replies;
  - `0x4A0–0x4AF` data, with the block parity and the top index bits in the ID.

  `0x400–0x6FF` is unused today, and old firmware drops unclaimed frames
  ([CANManager.cpp:413-429](../../ESP32/src/CANManager.cpp#L413)).
- **Broadcast to all axes**, 7 B payload + 1 B index per frame,
  **4 KB blocks** (586 frames). Per block, each axis replies with an ACK or a
  NACK listing missing ranges; the gateway resends the union.
- **Per-block ack (stop-and-wait) is mandatory.** `CONFIG_TWAI_ISR_IN_IRAM` is
  off in the prebuilt core, so while an axis erases or writes flash its CAN RX
  ISR is deferred, and the 64 B hardware FIFO (~5 frames) overflows in
  ~0.5 ms. An axis therefore writes only between the end of a block and its
  ACK, and the whole sector range is erased up front.
- **Estimate:** 117 µs/frame typical at 1 Mbit/s → ~50 KB/s at 85 % bus →
  **~40–45 s for 1 or 4 axes**.
- **Main cost:** every axis first needs a CAN-capable image via USB (no
  bootstrap), plus a protocol with native tests on both ends.

## 11. Risks / open questions

- ~~Servo during OTA~~: decided, torque off in new firmware (§6.1).
- ~~Auto-start after a gateway USB flash~~: decided, on, gated by the dialog.
- **Sequential (v1) vs parallel by default**: v1 sequential (decided);
  revisit parallel after phase 3 measures gateway brown-outs.
- **AP TX power 8.5 dBm** is a guess for 1–2 m with antennas. Phase 3 logs
  axis RSSI. Raise it only if joins fail.
- **Gateway brown-outs** (the unexplained USB drops) could surface as session
  failures. `reset_reason` will show it. If BROWNOUT, it is a hardware fix
  (bulk capacitance / supply), not a software one.
- **Same-version dev builds** need `force` (served `Version: ""`), because
  0.4.x never reinstalls an equal version, even with downgrades allowed.
- **Rollback is phase 0 for a reason:** until an axis has a phase-0 image, a
  broken image that the gateway pushes leaves that axis to USB recovery.
- **Phase 0 self-test criteria** are a judgement call (too strict → bench
  rollbacks; too loose → misses). Review after phase 0.
