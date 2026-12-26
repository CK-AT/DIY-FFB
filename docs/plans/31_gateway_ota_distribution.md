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
- v1 updated axes **one at a time**. Phase 4 (0.4.9): **default 2 axes in parallel, configurable 1–4** (the HTTP server runs 4 + 1 spare workers), with **staggered starts ~5 s apart** so axes finish, reboot and re-home at different times (homing current, a whole rig moving at once). The default may be raised once the phase-3 rig tests show no gateway brown-out (`reset_reason`) (§7.4);
- an axis briefly off CAN is **waited for (≤ 30 s), not skipped**: fix requested by the user after a hardware run (§7.4);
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

v1 updates **one axis at a time** (phase 4 adds batches of 1–4, default 2,
§7.4). It reuses `OtaUpdateCoordinator`'s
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

### 3.6 As implemented (firmware 0.4.7, phase 1)

Code:
- `OtaImage.h`: image length from the headers (pure);
- `OtaHttp.h`: request parsing, routing, `update_info.json`, response headers (pure);
- `OtaApLogic.h`: channel pick, credentials, per-axis state machine, session
  timeouts (pure, injected clock);
- `OtaApServer.cpp`: image prepare + lwIP server tasks;
- `OtaApSession.cpp`: SoftAP, queue, relay, logging; polled from
  `CommManagerTask`;
- `CommManager.cpp`: request handling, refusals, FFB gate, DeviceInfo hook.

Native test `test_ota_ap_native` (22 cases) covers the pure parts. It
round-trips the JSON through ArduinoJson with the client's exact lookups, and
runs the length computation on the real `OTA/firmware_a6-ffb-v10-ck-at.bin`.

**Image.** `esp_image_verify(ESP_IMAGE_VERIFY_SILENT)` on the running partition
gives `image_len` and proves the slot intact. Our own header walk
(`OtaImage::compute_length`) must give the same length, or the session fails.
- The range is `esp_partition_mmap`'ed once and stays mapped for the uptime.
  Never unmapping means a worker still sending at session stop can't fault.
- MD5 via the ROM MD5 (`MD5Builder`, the same code `Update` checks with), once
  per uptime. Deviation: not mbedTLS.
- All of it runs on the server's listener task (core 1), not on
  `CommManagerTask`. That task pumps CAN/ISO-TP and USB on the gateway, and a
  verify + hash of 1.3 MB must not stall it.
- Length rule (esptool elf2image / IDF `process_checksum`): 24 B header, then
  per segment 8 B + data, then pad so the checksum byte ends on a 16 B
  boundary, then + 32 B SHA-256 if `hash_appended`. Checked on the host against
  the `.bin` files:

  | Build | `.bin` size | Header walk | MD5 of the bytes = `update_info.json` |
  |---|---|---|---|
  | 0.4.5 (HEAD's OTA files) | 1,261,552 | 1,261,552 | `d7c7b0c7…` ✓ |
  | 0.4.6 | 1,264,512 | 1,264,512 | `445357fc…` ✓ |
  | 0.4.7 (final phase-1 build) | 1,285,760 | 1,285,760 | `d8db0a91…` ✓ |

  The 0.4.7 build is not reproducible byte for byte: it embeds the build time.

**SoftAP.**
- Session start: `WIFI_STA` async active scan, 120 ms per channel (~1.6 s).
- Channel: the candidate among 1/6/11 with the fewest APs within ±4 channels;
  ties and a failed/empty scan go to 6, then 1, then 11.
- Then `WIFI_AP` only. SSID `DIY-FFB-OTA-<gw>-<4 hex>`, WPA2, 16 alphanumeric
  chars from `esp_random()`.
- Max stations = queued axes, min 4, cap 8; `WiFi.setTxPower(WIFI_POWER_8_5dBm)`.
- The relayed URL uses `softAPIP()` read back, not a constant.
- At stop: `softAPdisconnect(true)`, `WIFI_OFF`; the password is wiped.

**HTTP server** (own, lwIP sockets, port 80):

| Item | Value | Why |
|---|---|---|
| Listener task `OtaHttpL` | core 1, prio 2, `select()` with a 250 ms tick | notices a stop request; never blocks on a client |
| Workers `OtaHttpW` | one task per connection, ≤ 4 at once, core 1, prio 2 | one slow client ties up only its own worker. A 5th connection is closed without an answer: answering could block the listener |
| Request | whole header within 5 s, ≤ 1 KB | else 400 / closed |
| Socket timeouts | `SO_RCVTIMEO`/`SO_SNDTIMEO` 1 s per call; loops re-check stop | — |
| Send stall | 10 s without progress → abort | matches the axis' own 10 s abort |
| Close | `shutdown(SHUT_WR)`, drain ≤ 2 s, `close()` | closing with unread data makes lwIP send a RST that can cost the client its last bytes |
| Responses | always `HTTP/1.0`, `Content-Length`, `Connection: close`; body sent from the mapping in 1436 B slices | `ESP32OTAPull` (§3.4) |
| Routes | `GET`/`HEAD` `/a/<k>/update_info.json`, `/a/<k>/firmware.bin`; others 404/405/400; axis not in the session 403 | `HEAD` added for `curl -I` |

Per-axis counters (JSON hits, `.bin` requests, aborts, complete, bytes sent)
are atomics written by the workers and read by the session. They feed the logs
now and `OtaSessionStatus` in phase 2.

**Session state machine.** Session: `Idle → Scanning → Starting (AP up, waiting
for image + listener) → Up → Stopping → Idle`. Per axis (`OtaApLogic.h`):

| Phase | Leaves when | Timeout → reason |
|---|---|---|
| `RequestSent` | first `update_info.json` | 30 s → `no_join` |
| `Joined` | `firmware.bin` requested | 15 s → `declined` (new: equal version without `force`, older without downgrades, other board; the axis fetches the JSON and goes idle) |
| `Downloading` | every byte sent | 15 s without progress → `stalled`; transfer ended early → `download_aborted` |
| `DownloadDone` | DeviceInfo received after the last byte, from a board whose `uptime_s` ≤ time since the last byte + 2 s: version equal → `Confirmed`, else `rolled_back`/`old_version` | 60 s → `no_confirm` |

The uptime rule ignores a DeviceInfo from before the reboot, for example one
answering a relayed DeviceInfoRequest.

Session end:
- **Idle:** 60 s with no axis queued or running and no HTTP request.
- **Hard cap:** 10 min.
- **USB host:** the CDC port closes after it was open at some point in this
  session.
- **Host request:** a stop request from the host.
- **Failed start:** not up within 10 s, `softAP()` failed, or the server or
  image failed. Every queued axis then fails as `ap_start`.

**Deviations and decisions:**
- *The gateway sequences.* A request with an axis ID **queues** that axis (and
  starts the session if idle). The gateway tells the next axis only after the
  previous one is confirmed or failed. A duplicate request for a queued or
  running axis is accepted as a no-op; one for an axis that has finished is
  queued again (the coordinator's retry). The phase-2 plugin can send one axis
  at a time (§7.2) or all of them at once. `target_axis_id = AXIS_UNDEFINED`
  stops the session (§7.1, unchanged).
- *Confirm timeout is gateway-side and per step* (60 s after the last byte),
  not the plugin's 90 s from the request. The plugin's own timeout stays a
  phase-2 item.
- *Host-disconnect stop only once a host was seen.* Host = DTR only (`DiyUsb::host_connected`, firmware 0.4.10). Before that the
  hook used `(bool)DiyUsb::cdc()`, which also needs RTS; the plugin never raises
  RTS, so a plugin-driven session never "saw" a host and `usb_host_gone` could
  not fire.
- *Refusals* (logged as `OTA AP: request for axis k refused: …`):
  - the gateway's own household STA OTA is running;
  - **the gateway's image is still `PENDING_VERIFY`.** An OTA'd gateway image
    isn't served before its self-test passed: if it is broken, it would reach
    every axis before the gateway's own rollback, leaving gateway and axes on
    different versions. USB-flashed images are never pending (no otadata
    entry), so the main path of this plan isn't delayed;
  - the previous session is still stopping.

  Conversely, while a session is active, the household path is refused too:
  a `StartOtaUpdate` with ALL/AXES_ONLY/GATEWAY_ONLY.
- *FFB:* the gateway doesn't forward `FFBAction` to the axes while a session
  is active.
- *Capability:* `DEVICE_CAPABILITY_SERVES_OTA_AP` is set by the gateway role
  only. Axes run the same image but report only `OTA_SELF_TEST`.
- *Not yet:* `OtaSessionStatus` (phase 2), and the fault-injection debug flags
  (wrong MD5, board string; phase 3).

**Proto:**
- `OTA_TARGET_AXES_FROM_GATEWAY = 4`, `StartOtaUpdate.force = 6`;
- `StartOtaUpdate_size` 262 → 264, `Message_size` 987 unchanged;
- no `.options` change needed (bool);
- 0.4.x axes and gateways map 4 to no target and ignore it (checked against
  0.4.5's `CommManager.cpp`);
- `SimHubPlugin/DiyFfbProtocol.cs` is generated by the plugin's pre-build step
  (gitignored).

**Trigger.** Phase 1 shipped a temporary UART0 debug command as the bench
trigger, before the plugin integration existed. **2026-12-19: UART0 `ota-ap`
console removed in 0.4.11 (user decision); the plugin is the only trigger.**
The trigger is `StartOtaUpdate{AXES_FROM_GATEWAY, axis k, force,
allow_downgrades}` over USB, sent by the plugin (OTA tab → "Update axes from
gateway"; "Reinstall same version" = `force`). UART0 stays the boot/panic and
log output only.

**Logging** (UART0 + host): session start; scan result and channel; the AP
line (SSID, channel, TX dBm read back, max stations, **never the key**); "up
after X s"; station count changes; per axis: queued, told to fetch `<url>`,
joined after X s, download start, 25/50/75 %, done (B, s, KB/s), DeviceInfo
(version, uptime, rolled back), CONFIRMED/FAILED (reason); HTTP 403s; early
transfer ends; session stopped (reason, counts); session ended. The image line
gives slot, length, MD5 and verify time.

**Bench procedure for the phase-1 exit criterion** (1 gateway + 1 axis on
unchanged 0.4.5, both on CAN; UART0 of the gateway on a terminal at 115200 for
its log; SimHub with the plugin):
1. USB-flash the gateway with 0.4.7 (Plan 29). Its boot line shows
   `v0.4.7 … ota_state=UNDEFINED selftest=n/a`, and DeviceInfo shows
   `capabilities = 3`.
2. Note the MD5 in `OTA/update_info.json` and the size of
   `OTA/firmware_a6-ffb-v10-ck-at.bin` of exactly that build.
3. OTA tab → "Update axes from gateway" (batch 1). Expect `serving app0, <size> B, MD5
   <md5>`: **size and MD5 must equal step 2**. Then the AP line, `up after
   ~2-3 s`, and `axis 1 told to fetch …`.
4. Watch: joined → 25/50/75 % → `download done, N B in T s (R KB/s)` → axis
   DeviceInfo `v0.4.7, up ~3 s` → `CONFIRMED`. **T is the measured download
   time** (estimate §8: 17–20 s).
5. The `curl` check of 0.4.7 (join a PC to the AP with the printed key) is no
   longer possible: the key is not printed anywhere since 0.4.11. The axis'
   own MD5 check in `Update.end` covers the served bytes.
6. On the axis' UART0: the 0.4.5 OTA log (scan shows the gateway's SSID with
   RSSI), then after the reboot `Boot: v0.4.7 … ota_state=PENDING_VERIFY
   selftest=pending`, and ~10 s later `OTA self-test: … marked valid`.
7. Once the axis' self-test has passed (a pending axis refuses OTA), repeat
   the button (equal version → skipped as up to date, or `declined`), then
   with "Reinstall same version" on (reinstalls). The gateway's USB and CAN stay up
   throughout; check `reset_reason` on its DeviceInfo afterwards.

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
    online on CAN. DTR only, via `DiyUsb::host_connected()` since 0.4.10; up to
    0.4.9 the check was `(bool)DiyUsb::cdc()` (DTR **and** RTS), which never held
    with the plugin, so a gateway with no axis fell through to the bench
    fallback.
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
- one axis at a time (v1); phase 4: batch default 2 (1–4), relays staggered ~5 s (§7.4);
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

### 7.3 As implemented (firmware 0.4.8 + plugin, phase 2)

Code:
- `proto/diy_ffb_protocol.proto`: `OtaSessionStatus` (`Message` field 15),
  enums `OtaSessionState`, `OtaAxisPhase`;
- firmware: `OtaApSession` (records, rate, refusals), `OtaApLogic.h` (rate rule,
  refusal codes; pure, native tests), `CommManager` (request mailbox, status hook);
- plugin: `GatewayOtaCoordinator.cs` (pure, clock passed in),
  `DiyFfbPluginUI.GatewayOta.cs` (OTA tab, start/confirm, after-flash flow),
  `UsbFlashDialog` (checkbox), `DiyFfbPlugin.WriteFfbMessage` (FFB gate).

**Proto** (deviation from §7.1: session state and axis phase are separate
enums instead of one mixed `OtaSessionPhase`, so one record says both):
```proto
enum OtaSessionState { IDLE = 0; STARTING = 1; UP = 2; STOPPING = 3; }      // OTA_SESSION_STATE_*
enum OtaAxisPhase { NONE = 0; QUEUED = 1; REQUEST_SENT = 2; JOINED = 3; DOWNLOADING = 4;
                    DOWNLOAD_DONE = 5; CONFIRMED = 6; FAILED = 7; REFUSED = 8; }  // OTA_AXIS_PHASE_*
message OtaSessionStatus {
  OtaSessionState state = 1;
  AxisID axis_id = 2;          // AXIS_UNDEFINED = session-level record
  OtaAxisPhase phase = 3;
  uint32 bytes_sent = 4;  uint32 bytes_total = 5;
  string detail = 6;           // max_length 20: failure / refusal / stop code
  uint32 queued_axes = 7; uint32 confirmed_axes = 8; uint32 failed_axes = 9;  // bit k-1, IS_8
}
```
- `OtaSessionStatus_size` = 50 B, `Message_size` **987, unchanged**.
- `detail` codes: failures `no_join`, `declined`, `stalled`, `download_aborted`,
  `rolled_back`, `old_version`, `no_confirm`, `offline`, `relay_failed`,
  `ap_start`, `aborted`; refusals `sta_ota_busy`, `image_unconfirmed`,
  `stopping`, `invalid_axis`, `queue_full`; session end `idle`, `hard_cap`,
  `usb_host_gone`, `host_request`, `ap_start`, `not_running`.

**Firmware records.**
- *Axis record* (`axis_id = k`): every phase change, at once. While
  `DOWNLOADING`: at most every 500 ms, and only if bytes moved. Otherwise a 2 s
  heartbeat for the axis being served. One 1.29 MB download gives ~2 records/s
  (native test `test_status_rate_download_budget`).
- *Session record* (`AXIS_UNDEFINED`): every session state change; 2 s
  heartbeat only while no axis is being served. Axis records are flushed
  before the session record, so the session-end record (`STOPPING`/`IDLE`,
  `detail` = why, masks = result) comes after every axis' final phase.
- *Refusal* (`phase = REFUSED`, `detail` = code), sent at once.
- **Every request gets an answer:** accepted or duplicate → the axis'
  record; refused → `REFUSED`; a stop with no session → `IDLE`/`not_running`.
  The plugin's 3 s old-gateway check relies on this.
- Records are coalesced per poll (the latest phase wins) and built on
  `CommManagerTask` only. Deviation: host requests no longer touch the
  session from `SerialManagerTask` (a phase-1 race). They go through an
  8-entry FreeRTOS mailbox drained before `poll()`. The record `Message` is a
  `CommManager` member, not a stack copy.
- `stop()` first steps the active axis once. The plugin confirms the last axis
  from the relayed DeviceInfo and sends the stop before the gateway's next
  poll; without this step that axis would be logged as FAILED (aborted).

**Plugin coordinator** (`GatewayOtaCoordinator`; deviation from §7.2: a class
of its own, not a mode of `OtaUpdateCoordinator`, because it is driven by a
status stream with early failures, refusals and a session to stop, not by
version polling):
- **Sequential from the plugin:** one `StartOtaUpdate{AXES_FROM_GATEWAY, k}`
  at a time; the next one after axis k is done. The gateway's queue would
  take all of them at once, but one at a time gives per-axis
  `allow_downgrades`, retry and timeout. The session stays up between axes,
  because the next request arrives within a second.
- **Skip:** an axis on the gateway's version is "Already on vX" without
  `force`. A `declined` failure for an axis whose version was unknown and
  turns out equal is reported as up to date too.
- **Confirm:** its own DeviceInfo, received after the gateway reported
  `DOWNLOAD_DONE`, from a board whose uptime ≤ time since the request, with
  version = the gateway's. If the gateway's `CONFIRMED` arrives without that
  DeviceInfo, the plugin asks once and accepts the gateway's word after 10 s
  ("confirmed by the gateway").
- **Retry (1×):** `no_join`, `stalled`, `download_aborted`, `no_confirm`,
  `old_version`, `relay_failed`, `ap_start`, `timeout` (90 s from the
  request). **No retry:** `declined` (hint: tick "Reinstall"), `rolled_back`,
  `offline`, session ended by someone else.
- **Refusals:** `stopping` / `image_unconfirmed` are re-asked every 3 s for up
  to 150 s. Any other refusal ends the run.
- **Ends:** all axes done → stop sent (AP down now, not after 60 s idle);
  user Stop → stop sent; USB port closed, or a gateway DeviceInfo whose uptime
  is shorter than the run → run aborted, no stop.
- **Old gateway:** checked before starting. Missing `SERVES_OTA_AP`, **or a
  version < 0.4.8**, gives a dialog: "USB-flash the gateway first, or use
  Begin OTA Update (household WiFi)". The version check exists because 0.4.7
  serves but sends no status. As a backstop, no record within 3 s of the
  first request → the same message; a stop is still sent, in case a 0.4.7
  queued the axis.
- **FFB:** `DiyFfbPlugin.SuppressFfbForOta` blocks every `FFBAction` write
  while a run is active.

**UI** (OTA tab, below USB Flash; deviation from §7.2: not inside
`OtaSelectionDialog`, which stays the household path):
- "Update axes from gateway" button. It gets an orange frame plus a hint line
  ("Gateway runs v0.4.8, axis 2 v0.4.5.") when an online axis' version
  differs. The plugin asks each axis that appears on CAN for its DeviceInfo
  once, so the hint needs no dialog.
- "Stop" button: also ends a session left over from an earlier run.
- "Reinstall same version" toggle (`force`).
- Per-axis rows: name, from-version, progress bar, phase / result / failure
  reason in plain words, red on failure. A session-level status line.
- Confirmation dialog: per-axis `vA -> vB` lines (DOWNGRADE / skipped /
  reinstall marked), then the §6.1 text. "Yes" is also the downgrade consent
  (§4).
- "Begin OTA Update" is disabled during a run; the household path and the
  gateway path refuse each other.

**USB Flash dialog:**
- Checkbox "Then update the axes from the gateway", on by default. Shown only
  when the selected port's role is `Gateway`.
- After a successful flash (also via the CH343 fallback):
  1. Wait ≤ 30 s for a gateway DeviceInfo that arrived after the flash
     started, asking every 2 s.
  2. Require version = the package's version, and the capability.
  3. Wait ≤ 10 s for an axis online on CAN, then 3 s more.
  4. Normal start, confirmation included.

  The dialog mirrors the run's log lines.

**Tests:**
- Native: `test_status_rate`, `test_status_rate_download_budget`,
  `test_refusal_text`. 95/95 pass.
- C# scratch harness (`GatewayOtaCoordinator` + generated protocol, synthetic
  clock): success over three axes with one up to date; each failure reason
  retried / not retried; declined-but-equal; rolled back via DeviceInfo; a
  stale `rolled_back` before the download ignored; `force` not confirmed by a
  pre-reboot DeviceInfo; downgrade flag; old gateway at 3 s; USB loss;
  transient and fatal refusals; a stale end record ignored; hard cap; 90 s
  timeout + retry; gateway-only confirmation; cancel; late records. All pass.

**Build 0.4.8:** RAM 105,624 B (32.2 %), flash 1,261,625 B (37.7 %). The
`.bin` is 1,287,968 B, header walk equal, MD5 `dd10ad71…` = `update_info.json`.

**Bench procedure for the phase-2 exit criterion** (gateway on 0.4.7 or
older, axes on any 0.4.x, all on CAN, SimHub with this plugin):
1. *Old gateway:* in the OTA tab, press "Update axes from gateway". Expect the
   dialog "The gateway runs v0.4.x, which can't update the axes itself…"
   within the ≤ 3 s DeviceInfo wait, and no `StartOtaUpdate` sent. The
   no-record backstop only triggers for a gateway that claims ≥ 0.4.8 but
   doesn't answer; the harness covers it, the bench can't without a
   doctored build.
2. *USB flash:* USB Flash… → gateway port → local `.ffbota` 0.4.8 →
   checkbox on → Flash. The log shows "Waiting for the gateway to
   reconnect…", "Gateway runs v0.4.8. Waiting for the axes on CAN…", then the
   confirmation dialog with every axis `v0.4.x -> v0.4.8`. Answer Yes.
3. Watch the OTA tab: per axis, "Joining the gateway's WiFi…" → "Downloading
   n %" → "Installed, rebooting…" → "Updated to v0.4.8", one axis after the
   other; FFB stays off (no `FFBAction` on the wire).
4. At the end: "Done: N updated…", the gateway log shows `session stopped
   (host_request)`. Every axis' DeviceInfo (log) reads v0.4.8, and the button
   has no orange frame.
5. Repeat with the button and "Reinstall same version" on: all axes
   reinstall. Without it: "All axes already run v0.4.8".
6. Pull the gateway's USB mid-download: the run ends "The gateway's USB
   connection was lost…" and the gateway logs `usb_host_gone` on UART0.

### 7.4 As implemented (firmware 0.4.9 + plugin, phase 4)

Parallel serving, plus a fix the user requested after the first hardware run:
an axis briefly off CAN must be retried, not skipped.

**Hardware result (2026-12-18, gateway 0.4.8 after a USB flash with the
follow-up checkbox):** every axis except one updated cleanly from the gateway
(joined, downloaded, rebooted, "Updated to v0.4.8"). The exception was an axis
that was briefly gone from CAN right after the gateway's reboot. The old
follow-up waited for one axis plus 3 s, so it was left out of the run. It is
the primary case of the offline fix below.

Code:
- `proto`: `StartOtaUpdate.parallel_axes`, `DEVICE_CAPABILITY_OTA_AP_PARALLEL`;
- `OtaApLogic.h`: `Batch`, `clamp_parallel`, `ap_max_stations`,
  `AxisCounters`, `StatusBudget`/`pick_oldest_due`, `relay_gate`. All pure, with native tests;
- `OtaApSession`: an active mask in place of one active axis, `serve_queue`;
- `OtaApServer`: generation-based counters;
- `CommManager`: request field, capability;
- plugin: `GatewayOtaCoordinator` (per-axis runs), `DiyFfbPluginUI.GatewayOta.cs`
  (batch setting, seen axes, dialog, after-flash wait), XAML, settings.

**Proto** (the cleanest change: one request field, since every
`StartOtaUpdate{AXES_FROM_GATEWAY}` already reaches the session):
```proto
message StartOtaUpdate { …; uint32 parallel_axes = 7; }   // .options: int_size:IS_8
enum DeviceCapability { …; DEVICE_CAPABILITY_OTA_AP_PARALLEL = 4; }
```
- `parallel_axes`: 0 = keep the session's value (1 for a new session, the
  0.4.8 behaviour). The latest non-zero value wins; it is clamped to 1..4.
- `StartOtaUpdate_size` 264 → 267, `OtaSessionStatus_size` 50 (unchanged),
  `Message_size` **987, unchanged**.
- 0.4.8 skips the unknown field (nanopb) and stays sequential.

**Firmware: concurrency.**
- Up to `parallel` axes are *in flight*. An axis holds its slot from its relay
  until CONFIRMED or FAILED, so its reboot and re-homing count, not only the
  download.
- Each axis runs its own `AxisRun` state machine, timeouts (join 30 s,
  declined 15 s, stall 15 s, confirm 60 s) and 25 % log lines. A failure frees
  only that slot.
- `k_max_parallel = 4`; the HTTP server runs `k_max_http_workers =
  k_max_parallel + 1` workers, so a full batch still leaves one spare for a
  retry's JSON fetch or a stale connection (added after review: with exactly 4
  workers, batch 4 could refuse those).

**Firmware: stagger.**
- `OtaAp::k_stagger_ms = 5000` (tunable) between consecutive relays, also
  across a retry.
- The download is flash-bound (~17–20 s), so the axes finish, reboot and
  re-home ~5 s apart. The native simulation checks this for equal axes:
  "last byte" times ≥ 4.9 s apart.
- An axis that fails before its relay doesn't use the stagger.

**Firmware: per-axis accounting.** This fixes the phase-1 hazard: a retry
relayed while the old transfer still held its worker could be failed by that
transfer's late abort. `OtaAp::AxisCounters` keeps a generation per axis:
- every relay (`reset`) and every `firmware.bin` request bumps it;
- a transfer records its completion or abort *as its own generation*, and the
  session reads complete/aborted only for the current generation;
- progress bytes are written only while the transfer is current.

So only the most recent connection per axis counts. Native test
`test_counters_overlapping_transfers`: a stale abort, a stale complete, and a
restart within one attempt.

**Firmware: status records** (`OtaSessionStatus`, one record per axis):
- Phase changes of every axis go out at once, as before.
- Progress and heartbeat records of all axes in flight share one budget: at
  most one every 250 ms (≤ 4 Hz overall, §7.1), the oldest first. With batch 4
  each axis gets about one a second; with batch 2, one every 500 ms. A single
  axis keeps its 2 Hz (`test_status_budget_parallel`).
- The session heartbeat runs only while no axis is in flight.

**Firmware: AP.**
- Max stations = `ap_max_stations(queued)` = max(4 + 2 slack, queued), cap 8.
  It doesn't depend on the current batch, which a later request may raise.

**Offline axes (fix requested by the user).**
- *Firmware:*
  - An axis that is not online on CAN when its turn comes stays queued without
    a slot, and the axes behind it go ahead. It is relayed once it is back, or
    failed `offline` after `k_online_wait_ms = 30 s`.
  - A failed ISO-TP relay is retried every 500 ms within the same bound, then
    fails as `relay_failed`.
  - The clock restarts only with a successful relay, so an axis that flickers
    on and off can't wait forever.
  - While waiting, its record is `QUEUED` with `detail = "waiting_online"`.
  - Tests: `test_relay_gate_online_wait`, `test_parallel_offline_axis_waits`.
- *Plugin:*
  - `offline` is now retryable.
  - An axis whose turn comes while it is off CAN (the gateway's
    `GatewayState.axes_present`, fresh < 1 s) waits up to
    `GatewayOtaCoordinator.OfflineGrace = 30 s` without a slot. Only then is
    it reported "Offline: not updated (not back on CAN within 30 s). Run the
    update again once it is back." The summary counts these separately.
  - The run's axes are every axis seen in this SimHub session (GatewayState
    bits and axis DeviceInfo), not only those online at the start.
  - The confirmation dialog marks them "(currently offline; will wait up to
    30 s)".
- *After a USB flash:*
  - Every axis known before the flash is waited for, up to 30 s
    (`ReadyToStartAfterFlash`), judged by GatewayStates of the new gateway.
  - The run starts once all are back, or after 30 s with those present. The
    late ones stay in the run and get their own 30 s wait when their turn
    comes.

**Plugin: coordinator.**
- Per-axis `AxisRun`: attempts, timers, accepted/downloaded, fresh
  DeviceInfo, and its own transient-refusal re-ask, 10 s gateway-only
  confirmation and 90 s timeout.
- Up to the batch in flight. The confirmation rules of §7.3 apply per axis,
  and a retry uses its own slot. The retry rules are below.
- The 90 s budget restarts at the gateway's `REQUEST_SENT`, because the gateway
  may hold a request (stagger, CAN wait).
- An unexpected session end is recovered, not failed (see "Retry policy").
- Records of axes not in flight are ignored.

**Retry policy (found by the user on hardware).** An axis failed with "OTA:
HTTP failed" and was not retried. That line comes only from the axis'
`OTA_CHECK`: its first `update_info.json` GET failed at TCP level (refused or
timed out), typically on the first connect right after joining the SoftAP.
It is sporadic (the other axes worked), and 0.4.x has no retry. A second hole:
the axis fetches the JSON twice, then the `.bin`. If the second fetch or the
firmware connect fails, the gateway saw "JSON, no firmware" and reported
`declined`, which the plugin treated as a version decision and never retried.
- *Gateway, decline classification* (`OtaAp::classify_decline`, run when the
  declined window expires):
  - The gateway keeps every axis' latest DeviceInfo version and board, across
    sessions.
  - `declined` (final) only when that explains the decline: another board;
    the same version without `force`; or the axis is newer and
    `allow_downgrades` is off.
  - Everything else is `client_failed` (retryable): the axis is older, `force`
    was on (served `Version ""` always installs), the version is unknown
    (prefer the retry), or the axis is newer with downgrades allowed.
  - The declined window is now 25 s from the *latest* JSON fetch (was 15 s
    from the first), to cover a ≥ 0.4.9 axis' own retries.
- *Plugin* (`GatewayOtaCoordinator.Decide`, the only place the policy runs):
  - Every failure is retried, unknown codes too, `RetryCount = 2` times
    (3 attempts). Each retry goes through the gateway queue, so the stagger
    holds.
  - Then a **final round**: once every other axis is done, each axis still
    failed gets one more pass. A transient problem never blocks the batch,
    and timing luck isn't decisive. An offline axis that already waited its
    30 s also gets this one last look.
  - Final at once: `declined` (expected, as classified above) and a **second**
    `rolled_back` on the same axis.
  - `declined` or `client_failed` for an axis whose fresh DeviceInfo already
    shows the gateway's version counts as up to date. It says "Updated" if an
    earlier attempt reached `DOWNLOAD_DONE`.
  - Rows show the attempt ("Retry 1/2: <reason>", then "[retry 1/2] Joining…",
    "[final round] …"). The log keeps each attempt's reason ("Axis k attempt
    n/3 failed: …").
- *Session-loss recovery* (plugin; `MaxSessionRecoveries = 3` per run):
  - *Session ended under the run* (hard cap, `usb_host_gone` while the USB
    link stayed up, …): the axes in flight go back to the queue without
    counting an attempt, and their next request starts a new session. A
    `stopping` refusal meanwhile is re-asked every 3 s.
  - *Gateway lost* (USB port closed, or a DeviceInfo shows it rebooted): no
    requests until it is back. The plugin's auto-reconnect retries every 2 s,
    and the plugin asks for its DeviceInfo every 2 s while waiting.
  - *Gateway back* (DeviceInfo on the same version): the run continues with a
    new session. Axes that were rebooting into the new image are asked for
    their DeviceInfo first and are not reinstalled.
  - The run aborts as before, without a stop, if the link stays gone for
    `GatewayRecoveryWait = 60 s` or the gateway comes back on another version.
- *The gateway does not retry.* Only the plugin runs the retry policy; a
  failed axis stays failed on the gateway until the host requests it again.
  No proto change:
  `Message_size` stays 987.
- *Axis side, ≥ 0.4.9 axes only* (0.4.x can't change): in `OTA_CHECK` /
  `OTA_UPDATE`, a connection-level failure of the JSON GET (`HTTP_FAILED`) or
  of the firmware GET (HTTPClient's negative code) is retried up to 3 times,
  1 s apart, with a log line per attempt. Nothing is written before either
  GET, and `ESP32OTAPull` is otherwise unchanged. `WRITE_ERROR`/`MD5_ERROR`
  mid-transfer are left to the gateway/plugin retry. This also helps the
  household-WiFi path.

**Plugin: UI.**
- "Axes at once" combo box (1–4) under "Update axes from gateway",
  `DiyFfbPluginSettings.GatewayOtaBatchSize`, default 2, saved with the other
  OTA settings.
- Confirmation dialog with a batch > 1: "Up to N axes update at the same time.
  Their restarts are staggered by about 5 s, so they stop force feedback,
  reboot and re-home one after another."
- Progress rows update independently.

**Old gateway fallback.**
- Several axes at once only if the gateway's DeviceInfo has
  `OTA_AP_PARALLEL` (0.4.9+). A capability bit, not a version compare: the
  existing `SERVES_OTA_AP` check already pattern-matches on bits, and dev builds
  share version strings.
- Without the bit the run is batch 1 with no `parallel_axes` sent. A 0.4.8
  gateway would queue extra requests and serve them one by one, and the
  plugin's per-axis 90 s timeouts would expire on the queued ones. The log
  says so once.
- 0.4.7 and older are refused as in §7.3.

**Tests:**
- Native: `test_clamp_parallel_and_stations`, `test_batch_slots_and_stagger`,
  `test_relay_gate_online_wait`, `test_parallel_schedule_timing`,
  `test_parallel_failure_and_retry`, `test_parallel_offline_axis_waits`,
  `test_counters_overlapping_transfers`, `test_status_budget_parallel`, and
  for the decline classification `test_version_cmp`,
  `test_classify_decline`, `test_declined_window_restarts`. **107/107 pass**
  in 0.4.9; 105 since 0.4.11 (two tests of removed code dropped). The schedule simulation runs the real
  `Batch`/`relay_gate`/`step`/`AxisCounters` code.
- C# scratch harness: all scenarios pass (166 checks). The phase-2 set is
  updated to the new retry policy, plus:
  - 4 axes with batch 2 (two in flight, the next on each completion);
  - one failing mid-batch;
  - a retry while others are active;
  - an old gateway falling back to 1;
  - a late record;
  - a session end with two in flight;
  - an axis offline at start that is back after 10 s;
  - an axis that never comes back (reported after 30 s, others unaffected);
  - a 2 s drop before its turn, and a 2 s drop exactly at its turn;
  - a gateway `offline` failure retried;
  - **after a USB flash: axis 1 back after 2 s, axis 2 after 8 s, axis 3
    never → start at 30 s, 1 and 2 updated, 3 "offline: not updated"**; all
    back in time → start at 8 s;
  - all targets gone → no stop sent (after the final-round look);
  - retry policy:
    - an HTTP failure on the first try, then success;
    - JSON then no firmware → `client_failed` → retried;
    - `client_failed` after an earlier attempt installed → "Updated";
    - a genuine `declined` → final, no final round;
    - `rolled_back` once → retried, twice → final;
    - every failure → 3 attempts + final round;
    - a final round that recovers an axis;
    - a session lost mid-batch (`usb_host_gone`) → resumed;
    - gateway lost → resumed when it is back; gone for good → aborted after
      60 s; back on another version → aborted;
    - an axis that rebooted into the new image while the gateway was lost →
      not reinstalled;
    - the policy table.

**Build 0.4.9:**
- RAM 106,416 B (32.5 %), flash 1,265,257 B (37.9 %).
- The `.bin` is 1,291,728 B, header walk equal, MD5 `9b2fc17c…` =
  `update_info.json`.

**Bench procedure for the phase-4 exit criterion** (gateway on 0.4.9, 4 axes
on any 0.4.x, SimHub with this plugin, the gateway's UART0 on a terminal for
its log):
1. USB-flash the gateway with 0.4.9 and the follow-up checkbox on. The log
   shows "Waiting for axes 1, 2, 3, 4 on CAN…"; the dialog says "Up to 2 axes…
   staggered". Answer Yes.
2. *Default (batch 2):* UART0 shows `batch size 2`, `axis 1 told to fetch …
   (1 of 2 in flight)`, ~5 s later axis 2, then axes 3 and 4 as slots free.
   Expect ~65–75 s from the first relay to the last CONFIRMED, and reboots
   ≥ 5 s apart (the "download done" lines). Two progress bars move at once.
3. *Batch 4:* "Axes at once" = 4, "Reinstall same version" on, press "Update
   axes from gateway". Relays at ~0/5/10/15 s; **all 4 CONFIRMED within 60 s
   of the first relay**. Mid-run the UART0 log shows "(4 of 4 in flight)" on
   the last relay line and four progress bars move.
4. After each run, the gateway's DeviceInfo `reset_reason` must not be
   BROWNOUT and its uptime must exceed the run: no gateway resets. Note the
   download "KB/s" per axis at batch 4 vs 1 (flash-bound, should hardly drop).
5. *Offline:* unplug axis 3's CAN, start a run, re-plug after ~10 s. Its row
   shows "Offline on CAN, waiting…", the others proceed, and axis 3 updates
   once back. Leave it unplugged: after 30 s "Offline: not updated", the
   others unaffected.
6. *Offline at start:* "Axes at once" = 2, "Reinstall same version" on, an
   axis unplugged, press "Update axes from gateway" → the gateway logs
   `axis k is not online on CAN, waiting up to 30 s`.
7. *Retries:* reset one axis mid-download. Its row shows "Retry 1/2: …" and
   the axis updates on the next attempt; the log keeps the attempt's reason.
   Pull the gateway's USB for ~10 s mid-run: "Waiting for the gateway…", then
   the run resumes with a new session. The gateway itself logs only
   `axis k FAILED (…)`; the retry is the plugin's new request.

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
- **4 axes, batch 1 (sequential, v1): ~2–2.5 min.**
- **4 axes, batch 2 (phase-4 default): ~65–75 s.** Axes 1/2 start 5 s apart;
  each next one starts when a slot frees (~30 s per axis).
- **4 axes, batch 4: ~45–50 s.** Relays at 0/5/10/15 s (the stagger), the last
  axis is back ~30 s later. Joins and downloads overlap; the aggregate
  ~300 KB/s is far below what the AP can carry. The cost is up to 4×
  concurrent TX load on the gateway (§6.2), hence default 2 until measured.
- Native simulation with the per-axis model above (6 s join, 18 s download,
  6 s reboot, `test_parallel_schedule_timing`): batch 1 120.4 s, batch 2
  65.2 s, batch 4 45.1 s; reboots ≥ 5 s apart in every case.
- An axis that is off CAN when its turn comes adds up to 30 s for itself
  only; the others go ahead (§7.4).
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
| **1** | Gateway: image verify/MD5/mmap, SoftAP (channel pick, TX power, random creds), own HTTP server, `AXES_FROM_GATEWAY` handling + relay, session timeouts. Debug serial command to trigger (§3.6; removed in 0.4.11) — **done in 0.4.7, compile + native tests only. Basic path confirmed on hardware 2026-12-18: axes updated from the gateway after a USB flash; one briefly-offline axis was skipped → fixed in phase 4. Hardware test still deferred for: fault injection, rollback, download time measurement** | One unchanged 0.4.5 axis updates from the gateway on the bench; MD5/length check; download time measured |
| **2** | Proto (§7.1) + plugin: coordinator mode, `OtaSessionStatus` progress, source choice, USB Flash dialog checkbox, confirmation dialog (§7.3) — **done in 0.4.8, build + native tests only. Basic path confirmed on hardware 2026-12-18: axes updated from the gateway after a USB flash; one briefly-offline axis was skipped → fixed in phase 4. Hardware test still deferred for: fault injection, rollback, download time measurement** | From SimHub: USB-flash the gateway → all axes updated one by one → every DeviceInfo equals the gateway's; an old gateway is reported within 3 s |
| **3** | Rig validation + fault injection table | All rows pass; RSSI at the rig logged; no gateway brown-out (reset_reason) across 10 full runs |
| **4** | Parallel serving (≤ max connections), concurrent requests; plus the user's offline-axis fix (§7.4) — **done in 0.4.9, build + native tests only; hardware test deferred** | 4 axes in ≤ 60 s without gateway resets |
| **5** | Docs (`ESP32/ARCHITECTURE.md`), UI makes "From gateway" the default — **done in the plugin + docs, no firmware change (still 0.4.11)**. OTA tab reordered (§12) | — |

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
- **Batch size**: phase 4 defaults to 2 (decided), configurable 1–4;
  raise the default only after phase 3 measures no gateway brown-outs at 4.
- ~~HTTP workers at batch 4~~: resolved, 5 workers (4 + 1 spare), so a full
  batch no longer refuses a retry's JSON fetch or a stale connection.
- **Retry policy** (user report, §7.4): every failure is retried twice plus
  a final round. Only an expected `declined` and a second `rolled_back` are
  final. The gateway's decline classification depends on the axis' last
  DeviceInfo; one it never saw is treated as `client_failed` (bounded by the
  retries). A gateway that is lost is waited for (60 s, ≤ 3 recoveries per
  run). An axis that rolls back once is retried, so a bad image is installed
  twice on it before the run gives up.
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

## 12. Status (2026-12-19, firmware 0.4.11)

**Phase 5, as implemented** (plugin + docs only):
- *OTA tab order.* Before: household-WiFi settings and "Begin OTA Update",
  then "USB Flash...", then "Update axes from gateway". Now:
  1. "Firmware update" with a one-line recommended flow;
  2. "1. Flash the gateway over USB" (USB Flash...);
  3. "2. Update the axes from the gateway" (unchanged controls, orange
     highlight, batch, reinstall, progress rows);
  4. "Other update methods: household WiFi OTA (fallback)", a collapsed
     expander holding the old household section with its function unchanged.
- The old-gateway message now points at "Other update methods".
  `OtaSelectionDialog` is unchanged: it was always only the household path
  (§7.3).
- Docs: `ESP32/ARCHITECTURE.md` › Firmware Updates (the three paths, self-test
  and rollback, AP session, DTR host detection, DeviceInfo). Short user
  pointers in `ESP32/README.md` and `ESP32/BUILD.md`.

**Confirmed on hardware:**
- 2026-12-18: axes updated from the gateway after a USB flash with the
  follow-up checkbox (gateway 0.4.8). One briefly-offline axis was skipped,
  which led to the phase-4 offline wait.
- The HTTP-failure retry hole was found on hardware too (§7.4). Its fixes
  (plugin retry policy, gateway decline classification, axis GET retries) are
  build + native/harness tested only.
- **2026-12-26: six axes updated from the gateway to 0.4.15** (gateway
  USB-flashed first). Evidence from the DeviceInfo log lines after the run:
  - all six axes report v0.4.15, reset reason SW, same uptime: the AP
    distribution worked end to end with six axes;
  - none reports `rolled_back`: the phase-0 self-test confirmed the new image on
    every axis (VALID path; a provoked rollback is still untested);
  - the gateway (reset reason USB = the flash, up longer than the session) did
    not brown out during the session; its heap low-water mark was 100 KB
    (194 KB free afterwards, largest block 95 KB), i.e. the AP session costs
    ~90 KB at peak. Axes: 188 KB free, 143 KB largest block (no PSRAM on the
    ESP32-S3-MINI-1U-N8).

**Still pending (not tested on hardware):**
- Phase 3: rig validation with RSSI logging per axis, and the whole
  fault-injection table (§9). The wrong-MD5 / board-string debug flags don't
  exist yet.
- Phase 0 rollback on hardware: a panicking OTA image rolls back and
  `rolled_back` is reported. A good image turns `VALID` after ~10 s.
- The download time (estimate 17–20 s per axis, §8) has not been measured.
- Phase 4 at batch 4: "4 axes in ≤ 60 s", plus a check that the gateway has
  no brown-out (`reset_reason`) across runs. Until then the default stays 2.
- **Torque off during OTA (§6.1): implemented in 0.4.12.** The gap was found
  while writing the phase-5 docs. `on_ota_state_change`
  ([Main.cpp](../../ESP32/src/Main.cpp)) now also calls `servo->disable()` when
  OTA starts; if OTA ends without a reboot it re-enables and re-homes
  (`servo->home()`), because the control may have moved while unpowered. Not
  yet seen on hardware. Axes on ≤ 0.4.11 still hold position until the reboot.
