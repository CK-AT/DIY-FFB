# Plan 32 — Debug streaming: per-loop axis signals through the gateway to the plugin

Stream axis signals live, at up to the axis loop rate (1 kHz), from an axis over
CAN through the gateway to the SimHub plugin. Use them for filter design (load
cell noise and lag), oscillation analysis and tuning. The plugin writes them to
CSV.

Two per-axis debug controls, as the user suggested:

- **"full rate"**: force the existing `FORCE_AND_POSITION` broadcast to 1 kHz,
  whether or not the axis is linked;
- **"raw load cell"**: one extra 8-byte CAN frame per loop with the unfiltered
  load-cell value, the Kalman output, a sequence counter and the loop runtime.

The gateway pairs the two frames per loop, packs 20 samples into one binary
protobuf message and sends it over USB.

**Related:**
- [Plan 31 §10](31_gateway_ota_distribution.md): CAN IDs `0x480–0x4AF` are reserved for the CAN firmware-transfer fallback.
- [Plan 30 §10.1](30_input_controller.md): nanopb static-union concern; `Message_size` must stay 987.
- Commit 4d2d76cf: plugin UI threading rules (latest-value slots, timer-drained, no `Dispatcher.Invoke` from reader threads).

**Status:** decided, 2026-12-26. Phase 0 implemented in firmware 0.4.16 and
measured on hardware (§5.1). **Phases 1-3 implemented 2026-12-27 in firmware
0.4.23 + plugin (build + native tests only; bench tests §8 pending), see §4.6.**
One stream at a time (user decision 2026-12-27, replaces "at most 2" below).

**Decisions (user, 2026-12-26; the open questions in §10 are answered as proposed):**
- "raw" = the load-cell value **before** spike rejection and the median-of-3
  (`last_unfiltered_kg()`); no second frame type for the after-median value;
- at most **2** streaming axes, and a **70 %** worst-case bus-load ceiling;
- **CSV only** in v1, no live plot;
- the dead `RTDebugOutput` text path is **removed**; `CycleTimer` goes to
  local-only log output.

---

## 1. Why, and what exists today

### 1.1 The text debug path is dead code

The text path in the firmware does not run at all, so nothing needs to be
"replaced":

| Piece | Where | Finding |
|---|---|---|
| `DEBUG_INFO_0_*` bits | [Main.cpp:4-11](../../ESP32/src/Main.cpp#L4) | all 8 bits defined |
| `debug_flags` variable | [Main.cpp:52](../../ESP32/src/Main.cpp#L52), set at [Main.cpp:743-745](../../ESP32/src/Main.cpp#L743) | `uint8_t`; the proto field is `uint32 debug_flags = 6` but `AxisAction.* int_size:IS_8` ([diy_ffb_protocol.options](../../proto/diy_ffb_protocol.options)) makes it `uint8_t` in C (generated `diy_ffb_protocol.pb.h:639`) |
| Load-cell debug block | [Main.cpp:697-706](../../ESP32/src/Main.cpp#L697) | 9 floats every 20th loop (50 Hz) via `RTDebugOutput<9>::offer_data` |
| `RTDebugOutput::offer_data` | [RTDebugOutput.h:25-35](../../ESP32/include/RTDebugOutput.h#L25) | returns at once if `_queue_data == nullptr` |
| `_queue_data` | [RTDebugOutput.cpp:4](../../ESP32/src/RTDebugOutput.cpp#L4) | `nullptr`; only `RTDebugOutputService`'s constructor creates the queue, and the only instance is commented out ([CommManager.cpp:17](../../ESP32/src/CommManager.cpp#L17)) |
| `RTDebugOutputService::pump` | [RTDebugOutput.h:47-53](../../ESP32/include/RTDebugOutput.h#L47) | would print `Serial.printf` to the **local** USB, not through LogOutput/CAN |
| Plugin | — | there is no code outside the generated `DiyFfbProtocol.cs` that sends `DebugFlags` |

`CycleTimer` ([CycleTimer.h:10,40](../../ESP32/include/CycleTimer.h#L10)) uses
the same dead `RTDebugOutput`, so **`DEBUG_INFO_0_CYCLE_TIMER` prints nothing
either**. The bench procedure (§8) needs loop timing, so this plan carries it in
the stream (§2.3) and also revives it locally (phase 0).

If a local build did route these lines through `LogOutput`, each 9-value sample
would be 9 ISO-TP log messages of up to 140 B ([options](../../proto/diy_ffb_protocol.options)
`*LogMessage.msg max_length:140`). At 50 Hz that is about 450 multi-frame
transfers per second, while the log queue holds 20 lines
([LogOutput.h:48](../../ESP32/include/LogOutput.h#L48)). Text is the wrong format
for this data at any rate.

### 1.2 What can be reused

- **`FORCE_AND_POSITION` frames.** Every axis sends ID `0x100 + (0 << 4) + axis`,
  with 8 B = `{float f_contact_point, float x_contact_point}`
  ([CANManager.cpp:623-639](../../ESP32/src/CANManager.cpp#L623)), from the pedal loop
  ([Main.cpp:708](../../ESP32/src/Main.cpp#L708)). [CommManager.cpp:1006-1017](../../ESP32/src/CommManager.cpp#L1006)
  sends every loop only when `_force_pos_full_rate` is set; otherwise every 10th
  (`k_force_pos_decimation`, [CommManager.cpp:84](../../ESP32/src/CommManager.cpp#L84)), i.e. 100 Hz.
  `_force_pos_full_rate = has_multiple_linked_axes(...)` is set in
  [CommManager.cpp:985-988](../../ESP32/src/CommManager.cpp#L985) (the helper is at line 100).
  So **1 kHz only for axes of a function with ≥ 2 linked axes**.
- **The gateway already receives them.** They go into `axis_states[]`
  ([CANManager.cpp:343-359](../../ESP32/src/CANManager.cpp#L343)), which feed the 10 ms `AxisState`
  messages to the host ([CommManager.cpp:137-148](../../ESP32/src/CommManager.cpp#L137)).
- **The loop.** The physics task (prio 10, core 1, [Main.cpp:481](../../ESP32/src/Main.cpp#L481)) is
  woken by the ADS1256 DRDY interrupt ([Main.cpp:493](../../ESP32/src/Main.cpp#L493), [607](../../ESP32/src/Main.cpp#L607)).
  The ADC runs at 1000 SPS ([Main.h:40](../../ESP32/include/Main.h#L40)), so the loop period is the
  ADC's 1 ms.

### 1.3 What "raw" means today

`load_cell->get_reading_kg()` ([Main.cpp:622](../../ESP32/src/Main.cpp#L622)) is **not
raw**. [LoadCell.cpp:120-126](../../ESP32/src/LoadCell.cpp#L120) subtracts the zero
point and then runs `filter_reading()`
([LoadCell.cpp:185-217](../../ESP32/src/LoadCell.cpp#L185)): spike rejection at
max(4σ, 0.5 kg), then a median of 3. The Kalman filter
([Main.cpp:636-650](../../ESP32/src/Main.cpp#L636)) runs on top of that. A filter study
needs the value before both stages. So the axis must keep the pre-filter value:
add `float LoadCellAds1256::last_unfiltered_kg()` and set it in
`try_get_reading_kg` (one store).

---

## 2. Axis side

### 2.1 Control: a new `AxisAction` oneof member, not `debug_flags` bits

```proto
message DebugStreamRequest {
  bool full_rate = 1;      // FORCE_AND_POSITION every loop, linked or not
  bool raw_load_cell = 2;  // extra 0x780+axis frame every loop (§3)
  uint32 lease_ms = 3;     // 0 = default 5000; clamped 1000..10000. Both flags false = stop.
}
// in AxisAction.action:
    DebugStreamRequest debug_stream = 10;
```
Options: `DebugStreamRequest.lease_ms int_size:IS_16`. `AxisAction_size` grows
from 6 B to about 12 B.

Why not `debug_flags`:
1. **No room.** In C it is `uint8_t` (IS_8), and all 8 bits are defined
   ([Main.cpp:4-11](../../ESP32/src/Main.cpp#L4)). Widening it to IS_32 is
   wire-compatible, but older firmware would silently truncate the bits.
2. **No lease.** `debug_flags` sets the whole word and never times out
   ([Main.cpp:744](../../ESP32/src/Main.cpp#L744)). A stream that keeps running
   after a plugin crash loads the bus for every axis until reboot.
3. **Safe on old firmware.** An old nanopb decoder skips unknown field 10, leaves
   `which_action` = 0 and hits `default:`, so nothing happens. An old gateway
   forwards the raw bytes unchanged ([CommManager.cpp:795-798](../../ESP32/src/CommManager.cpp#L795)).
4. **Capability-gated.** Add a new `DEVICE_CAPABILITY_DEBUG_STREAM = 8` in
   `DeviceInfo.capabilities`, on both gateway and axis. The plugin shows the
   panel only when the gateway and the target axis both report it.

The request is handled in `CommManager` (it owns the force/position rate), not in
`Main.cpp`'s `on_axis_action`. `CommManager` exposes `debug_raw_enabled()` to the
pedal loop.

### 2.2 Lease and fallback

| Event | Axis | Gateway |
|---|---|---|
| request with a flag set | grant; `deadline = now + lease_ms` | admission check (§4.3); forward or refuse |
| plugin renews (every **2 s**) | extend the deadline | extend its own copy |
| deadline passes (**5 s** default) | clear both flags; one `LogOutput` line | free the relay slot |
| both flags false | stop at once | free the slot |
| USB host gone (`DiyUsb::host_connected()` falls, [CommManager.cpp:170-178](../../ESP32/src/CommManager.cpp#L170)) | — | send stop to all streaming axes at once |
| gateway offline (200 ms ping timeout, [CANManager.cpp:507-513](../../ESP32/src/CANManager.cpp#L507)) | stop | — |
| OTA session starts | stop | stop all, refuse new requests until it ends |
| reboot | RAM only, so off | off |

This mirrors the InputController stream, where START_STREAM doubles as the
keep-alive ([diy_input_controller.proto:278](../../proto/diy_input_controller.proto#L278)).
The lease lives **on the axis**, because the axis is what loads the bus. It must
expire even if the gateway is dead.

The full-rate override is a separate flag:
`send every loop = _force_pos_full_rate || _debug_full_rate`. That way
`refresh_force_pos_rate()` (called on every FunctionConfig,
[CommManager.cpp:741](../../ESP32/src/CommManager.cpp#L741)) cannot clear a debug
stream, and the stream cannot change the linked-axis behaviour.

### 2.3 Sending the raw frame from the pedal loop

The frame is sent right **after** `comm_manager.send_force_and_position()`
([Main.cpp:708](../../ESP32/src/Main.cpp#L708)), in the same iteration:

```cpp
if (comm_manager.debug_raw_enabled()) {
    float raw = load_cell->last_unfiltered_kg();
    if (axis_cfg->b_loadcell_inverted) raw = -raw;  // same sign as Main.cpp:629
    comm_manager.send_debug_raw(raw, filtered_reading, prev_loop_runtime_us);
}
```
`prev_loop_runtime_us` is measured with `esp_timer_get_time()` from the wake-up
([Main.cpp:607](../../ESP32/src/Main.cpp#L607)) to the end of the previous
iteration. It costs two timer reads per loop, always on. Rules in
`send_debug_raw` (§7): non-blocking, skip when the TX queue holds more than the
F&P frame just queued, count skips.

---

## 3. CAN frame for "raw load cell"

### 3.1 ID: `0x780 + axis_index`, with `0x780–0x7BF` reserved for debug

| Range | Use | Source |
|---|---|---|
| `0x0F0` | DDS sync (gateway, 100 Hz; also liveness) | [CANManager.cpp:178](../../ESP32/src/CANManager.cpp#L178) |
| `0x1xx` | HS axis frames (F&P) | [CANManager.cpp:629](../../ESP32/src/CANManager.cpp#L629) |
| `0x2xx` | FFB frames (gateway → primary axis) | [CANManager.cpp:921-961](../../ESP32/src/CANManager.cpp#L921) |
| `0x3xx` | LS axis frames (limits, function ID, every 2 s) | [CANManager.cpp:599-600](../../ESP32/src/CANManager.cpp#L599), [687](../../ESP32/src/CANManager.cpp#L687), [706](../../ESP32/src/CANManager.cpp#L706) |
| `0x480–0x4AF` | reserved: Plan 31 §10 CAN OTA fallback | plan only |
| `0x700–0x73F` | ISO-TP config / log links | [CANManager.cpp:550-558](../../ESP32/src/CANManager.cpp#L550) |
| **`0x780–0x7BF`** | **new: debug, `0x780 + (type << 4) + axis`; type 0 = RAW_LOAD_CELL** | this plan |
| `0x7FE` | gateway ping, 10 Hz | [CANManager.cpp:876-888](../../ESP32/src/CANManager.cpp#L876) |

Why so high: in CAN arbitration the lower ID wins, and debug data is the
least important traffic on the bus. At `0x78x` it loses to everything except
the 10 Hz ping:
- F&P, DDS and FFB frames win;
- **ISO-TP wins**, so config uploads and log replies still go through during a
  stream. A `0x5xx` ID would beat ISO-TP.

The ping losing is harmless. `0x0F0` DDS sync also marks the gateway alive
([CANManager.cpp:641-646](../../ESP32/src/CANManager.cpp#L641)), and it wins
over everything.

No existing receiver matches `0x78x`:
- the axes check exact `0x700+own` and `0x720+own` ([CANManager.cpp:746-749](../../ESP32/src/CANManager.cpp#L746));
- the ping check is exact `0x7FE` ([582](../../ESP32/src/CANManager.cpp#L582));
- the gateway masks `0xFF0` for `0x710`/`0x730` ([891-899](../../ESP32/src/CANManager.cpp#L891)).

So old firmware drops these frames after a few compares.

### 3.2 Layout (8 bytes, little-endian)

| Byte | Field | Type | Scale / meaning |
|---|---|---|---|
| 0 | `seq` | uint8 | +1 per loop while raw is on; the gateway unwraps it |
| 1–3 | `raw` | int24 | unfiltered load cell, zero-subtracted, sign-corrected, **0.1 g per LSB**, range ±838.8 kg; saturates at ±0x7FFFFF |
| 4–6 | `kalman` | int24 | `filtered_reading` (Kalman or `filter_none` output), same scale |
| 7 | `loop_us` | uint8 | previous iteration's runtime in **4 µs** units (0–1020 µs, 255 = ≥ 1020) |

Why kg at a fixed 0.1 g, not ADC counts:
- `readCurrentChannel()` already returns kg (ADS1256.cpp:114-120), and one RDATA
  per DRDY leaves no separate count to read.
- With the defaults (200 kg, 2.5 V × 2 mV/V = 5 mV full scale,
  [Main.h:46-48](../../ESP32/include/Main.h#L46)) at PGA 64, the input range is
  ±78.1 mV / 2²³ = 9.3 nV per count, i.e. **0.37 g per ADC count**. 0.1 g is
  4× finer than one count, so nothing is lost. A 50 kg cell is 0.09 g per count,
  about one LSB.
- The scale is fixed, so the plugin decodes it without `f_max_loadcell`
  ([ConfigManager.cpp:31](../../ESP32/src/ConfigManager.cpp#L31): 200 kg × 9.81)
  or the conversion factor.
- int16 would cap the range at ±3.3 kg at 0.1 g, or the resolution at 6 g for a
  200 kg range. That is above the expected noise floor (a few grams RMS), which
  is the very thing being measured.

An 8-bit seq wraps every 256 ms. The gateway unwraps it with its own receive
time: a gap longer than 128 ms is reported as "long gap, count estimated from
time" (§4.1).

Not in the frame: the median/spike-stage output. It can be recomputed offline
from `raw` (the threshold needs σ, so the CSV header logs the variance
estimate). If that is not good enough, a second type, `0x790+axis`
"FILTER_STAGES", fits the reserved range (§10).

---

## 4. Gateway relay

### 4.1 Pairing and batching (`DebugRelay`, a new native-testable class)

An axis queues F&P **before** raw in the same loop, and its TWAI TX queue is
FIFO. So at the gateway, raw frame *n* of axis *a* always follows F&P *n* of
axis *a*. On each raw frame the gateway emits one record, using the latest F&P
of that axis.

Record (16 B, little-endian):

| Off | Field | |
|---|---|---|
| 0 | `raw` int24 | copied |
| 3 | `kalman` int24 | copied |
| 6 | `loop_us` uint8 | copied |
| 7 | `flags` uint8 | bit0 raw valid · bit1 F&P fresh (one arrived since the previous record) · bit2 seq synthetic · bit3 raw saturated |
| 8 | `f_contact_point` float, N | from F&P |
| 12 | `x_contact_point` float, mm | from F&P |

- **Full rate without raw:** one record per F&P frame, raw invalid, seq
  synthetic (gateway counter). Gaps then show only as gateway RX overruns
  (`rx_missed`, §4.4), not per sample. For filter work, use both flags.
- **Batches hold consecutive seqs only.** A gap closes the batch early, so
  `seq = first_seq + index` holds exactly and the plugin's gap detector is one
  compare.
- **Batch size 20 records (20 ms at 1 kHz).** A partial batch is flushed after
  40 ms.

```proto
message DebugSampleBatch {
  AxisID axis_id = 1;
  uint32 first_seq = 2;         // unwrapped by the gateway
  uint32 sample_period_us = 3;  // nominal, 1000
  uint32 gateway_time_us = 4;   // gateway micros() when the first record arrived
  uint32 lost_samples = 5;      // cumulative seq gaps seen by the gateway
  uint32 dropped_batches = 6;   // cumulative, USB back-pressure (§4.2)
  uint32 format = 7;            // 1 = 16-byte record above
  bytes samples = 8;            // n × 16 B
}
// Message.payload: DebugSampleBatch debug_sample_batch = 16;
```
Options: `DebugSampleBatch.samples max_size:320`, `axis_id`/`format`
`int_size:IS_8`. Encoded size: about 354 B. **`Message_size` stays 987**:
`FunctionConfig_size` = 984 is still the largest member, and the static union
does not grow.

### 4.2 Threads, back-pressure and USB budget

The relay must never write to USB from the CAN read path. On the gateway, CAN
is drained by `CommManager::process()` from the 1 ms `CommManagerTask`
([CommManager.cpp:127-135](../../ESP32/src/CommManager.cpp#L127),
[CommManager.h:153-158](../../ESP32/include/CommManager.h#L153)). It reads at
most 40 frames per call into a 40-deep RX queue
([CANManager.cpp:549](../../ESP32/src/CANManager.cpp#L549), [404-433](../../ESP32/src/CANManager.cpp#L404)).
Two facts about `FrameStream::send` matter here:
- **It blocks.** One CDC write moves about 128 B, and `write_all` yields 1 tick
  between chunks ([DiyFrameStream.cpp:26-53](../../firmware_libs/DiyFraming/src/DiyFrameStream.cpp#L26)).
  A 360 B batch therefore takes about 3 ms, and a stalled host up to 20 ms
  ([DiyFrameStream.h:40](../../firmware_libs/DiyFraming/src/DiyFrameStream.h#L40)).
- **At 6 frames/ms, a 40-frame RX queue overflows in under 7 ms.**

Design:
- The CAN path calls `relay.on_fp()` / `relay.on_raw()`. These are O(1): a
  memcpy into the current batch, no locks held across I/O.
- Per streaming axis there is a **ring of 8 batches** (160 ms). Full batches are
  published with a spinlock-protected index. When the ring is full, the oldest
  batch is overwritten and `dropped_batches` is incremented.
- A new **`DebugRelayTask`** (core 0, prio 1, 4 KB stack) blocks on a task
  notification. It sends **one batch per mutex acquisition** through a static
  `Message` (never on the stack, see Plan 30 §10.1), then yields. Other senders
  wait at most 2 ticks for the mutex
  ([SerialManager.cpp:50](../../ESP32/src/SerialManager.cpp#L50)). Holding it for
  ~3 ms can make them drop a frame. That is harmless for the 10 ms
  `AxisState`/`GatewayState` stream (latest-value), but not for config replies,
  so phase 2 measures `FrameStream::dropped_frames()`/`cut_frames()` (§4.4). If
  they move, give non-state messages a 10-tick wait.

USB budget, framed bytes (CRC + COBS + delimiter):

| Traffic | Size | Rate | KB/s |
|---|---|---|---|
| `AxisState` × 6 axes | ~18 B | 100/s each | 10.8 |
| `GatewayState` | ~15 B | 100/s | 1.5 |
| `DebugSampleBatch`, 1 axis | ~362 B | 50/s | 18.1 |
| **2 streaming axes, total** | | | **~48.5** |

The practical ceiling of the current writer is about 128 B per 1 ms tick,
~128 KB/s, so two streams use ~38 % of it. Raising
`CONFIG_TINYUSB_CDC_TX_BUFSIZE` is an option if phase 2 shows drops; not planned.

Gateway cost:
- **RAM:** 2 slots × 8 × 336 B ≈ 5.4 KB + 4 KB stack + one static `Message`
  (~1–1.5 KB, check `sizeof`), about **11 KB**. The reserve is ~194 KB free, with
  a 100 KB low-water mark during an OTA AP session (DeviceInfo, 0.4.15). Streaming
  and OTA are mutually exclusive anyway (§2.2).
- **CPU:** ~2 k frame copies per second plus 100 protobuf encodes per second,
  well under 1 % of a core.

### 4.3 Admission control

The gateway forwards a start request only if:
1. fewer than **2** axes are streaming (`MAX_DEBUG_STREAMS = 2`, which also sizes
   the relay slots); and
2. the measured worst-case bus load (§5, phase 0 counters, last 2 s) plus this
   request's increment stays **≤ 70 %**. The increment is +900 frames/s for
   full rate on an unlinked axis, +1000 for raw.

A refusal is reported as a `GatewayLogMessage` and in `CanBusStats.debug_refused_axes`.

### 4.4 Phase 0: measure the bus first (`CanBusStats`, 1 Hz)

The stats go in a **new 1 Hz message**:
- not in `GatewayState`, which goes out every 10 ms
  ([CommManager.cpp:137-148](../../ESP32/src/CommManager.cpp#L137)), so 99 of 100
  copies would be wasted;
- not as a log line, which the plugin cannot parse.

```proto
message CanBusStats {
  GatewayID gateway_id = 1;
  uint32 interval_ms = 2;
  uint32 hs_axis_frames = 3;    // 0x1xx received
  uint32 ffb_frames = 4;        // 0x2xx sent by the gateway
  uint32 ls_axis_frames = 5;    // 0x3xx
  uint32 isotp_frames = 6;      // 0x7xx rx + tx
  uint32 debug_frames = 7;      // 0x78x
  uint32 other_frames = 8;      // own 0x0F0/0x7FE tx, unknown IDs
  uint32 load_worst_permille = 9;  // §5 formula, worst-case stuffing
  uint32 rx_missed = 10;        // twai_status_info rx_missed_count delta
  uint32 tx_dropped = 11;       // own writeFrame refusals (tx_err_cnt delta)
  uint32 arb_lost = 12;
  uint32 usb_dropped_frames = 13;  // FrameStream dropped + cut, delta
  uint32 debug_axes = 14;       // bitmask of granted streams
  uint32 debug_refused_axes = 15;
  repeated uint32 hs_frames_per_axis = 16;  // max_count MAX_AXES_COUNT
}
// Message.payload: CanBusStats can_bus_stats = 17;
```

TWAI does not receive its own frames, so the gateway counts its own TX
(DDS, ping, FFB, ISO-TP) at `writeFrame`. Phase 0 also points `CycleTimer` at
`LogOutput::printf_local` (local USB only, never CAN), so the axis loop runtime
can be read before streaming exists.

### 4.5 Phase 0 as built (0.4.16) and how to get the numbers

**Firmware.**
- `ESP32/include/BusStats.h` (pure, native-tested in `test_bus_stats_native`):
  ID classification, per-frame bit time from the DLC (`47 + 8n` nominal,
  `+ ⌊(33 + 8n) / 4⌋` stuff bits worst case, so 111/135 bits at 8 B and 47/55
  for the 0-byte ping), the load formula, and `Counters`: relaxed atomic adds
  per frame, `take()` swaps every counter with 0 (snapshot and reset).
  The namespace is `BusStats` because nanopb already defines a global
  `CanBusStats` struct.
- `CANManager`: every received frame is counted in `process()` (gateway only, so
  the axes' physics loops pay nothing); every own transmission goes through a
  new `write_frame()` helper or, for ISO-TP, the `isotp_user_send_can` shim.
  `take_bus_stats()` adds the TWAI driver counters as deltas
  (`twai_get_status_info()`: a spinlock-protected struct copy, no blocking).
  A counter that goes backwards (driver reinstalled by `restart()`/`recover()`)
  counts from 0.
- `CommManager::update_can_bus_stats()`: snapshot every 1 s on
  `CommManagerTask`, sent only while `DiyUsb::host_connected()`. It reuses
  `_state_message`, so no second `Message` sits on the stack.
- `CycleTimer` prints via `LogOutput::printf_local`: runtime avg/max and period
  avg over 1000 loops. It shows on the axis's **own** USB only (never over CAN).
  It is still gated by `DEBUG_INFO_0_CYCLE_TIMER`, and **the plugin has no
  control for `debug_flags`**, so it can't be switched on from the UI yet.
  Phase 1's `loop_us` byte covers the streaming axis; a non-streaming axis needs
  that control or a temporary build with the bit preset.
- `RTDebugOutput` itself stays until phase 4, as scheduled (only `CycleTimer`
  was moved off it).

**Deviations from the §4.4 message** (`Message` field 17, `CanBusStats_size`
226 B, `Message_size` still 987):
- `other_frames` means unknown IDs only. Own DDS sync and ping have their own
  fields, `dds_frames` = 18 and `ping_frames` = 19.
- Added fields:
  - 17 `load_nominal_permille`;
  - 20 `own_tx_frames` and 21 `isotp_tx_frames`, the gateway's own load;
  - 22 `bus_errors`, 23 `rx_overrun` (hardware FIFO, unlike `rx_missed`, which
    is the driver queue), 24 `tx_failed`;
  - 25 `rx_drain_max`: the most frames read in one `process()` call, where 40
    is the per-call cap;
  - 26 `rx_poll_gap_max_us`: the longest gap between CAN polls. It measures the
    §10 risk directly;
  - 27/28 `tec`/`rec`.
- `tx_dropped` counts every own frame the full TX queue refused, ISO-TP
  included, rather than the `tx_err_cnt` delta, which misses ISO-TP.
- `hs_frames_per_axis` has 8 entries (`MAX_AXES_COUNT` = 8), always sent.
- The §5 table's nominal load for scenario A (29.9 %) is 29.8 % by the
  formula; the worst-case figures match.

**Plugin.** The System tab's Gateway column has a **CAN Bus** block. It
shows the worst/nominal load, frames/s total and per class, HS frames/s per
axis, and the max poll gap and drain. Below that is one line with the non-zero
problem counters: orange-red for lost frames, orange for bus errors or load
above 70 %. A warning goes to the log right away when the load passes 70 % or
frames are lost, then at most every 30 s while it lasts. **Copy** puts the
latest interval, the highest-load interval of the session, and the session
totals on the clipboard as text.

**Steps for the user to collect the numbers:**
1. Flash 0.4.16 to the gateway. The axes don't need it for the stats; they can
   follow later with "Update axes from gateway". Install the plugin DLL,
   restart SimHub and connect the gateway.
2. Check that the **CAN Bus** block in System → Gateway updates every second.
3. Idle, 60 s: press **Copy** and paste the text (bench #1 baseline).
4. Start a sim session with FFB active (the flight/heli profile you normally
   use), fly for at least 2 minutes with active control inputs, then press
   **Copy** and paste it. The "peak" section is the worst second of that run.
   `ffb_frames` gives the real FFB rate that §5 assumes to be 180/s.
5. If possible, also upload a function config during the session and copy
   again. That shows an ISO-TP burst on top of the FFB load.
6. Report any warning lines from the log (`CAN: load ...`).

After that, update the §5 table and the phase 0 exit criteria.

### 4.6 Phases 1-3 as built (firmware 0.4.23, 2026-12-27)

**Changes against the text above (they win):**
- **One stream at a time** (user, 2026-12-27). `DebugStream::kMaxStreams = 1`,
  the relay has one slot. A start request for a second axis is **refused**
  (not replaced): gateway log line "axis N refused: axis M is streaming", bit in
  `CanBusStats.debug_refused_axes`, and the plugin stops its recording. The
  70 % check stays as a safety net. Scenarios D/E of §5 no longer exist.
- **The loop runs at 1041 Hz** (0.4.18 fixed the ADC restart; ADS1256 DRATE 1000
  = 1041.7 SPS, period 960 µs). A stream is ~1042 frames/s; full rate on an
  unlinked axis adds ~938 F&P/s (1042 − 104). `sample_period_us` = 960.
- **Proto numbers:** `AxisAction.debug_stream = 11` (10 is `report_loop_timing`),
  `Message.debug_sample_batch = 16`, `DEVICE_CAPABILITY_DEBUG_STREAM = 8`.
  `AxisAction_size` 13, `DebugSampleBatch_size` 359, **`Message_size` still 987**.
  Batch stays at 20 records (320 B), no reduction was needed.
- **`loop_us`** is the previous iteration's `t_loop0 → t_loop_end` (the same span
  as the "Loop" report's `tot`), from the existing loop diagnostics; no new timer.
- **Admission load increment** uses the measured HS rate of the requested axis
  from the last `CanBusStats` second: `frames = (full_rate ? max(0, 1042 − hs) : 0)
  + (raw ? 1042 : 0)`, × 135 bit. Raw on a linked axis = +14.1 %, full rate + raw on
  an unlinked axis = +26.7 % (31.8 % flight baseline → ~58.5 %). A renewal of the
  running stream is always granted.
- **No separate "Record" toggle:** Start = stream + CSV, Stop ends both (CSV only
  in v1 anyway). The panel is in the System tab's Gateway column (below CAN Bus),
  not in `AxisConfigControl`.
- `DebugRelayTask` stack is 6 KB (not 4): `send_message_to_host()` keeps a ~1 KB
  encode buffer on the stack. The relay's `Message` is a `CommManager` member.

**Firmware.**
- `ESP32/include/DebugStream.h` (pure, native-tested in `test_debug_stream_native`,
  24 tests): int24 codec at 0.1 g/LSB with saturation, the 8-byte frame, the
  axis lease (`DebugLease`: default 5 s, clamp 1–10 s, expiry exactly at the
  deadline), the 5 % skip guard, `DebugRelay` (pairing, seq unwrap incl. long-gap
  estimate from time, gap-closes-batch, 40 ms partial flush, ring of 8 with
  drop-oldest), and `admission_refusal()`.
- Axis: `LoadCellAds1256::last_unfiltered_kg()`; `CommManager` handles
  `AxisAction.debug_stream` (lease under a spinlock, mirrored into two volatiles
  the pedal loop reads), `send_force_and_position` sends every loop when
  `_force_pos_full_rate || _debug_full_rate`, `send_debug_raw()` right after F&P
  (skipped when `msgs_to_tx` > the F&P frame just queued; seq counts every loop).
  Stops: request, lease expiry, gateway offline, OTA, >5 % skipped in 1 s (drops
  raw only). Each start/stop/change is one log line with sent/skipped counts.
- `CANManager`: axes drop `0x780–0x7BF` right after `readFrame`; the gateway
  hands the streaming axis's F&P and raw frames to `CommManager::debug_sink`
  (filtered by a volatile axis index first, so other axes cost one compare).
- Gateway: admission in `gateway_debug_request()` (SerialManagerTask) before the
  raw AxisAction is forwarded; stops are always forwarded. `DebugRelayTask`
  (core 0, prio 1) ticks every 10 ms or on notify, sends one batch per FrameStream
  acquisition. Stops on DTR loss (sends a stop AxisAction to the axis), on OTA
  (STA or AP session), and frees its slot 1 s after its lease copy runs out.

**Plugin.** `DebugStreamRecorder.cs` (decode, counters with `Interlocked`, one
writer thread with a 64 KB `StreamWriter` flushed every second) and
`DiyFfbPluginUI.DebugStream.cs` (panel, lease renewal every 2 s on a
`System.Threading.Timer`; `WriteMessage` is serialised by `AsyncSerial`'s write
lock). CSV: `%LocalAppData%\DiyFfbPlugin\debug_streams\axis{N}_{yyyyMMdd_HHmmss}.csv`,
`#` header lines (time, axis, flags, gateway firmware, filter + noise scaling,
`f_max_loadcell`, inverted), then the §6.2 columns. `raw_kg`/`kalman_kg` are empty
for full-rate-only rows; `raw_valid` is `sat` when saturated; `gw_time_us` is the
batch's first-sample arrival time. The variance estimate is not in the header
(the firmware does not report it).

**Still open (hardware):** bench #2–#3 and #5–#8 of §8 (#4 is now "second axis is
refused"); the cost of `twai_get_status_info` per loop and of the RX early reject
(`loop_us` / "Report Loop Timing" before vs. during a stream); FrameStream
drops while batches hold the USB mutex (`usb_dropped_frames`).

---

## 5. Bus load budget

Standard 11-bit frame with 8 data bytes: 108 bits + 3 IFS = **111 bits
nominal**. The stuffed region (SOF…CRC) is 98 bits, so at most ⌊97/4⌋ = 24
stuff bits, giving **135 bits worst case**. That is 111–135 µs at 1 Mbit/s.
The 0-byte ping is 47–55 bits.

### 5.1 Measured on the user's rig (phase 0, gateway 0.4.16, 2026-12-26)

Six axes (1 and 3 linked), one gateway, `CanBusStats` copied from the plugin:

| Situation | Frames/s total | HS | FFB | ISO-TP | Own TX | Load nominal | Load worst |
|---|---|---|---|---|---|---|---|
| Idle (no sim) | 2 123 | 2 015 | 0 | 0 | 104 | 23.5 % | 28.6 % |
| Flight with FFB, active inputs | 2 409 | 1 939 | **360** | 0 | 462 | 26.2 % | 31.8 % |
| Worst second of the session (ISO-TP burst) | 2 510 | 2 019 | 0 | 374 | 251 | 27.4 % | **33.3 %** |

- **No losses at all** over 384 s: `rx_missed`, `rx_overrun`, `tx_dropped`,
  `tx_failed`, `bus_errors` all 0, TEC/REC 0. `arb_lost` 1–2/s idle, 16–27/s
  with FFB (the gateway's own FFB traffic competes): normal.
- **The gateway keeps up:** `rx_poll_gap_max_us` ≤ 5 ms (danger above ~13 ms),
  `rx_drain_max` ≤ 11 (cap 40). The shared CAN-read/USB-write task (§4) did not
  lose frames on this rig; a stalled PC could still, and the counters would show it.
- **`usb_dropped` 359** in the session total but 0 in every copied interval and
  unchanged during the flight: a one-off burst while the plugin was connecting.
- **FFB is 360 frames/s**, twice the assumed 180.
- **Axis loops run at ~806–873 Hz, not 1 kHz:** HS per axis was 806–873/s for
  the linked axes (full rate = one frame per loop) and 81–87/s for unlinked
  ones (every 10th loop), lower under FFB (806) than idle (873). The pedal loop
  is slower than the 1000 SPS ADC, so samples are skipped and dt varies: relevant
  for the filter study (Plan-15 / load-cell work) and a reason to make the
  `CycleTimer` switchable from the plugin (it needs `debug_flags`, which the
  plugin can't set yet).

Streaming budget recomputed from the measured flight baseline (31.8 % worst; a
streamed raw frame per loop ≈ 810 frames/s, full rate on an unlinked axis adds
≈ 725 frames/s; 135 µs per frame worst case):

| Scenario | Added frames/s | Load worst (flight) | Load worst (+ ISO-TP burst) |
|---|---|---|---|
| **C** raw on one linked axis | ~810 | ~43 % | ~44 % |
| **B** full rate + raw on one unlinked axis | ~1 535 | ~53 % | ~54 % |
| **D** raw on both linked axes | ~1 620 | ~54 % | ~55 % |
| **E** full rate + raw on two unlinked axes | ~3 070 | ~73 % | ~75 % → refused |

The recommendation below stands: 2 axes, 70 % cap; B, C, D allowed, E refused.

### 5.2 Pre-measurement estimate (kept for reference)

Baseline assumptions (phase 0 replaces them with measurements):
- DDS sync 100/s and ping 10/s;
- LS frames 6/s (6 axes × 2 frames / 2 s);
- FFB about 180/s (one flight function, 3 frames per action at ~60 Hz). This is
  **unverified**; the plugin's action rate decides it.

| Scenario | 8-B frames/s | Load nominal | Load worst |
|---|---|---|---|
| **A** baseline: 2 linked + 4 unlinked (F&P 2000 + 400) | 2 686 | 29.9 % | 36.3 % |
| **C** A + raw on one linked axis (+1000) | 3 686 | 41.0 % | 49.8 % |
| **B** A + full rate + raw on one unlinked axis (+900 +1000) | 4 586 | 51.0 % | 62.0 % |
| **D** A + raw on both linked axes (+2000) | 4 686 | 52.1 % | 63.3 % |
| **E** A + full rate + raw on two unlinked axes (+3800) | 6 486 | 72.0 % | **87.6 %** |

**Recommendation:** at most 2 streaming axes, and a 70 % worst-case admission
cap (§4.3). B, C and D are allowed; E is refused. Two unlinked axes can still be
streamed with raw only, without full rate. That leaves ≥ 30 % for ISO-TP bursts
and arbitration slack. Rigs with more than 2 linked axes already sit higher at
baseline (6 linked axes alone ≈ 85 %): phase 0 shows that, and admission control
then refuses.

---

## 6. Plugin

### 6.1 Receive (off the UI thread)

`ProtobufSerial.RxTask` already calls `OnMessage` on a pool thread
([ProtobufSerial.cs:51-64](../../SimHubPlugin/ProtobufSerial.cs#L51)). It is fed
by a 512-frame drop-oldest queue
([FrameSerial.cs:150-151](../../SimHubPlugin/FrameSerial.cs#L150)). Add two
cases next to `AxisState`/`GatewayState` in `OnMessage`
([DiyFfbPluginUI.xaml.cs:2610-2647](../../SimHubPlugin/DiyFfbPluginUI.xaml.cs#L2610)),
both `return` before the `Dispatcher.BeginInvoke` fallback:

- `DebugSampleBatch` → `DebugStreamRecorder.OnBatch()`. It decodes the records
  (pure function, unit-testable), updates per-axis counters with `Interlocked`,
  and enqueues the rows to a `BlockingCollection` drained by **one writer
  thread**. Disk I/O never runs on the reader thread.
- `CanBusStats` → a latest-value slot (`Interlocked.Exchange`), like
  `pendingGatewayState`.

`OnStateUiTimerTick` (33 ms, [line 2651](../../SimHubPlugin/DiyFfbPluginUI.xaml.cs#L2651))
drains the counters and the stats into the panel, following the 4d2d76cf rules.

**Lease renewal:** a `System.Threading.Timer` every 2 s, not the UI timer, so a
busy UI cannot let the lease lapse. It sends `AxisAction{debug_stream}` for each
active axis. Open point (§10): is `WriteMessage` safe to call from a second
thread?

### 6.2 CSV

- One file per axis per recording:
  `%LocalAppData%\DiyFfbPlugin\debug_streams\axis{N}_{yyyyMMdd_HHmmss}.csv`
  (same root as [PublishedFirmware.cs:89](../../SimHubPlugin/Flasher/PublishedFirmware.cs#L89)).
- `#` header lines: firmware version, axis ID, filter type and `noise_scaling`,
  load-cell variance estimate, `f_max_loadcell`, nominal period, stream flags.
- Columns:
  `t_s, seq, gap_before, raw_kg, kalman_kg, f_contact_N, x_contact_mm, fp_fresh, raw_valid, loop_us, gw_time_us`.
- `t_s = (seq − seq₀) × sample_period_us`, reconstructed from seq rather than
  host arrival time, so USB jitter does not appear in the data.
- `gap_before` = samples missing before this row. 0 normally; > 0 marks a gap,
  so analysis tools can split there.
- `StreamWriter` with a 64 KB buffer, flushed every 1 s. 60 s ≈ 60 000 rows
  ≈ 5 MB.

### 6.3 UI and live plot

A **"Debug stream"** expander in `AxisConfigControl`, shown only with capability
bit 8 on the gateway and the axis:
- checkboxes **Full rate** and **Raw load cell**, a **Start/Stop** button;
- a **Record** toggle and an "open folder" link;
- live counters: samples/s, lost, dropped batches, CAN load (worst %), and
  granted / refused with the reason.

**Live plot: out of scope for v1.** CSV plus PlotJuggler or Python covers filter
design, and a WPF plot at 1 kHz is UI-thread work that 4d2d76cf just removed.
Phase 5 may add a decimated 2 s rolling plot of raw vs Kalman.

---

## 7. Safety and real-time impact on the axis

- **Non-blocking.** `writeFrame(&f, 0)` calls `twai_transmit` with 0 ticks and
  returns false at once when the queue is full (ESP32-TWAI-CAN.hpp:127-129).
  The physics loop never waits on CAN.
- **Head-of-line blocking within a node.** Arbitration priority applies only
  *between* nodes. Within one node, the TWAI driver has one FIFO TX queue
  (40 deep, [CANManager.cpp:549](../../ESP32/src/CANManager.cpp#L549)) feeding a
  single hardware buffer. A `0x78x` frame that keeps losing arbitration holds
  back that axis's next F&P frame. Mitigations:
  1. raw is queued **after** F&P in the same iteration;
  2. `send_debug_raw` skips when `twai_get_status_info().msgs_to_tx > 1`
     (anything pending beyond the F&P frame just queued), and counts the skip.
     The seq gap shows it downstream;
  3. if more than 5 % of raw frames are skipped within 1 s, the axis drops raw
     by itself and logs it;
  4. admission caps the bus at 70 % (§4.3).

  The cost of `twai_get_status_info` (spinlock + struct copy) is measured in
  phase 1.
- **Saturation order.** Under overload, debug frames starve first, then ISO-TP,
  then the ping. Axis liveness of the gateway survives through `0x0F0`, which
  has the highest priority. Arbitration loss is not a bus error, so TEC is
  unaffected ([CANManager.cpp:259-277](../../ESP32/src/CANManager.cpp#L259)).
- **RX on every node.** All nodes accept all IDs: the filter is `nullptr`, which
  the library turns into `TWAI_FILTER_CONFIG_ACCEPT_ALL` (ESP32-TWAI-CAN.cpp:253).
  So every axis receives 1–2 k debug frames/s:
  - The ISR runs on core 0, where `CommManagerTask` installed the driver
    ([CommManager.cpp:660](../../ESP32/src/CommManager.cpp#L660)).
  - The **dequeue**, however, happens in the physics loop on core 1
    (`comm_manager.process()`, [Main.cpp:661](../../ESP32/src/Main.cpp#L661)):
    +1–3 `readFrame` calls per loop.
  - Add an early `(id & 0xFC0) == 0x780 → continue` at the top of the
    non-gateway path in `CANManager::process()`.
  - Expected cost: a few µs per loop. The `loop_us` byte measures it on the
    streaming axis; a non-streaming axis is checked with phase 0's local
    `CycleTimer`.

---

## 8. Testing

**Native (`pio test -e native`, next to `test_comm_manager_native`):**
- int24 pack/unpack round trip at the limits (±0x7FFFFF, saturation flag), with
  golden byte vectors shared with a C# unit test of the plugin decoder;
- seq unwrap across 255→0, single and multiple gaps, gaps > 128 ms using the
  receive time;
- batch closes on a gap; partial-batch flush at 40 ms; drop-oldest ring with
  `dropped_batches`;
- F&P/raw pairing, `fp_fresh` flag, full-rate-only mode (synthetic seq);
- lease: grant, renew, expiry at exactly `lease_ms`, both-false stop, clamp
  1000..10000, gateway-offline stop;
- admission: the 2-axis cap and the 70 % cap with stubbed counters;
- the bus-load formula against the §5 table.

**Bench (one rig, 6 axes, 2 linked):**

| # | Procedure | Pass |
|---|---|---|
| 1 | 60 s idle, `CanBusStats` + local `CycleTimer` on the test axis | baseline recorded; `rx_missed` = 0, `tx_dropped` = 0 |
| 2 | one unlinked axis, full rate + raw, record 60 s while pressing the pedal | 60 000 ± 0.1 % rows, **all `gap_before` = 0**, `lost_samples` = `dropped_batches` = 0; `hs_frames_per_axis` 100→1000, `debug_frames` ≈ 1000/s; load rises by ~+26 % worst (§5 B) |
| 3 | same, physics timing | mean `loop_us` within 10 µs of the baseline; non-streaming axes' `CycleTimer` unchanged; TEC stays 0 |
| 4 | two axes (scenario D), then try a third | D passes #2; the third is refused with a reason |
| 5 | function config upload during a stream | upload succeeds (ISO-TP wins arbitration), stream continues |
| 6 | unplug USB / kill SimHub | axes back to 100 Hz in < 1 s (DTR stop) |
| 7 | plugin stops renewing (debug switch) with the port open | axes stop within 5 s, one log line each |
| 8 | start an OTA AP session during a stream | streams stopped, start requests refused until the session ends |

---

## 9. Phasing

| Phase | Content | Exit criteria |
|---|---|---|
| **0** | `CanBusStats` (gateway, 1 Hz) + plugin shows/logs it; `CycleTimer` → `printf_local` | real frame counts and worst-case load for the user's rig; FFB rate known; §5 table updated. **Done in 0.4.16; measured on hardware 2026-12-26 (§5.1): 31.8 % flight / 33.3 % peak, no losses, FFB 360/s.** |
| **1** | proto (`DebugStreamRequest`, capability bit); axis: lease, full-rate override, `0x780+a` frame, skip logic, `last_unfiltered_kg()`, RX early reject; native tests | bench #3 with streams forced on; `CanBusStats.debug_frames` ≈ 1000/s; native tests green |
| **2** | gateway: `DebugRelay` + `DebugRelayTask`, `DebugSampleBatch`, admission, DTR/OTA stops; native tests | batches reach the plugin (counted in a raw-frame log); `usb_dropped_frames` = 0 over 60 s with 2 streams |
| **3** | plugin: receive, recorder + CSV writer thread, lease timer, UI panel | bench #1–#8 pass |
| **4** | retire the text path (§9.1) | build + native tests; no `RTDebugOutput` references left |
| 5 (opt.) | decimated live plot; `FILTER_STAGES` frame type | user asks |

### 9.1 `RTDebugOutput`: retire

Remove `RTDebugOutput.h/.cpp` and the `DEBUG_INFO_0_LOADCELL_READING` block
([Main.cpp:696-706](../../ESP32/src/Main.cpp#L696)). Re-base `CycleTimer` on
`LogOutput::printf_local`. Keep `debug_flags` in the proto (wire compatibility)
and the `CYCLE_TIMER` bit. The path has been dead since `RTDebugOutputService`
was commented out (§1.1), it emits text, and the stream supersedes it.

---

## 10. Risks and open questions

- **FFB frame rate unknown.** §5 assumes 180/s; phase 0 measures it.
- **Gateway RX overrun is latent today.** The 1 ms task that drains CAN also
  blocks on USB writes (§4.2). `rx_missed` in phase 0 shows whether that already
  happens. If it does, move the 10 ms `AxisState` sends to the relay task too.
- **`msgs_to_tx` semantics.** This plan assumes it counts the queue plus the
  hardware buffer; check in IDF 5.5 `twai.c` before relying on "> 1".
- **USB ceiling** (~128 KB/s estimate) comes from the `write_all` comment, not a
  measurement.
- **8-bit seq**: a gap > 255 frames is reconstructed from time, not counted
  exactly.
- **0.1 g scale**: fixed. A load cell > 800 kg saturates (flagged).
- **Plugin `WriteMessage` thread safety** from the lease timer thread: verify in
  `FrameSerial`, or post renewals through the existing send path.
- **Static `Message` on the gateway**: check `sizeof(Message)` (the union of
  decoded structs, not the 987 B encoded size).
- **Git object damage**: a `git log -S` while writing this plan failed with
  "unable to read tree b77e7f2c…", so the history of when `RTDebugOutputService`
  was disabled is unknown. Related to the failing disk.

**For the user:**
1. Raw = **before** spike rejection and median (proposed), or also the
   post-median value (needs the `FILTER_STAGES` frame)?
2. Limit: **2 axes and 70 % worst-case load**. OK?
3. Live plot in v1, or CSV only (proposed)?
4. Delete the `RTDebugOutput` text path (proposed), or keep it?
