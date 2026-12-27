#pragma once
// Debug streaming of per-loop axis signals (Plan 32 phases 1-2).
//
// Pure C++ (no Arduino/IDF), so the frame codec, the axis-side lease, the
// gateway's pairing/batching relay and the admission check all run in the
// native tests (test_debug_stream_native). The firmware wraps them:
//   - CommManager (axis): DebugLease + RawFrame packing, sent from the pedal loop;
//   - CommManager (gateway): DebugRelay fed from the CAN read path, drained by
//     DebugRelayTask into DebugSampleBatch messages; admission_refusal() before
//     a start request is forwarded.
//
// One stream at a time (user decision 2026-12-27, overrides the plan's two):
// the relay has a single slot and admission refuses a second axis.
#include <stdint.h>
#include <string.h>

namespace DebugStream {

// --- CAN frame "RAW_LOAD_CELL", ID 0x780 + axis index (Plan 32 §3) ----------
constexpr uint32_t kCanIdBase = 0x780;       // 0x780 + (type << 4) + axis index
constexpr uint32_t kCanIdMask = 0xFC0;       // (id & mask) == base -> debug range 0x780-0x7BF
constexpr uint8_t kTypeRawLoadCell = 0;

constexpr bool is_debug_id(uint32_t id) {
    return (id & kCanIdMask) == kCanIdBase;
}
constexpr uint32_t raw_frame_id(uint8_t axis_idx) {
    return kCanIdBase + (uint32_t(kTypeRawLoadCell) << 4) + (axis_idx & 0x0F);
}

// Load-cell values travel as int24 at a fixed 0.1 g per LSB (+-838.8 kg).
constexpr int32_t kInt24Max = 0x7FFFFF;
constexpr int32_t kInt24Min = -0x7FFFFF;  // symmetric, so both limits mean "saturated"
constexpr float kLsbPerKg = 10000.0f;

inline int32_t kg_to_i24(float kg) {
    if (kg != kg) return 0;  // NaN (no isfinite(): the native stubs lack it)
    float scaled = kg * kLsbPerKg;
    if (scaled >= float(kInt24Max)) return kInt24Max;
    if (scaled <= float(kInt24Min)) return kInt24Min;
    return int32_t(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}
inline float i24_to_kg(int32_t v) {
    return float(v) / kLsbPerKg;
}
inline bool i24_saturated(int32_t v) {
    return v >= kInt24Max || v <= kInt24Min;
}
inline void put_i24(uint8_t *p, int32_t v) {
    uint32_t u = uint32_t(v);
    p[0] = uint8_t(u);
    p[1] = uint8_t(u >> 8);
    p[2] = uint8_t(u >> 16);
}
inline int32_t get_i24(const uint8_t *p) {
    uint32_t u = uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16);
    if (u & 0x800000u) u |= 0xFF000000u;  // sign-extend
    return int32_t(u);
}

// Loop runtime in 4 us units; 255 means >= 1020 us.
inline uint8_t loop_us_byte(uint32_t us) {
    return us >= 1020u ? uint8_t(255) : uint8_t(us / 4u);
}

constexpr uint8_t kRawFrameLen = 8;
// byte 0 seq, 1-3 raw int24, 4-6 kalman int24, 7 loop_us
inline void pack_raw_frame(uint8_t out[kRawFrameLen], uint8_t seq, float raw_kg, float kalman_kg, uint32_t loop_us) {
    out[0] = seq;
    put_i24(out + 1, kg_to_i24(raw_kg));
    put_i24(out + 4, kg_to_i24(kalman_kg));
    out[7] = loop_us_byte(loop_us);
}

// --- Axis-side lease (Plan 32 §2.2) ------------------------------------------
// The lease lives on the axis because the axis loads the bus: it must expire
// even if the gateway or the plugin is dead. Not thread-safe by itself; the
// firmware serialises the calls and mirrors the flags into volatiles.
class DebugLease {
    public:
        static constexpr uint32_t kDefaultMs = 5000;
        static constexpr uint32_t kMinMs = 1000;
        static constexpr uint32_t kMaxMs = 10000;

        static uint32_t clamp_ms(uint32_t lease_ms) {
            if (lease_ms == 0) return kDefaultMs;
            if (lease_ms < kMinMs) return kMinMs;
            if (lease_ms > kMaxMs) return kMaxMs;
            return lease_ms;
        }

        // Grant / renew (any flag set) or stop (both false). True if a stream
        // runs afterwards.
        bool request(bool full_rate, bool raw, uint32_t lease_ms, uint32_t now_ms) {
            if (!full_rate && !raw) {
                stop();
                return false;
            }
            _full_rate = full_rate;
            _raw = raw;
            _deadline_ms = now_ms + clamp_ms(lease_ms);
            _active = true;
            return true;
        }
        // True exactly once, when the deadline has passed; the stream is then off.
        bool check_expired(uint32_t now_ms) {
            if (!_active) return false;
            if (int32_t(now_ms - _deadline_ms) < 0) return false;
            stop();
            return true;
        }
        void stop() {
            _active = false;
            _full_rate = false;
            _raw = false;
        }
        // The skip guard gave up on raw: keep full rate if it was requested.
        void drop_raw() {
            _raw = false;
            if (!_full_rate) stop();
        }
        bool active() const { return _active; }
        bool full_rate() const { return _active && _full_rate; }
        bool raw() const { return _active && _raw; }
        uint32_t deadline_ms() const { return _deadline_ms; }

    private:
        bool _active = false;
        bool _full_rate = false;
        bool _raw = false;
        uint32_t _deadline_ms = 0;
};

// Axis-side guard against starving the axis's own F&P frames (Plan 32 §7):
// raw frames skipped because the TX queue held more than the F&P frame just
// queued are counted; above 5 % in one 1 s window the axis drops raw itself.
constexpr uint32_t kSkipDropPercent = 5;
inline bool skip_rate_too_high(uint32_t sent, uint32_t skipped) {
    uint32_t total = sent + skipped;
    if (total < 100) return false;  // too few samples to judge (stream just started)
    return uint64_t(skipped) * 100u > uint64_t(total) * kSkipDropPercent;
}

// --- Gateway relay (Plan 32 §4.1) --------------------------------------------
constexpr uint8_t kRecordFormat = 1;
constexpr uint8_t kRecordSize = 16;
constexpr uint8_t kBatchRecords = 20;                 // 20 loops (~19 ms at 1041 Hz)
constexpr uint8_t kRingBatches = 8;                   // ~150 ms of slack for USB stalls
constexpr uint32_t kPartialFlushUs = 40000;           // flush a partial batch after 40 ms
constexpr uint32_t kSamplePeriodUs = 960;             // ADS1256 at DRATE 1000 = 1041.7 SPS
constexpr uint32_t kLongGapUs = 128000;               // half the 8-bit seq wrap at 1 kHz
constexpr uint32_t kGatewayLeaseMarginMs = 1000;      // gateway frees its slot a bit after the axis stops

enum RecordFlags : uint8_t {
    FLAG_RAW_VALID = 0x01,
    FLAG_FP_FRESH = 0x02,
    FLAG_SEQ_SYNTHETIC = 0x04,
    FLAG_RAW_SATURATED = 0x08,
};

struct Batch {
    uint8_t axis_idx;
    uint8_t count;
    uint32_t first_seq;
    uint32_t gateway_time_us;
    uint8_t records[kBatchRecords * kRecordSize];
};

// Single slot (one stream at a time). Not thread-safe: the gateway calls
// every method under one spinlock (CAN read path, host requests, relay task).
class DebugRelay {
    public:
        static constexpr uint8_t kNoAxis = 0xFF;

        // Start (new axis or first start) or renew (same axis): flags and the
        // gateway's copy of the lease are updated; counters and seq state are
        // reset only for a new stream.
        void start(uint8_t axis_idx, bool full_rate, bool raw, uint32_t lease_ms, uint32_t now_ms, uint32_t now_us) {
            if (!_active || axis_idx != _axis_idx) {
                if (_active) close_batch();
                _axis_idx = axis_idx;
                _have_seq = false;
                _have_fp = false;
                _fp_fresh = false;
                _synthetic_seq = 0;
                _lost_samples = 0;
                _dropped_batches = 0;
                _cur.count = 0;
            }
            (void)now_us;
            _full_rate = full_rate;
            _raw = raw;
            _deadline_ms = now_ms + DebugLease::clamp_ms(lease_ms) + kGatewayLeaseMarginMs;
            _active = true;
        }
        // Ends the stream; a partial batch is published so the host gets it.
        // Batches already in the ring stay there for the relay task to send.
        void stop() {
            if (!_active) return;
            close_batch();
            _active = false;
        }

        bool active() const { return _active; }
        uint8_t axis_idx() const { return _active ? _axis_idx : kNoAxis; }
        bool full_rate() const { return _active && _full_rate; }
        bool raw() const { return _active && _raw; }
        uint32_t lost_samples() const { return _lost_samples; }
        uint32_t dropped_batches() const { return _dropped_batches; }
        uint8_t pending() const { return _ring_count; }

        // FORCE_AND_POSITION of any axis (8 bytes: two floats). Returns true if
        // a batch was published (wake the relay task).
        bool on_fp(uint8_t axis_idx, const uint8_t *data, uint8_t dlc, uint32_t now_us) {
            if (!_active || axis_idx != _axis_idx || dlc < 8) return false;
            memcpy(_fp, data, 8);
            _have_fp = true;
            _fp_fresh = true;
            if (_raw) return false;  // records are made on the raw frame
            // Full rate without raw: one record per F&P, synthetic seq.
            uint8_t rec[kRecordSize] = {};
            rec[7] = FLAG_FP_FRESH | FLAG_SEQ_SYNTHETIC;
            memcpy(rec + 8, _fp, 8);
            _fp_fresh = false;
            return append(_synthetic_seq++, rec, now_us);
        }

        // RAW_LOAD_CELL frame of any axis. Returns true if a batch was published.
        bool on_raw(uint8_t axis_idx, const uint8_t *data, uint8_t dlc, uint32_t now_us) {
            if (!_active || !_raw || axis_idx != _axis_idx || dlc < kRawFrameLen) return false;
            uint32_t seq;
            if (!unwrap_seq(data[0], now_us, seq)) return false;  // duplicate
            uint8_t rec[kRecordSize] = {};
            memcpy(rec, data + 1, 6);  // raw int24 + kalman int24
            rec[6] = data[7];          // loop_us
            uint8_t flags = FLAG_RAW_VALID;
            if (_fp_fresh) flags |= FLAG_FP_FRESH;
            if (i24_saturated(get_i24(data + 1))) flags |= FLAG_RAW_SATURATED;
            rec[7] = flags;
            if (_have_fp) memcpy(rec + 8, _fp, 8);
            _fp_fresh = false;
            return append(seq, rec, now_us);
        }

        // Periodic (relay task, a few ms): partial-batch flush and the gateway's
        // lease copy. Returns true if a batch was published. `expired` is set
        // when the lease ran out and the slot was freed.
        bool tick(uint32_t now_ms, uint32_t now_us, bool &expired) {
            expired = false;
            bool published = false;
            if (_cur.count > 0 && (now_us - _cur.gateway_time_us) >= kPartialFlushUs) {
                close_batch();
                published = true;
            }
            if (_active && int32_t(now_ms - _deadline_ms) >= 0) {
                if (_cur.count > 0) published = true;
                stop();
                expired = true;
            }
            return published;
        }

        // Oldest published batch, if any.
        bool pop(Batch &out) {
            if (_ring_count == 0) return false;
            uint8_t tail = uint8_t((_ring_head + kRingBatches - _ring_count) % kRingBatches);
            out = _ring[tail];
            _ring_count--;
            return true;
        }

    private:
        // 8-bit seq -> 32-bit. Normally the 8-bit delta; after a silence longer
        // than kLongGapUs the wrap count is estimated from the receive time.
        bool unwrap_seq(uint8_t s8, uint32_t now_us, uint32_t &seq) {
            if (!_have_seq) {
                _have_seq = true;
                _seq = s8;
                _last_seq8 = s8;
                _last_rx_us = now_us;
                seq = _seq;
                return true;
            }
            uint32_t delta = uint8_t(s8 - _last_seq8);
            uint32_t elapsed = now_us - _last_rx_us;
            if (elapsed > kLongGapUs) {
                uint32_t est = (elapsed + kSamplePeriodUs / 2) / kSamplePeriodUs;
                // delta + 256 k closest to the estimate
                uint32_t k = est > delta ? (est - delta + 128) / 256 : 0;
                delta += 256u * k;
            }
            if (delta == 0) return false;
            if (delta > 1) _lost_samples += delta - 1;
            _seq += delta;
            _last_seq8 = s8;
            _last_rx_us = now_us;
            seq = _seq;
            return true;
        }

        bool append(uint32_t seq, const uint8_t *rec, uint32_t now_us) {
            bool published = false;
            if (_cur.count > 0 && seq != _cur.first_seq + _cur.count) {
                close_batch();  // a batch holds consecutive seqs only
                published = true;
            }
            if (_cur.count == 0) {
                _cur.axis_idx = _axis_idx;
                _cur.first_seq = seq;
                _cur.gateway_time_us = now_us;
            }
            memcpy(_cur.records + _cur.count * kRecordSize, rec, kRecordSize);
            _cur.count++;
            if (_cur.count >= kBatchRecords) {
                close_batch();
                published = true;
            }
            return published;
        }

        void close_batch() {
            if (_cur.count == 0) return;
            if (_ring_count == kRingBatches) {
                _ring_count--;  // overwrite the oldest
                _dropped_batches++;
            }
            _ring[_ring_head] = _cur;
            _ring_head = uint8_t((_ring_head + 1) % kRingBatches);
            _ring_count++;
            _cur.count = 0;
        }

        bool _active = false;
        bool _full_rate = false;
        bool _raw = false;
        uint8_t _axis_idx = kNoAxis;
        uint32_t _deadline_ms = 0;
        uint8_t _fp[8] = {};
        bool _have_fp = false;
        bool _fp_fresh = false;
        bool _have_seq = false;
        uint8_t _last_seq8 = 0;
        uint32_t _seq = 0;
        uint32_t _last_rx_us = 0;
        uint32_t _synthetic_seq = 0;
        uint32_t _lost_samples = 0;
        uint32_t _dropped_batches = 0;
        Batch _cur = {};
        Batch _ring[kRingBatches] = {};
        uint8_t _ring_head = 0;
        uint8_t _ring_count = 0;
};

// --- Admission control (Plan 32 §4.3, one stream at a time) ------------------
constexpr uint32_t kMaxStreams = 1;
constexpr uint32_t kLoadCapPermille = 700;     // 70 % worst case
constexpr uint32_t kLoopRateHz = 1042;         // frames/s of one per-loop stream (1041.7)
constexpr uint32_t kWorstBitsPerFrame = 135;   // 8-byte frame, worst-case stuffing

// Worst-case load a start request adds, in permille at 1 Mbit/s. Full rate adds
// the F&P frames the axis is not sending yet (hs_fps = its measured 0x1xx rate,
// ~104/s unlinked, ~1041/s linked); raw adds one frame per loop.
inline uint32_t request_increment_permille(bool full_rate, bool raw, uint32_t hs_fps, uint32_t bitrate_bps = 1000000) {
    uint32_t frames = 0;
    if (full_rate && hs_fps < kLoopRateHz) frames += kLoopRateHz - hs_fps;
    if (raw) frames += kLoopRateHz;
    if (bitrate_bps == 0) return 0;
    return uint32_t((uint64_t(frames) * kWorstBitsPerFrame * 1000u + bitrate_bps / 2) / bitrate_bps);
}

constexpr const char *k_refused_busy = "another axis is streaming (one stream at a time)";
constexpr const char *k_refused_load = "CAN load would exceed 70 %";
constexpr const char *k_refused_ota = "OTA running";
constexpr const char *k_refused_no_host = "no USB host";

// Refusal reason for a start request, or nullptr to grant. A renewal of the
// stream already running is always granted: its load is already measured.
// load_worst_permille = last CanBusStats interval (0 = not measured yet).
inline const char *admission_refusal(uint8_t active_axis_idx, uint8_t req_axis_idx, bool full_rate, bool raw,
                                     uint32_t load_worst_permille, uint32_t hs_fps) {
    if (active_axis_idx != DebugRelay::kNoAxis) {
        if (active_axis_idx == req_axis_idx) return nullptr;
        return k_refused_busy;
    }
    if (load_worst_permille + request_increment_permille(full_rate, raw, hs_fps) > kLoadCapPermille) return k_refused_load;
    return nullptr;
}

}  // namespace DebugStream
