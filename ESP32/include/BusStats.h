#pragma once
// CAN bus statistics for the gateway (Plan 32 phase 0, §4.4).
//
// Pure C++ (no Arduino/IDF), so the frame-time math and the snapshot/reset
// logic run in the native tests. CANManager owns one Counters instance and
// feeds it from the receive and transmit paths; CommManager takes a Snapshot
// once per second and sends it to the host as a CanBusStats message.
//
// Counting must stay cheap: it runs for every received frame, ~3 k/s today
// and up to ~6 k/s once debug streaming exists. One relaxed atomic add per
// counter, no locks, no allocation, no logging. Atomics rather than plain
// increments because frames are sent from more than one task (CommManagerTask
// drains RX and sends DDS/ping/ISO-TP; SerialManagerTask forwards host
// messages, i.e. FFB frames and ISO-TP config uploads), and the snapshot is
// taken from a third context.
#include <atomic>
#include <stdint.h>

namespace BusStats {

// Axes whose index the CAN ID encodes (low nibble of 0x1xx). Must match
// MessageTools::MAX_AXES_COUNT; CANManager.cpp static_asserts that.
constexpr uint8_t kMaxAxes = 8;

// ID classes, see Plan 32 §3.1. Own DDS sync and ping are split out of
// "other" so the remainder really means "unknown ID".
enum FrameClass : uint8_t {
    CLASS_HS = 0,    // 0x1xx axis high-speed frames (FORCE_AND_POSITION)
    CLASS_FFB,       // 0x2xx gateway -> axis FFB frames
    CLASS_LS,        // 0x3xx axis low-speed frames (limits, function ID)
    CLASS_ISOTP,     // 0x700-0x73F config / log links
    CLASS_DEBUG,     // 0x780-0x7BF debug stream (Plan 32 phase 1+)
    CLASS_DDS,       // 0x0F0 DDS sync
    CLASS_PING,      // 0x7FE gateway ping
    CLASS_OTHER,     // anything else
    CLASS_COUNT
};

constexpr FrameClass classify(uint32_t id) {
    return (id == 0x0F0)                     ? CLASS_DDS
         : (id == 0x7FE)                     ? CLASS_PING
         : ((id & 0xF00) == 0x100)           ? CLASS_HS
         : ((id & 0xF00) == 0x200)           ? CLASS_FFB
         : ((id & 0xF00) == 0x300)           ? CLASS_LS
         : (id >= 0x700 && id <= 0x73F)      ? CLASS_ISOTP
         : (id >= 0x780 && id <= 0x7BF)      ? CLASS_DEBUG
                                             : CLASS_OTHER;
}

// Bits a standard (11-bit ID) data frame occupies on the bus, including the
// 3-bit interframe space: SOF 1 + ID 11 + RTR 1 + IDE 1 + r0 1 + DLC 4 +
// data 8n + CRC 15 + CRC delimiter 1 + ACK 2 + EOF 7 + IFS 3 = 47 + 8n.
// 8 bytes -> 111 bits, 0 bytes (the ping) -> 47 bits (Plan 32 §5).
constexpr uint32_t frame_bits_nominal(uint8_t dlc) {
    return 47u + 8u * (dlc > 8 ? 8u : dlc);
}

// Worst case adds bit stuffing: one stuff bit after every 4 equal bits in the
// stuffed region SOF..CRC (34 + 8n bits). The first stuff bit needs 5 equal
// bits and each further one 4 more (the stuff bit starts the next run), so at
// most floor((34 + 8n - 1) / 4). 8 bytes -> 24 stuff bits -> 135 bits;
// 0 bytes -> 8 -> 55 bits. Computed per frame from its DLC, so short frames
// (ping, ISO-TP flow control, FFB vib = 7 B) are not overcounted as 8 bytes.
constexpr uint32_t frame_bits_worst(uint8_t dlc) {
    return frame_bits_nominal(dlc) + (34u + 8u * (dlc > 8 ? 8u : dlc) - 1u) / 4u;
}

// Bus load in permille of the bit rate over an interval. 64-bit math: at
// 1 Mbit/s and 1 s, bits * 1e9 reaches ~1.4e15 and the divisor 1e12.
inline uint32_t load_permille(uint64_t bits, uint32_t interval_us, uint32_t bitrate_bps) {
    if (interval_us == 0 || bitrate_bps == 0) return 0;
    uint64_t den = (uint64_t)bitrate_bps * interval_us;
    return (uint32_t)((bits * 1000000000ull + den / 2) / den);
}

// Delta of a free-running driver counter (twai_status_info_t, FrameStream).
// A counter that went backwards was reset (TWAI driver reinstalled by a
// restart()/recover()); count from zero then instead of reporting ~4e9.
inline uint32_t counter_delta(uint32_t prev, uint32_t cur) {
    return cur >= prev ? cur - prev : cur;
}

struct Snapshot {
    uint32_t interval_us;
    uint32_t rx[CLASS_COUNT];
    uint32_t tx[CLASS_COUNT];               // own frames accepted by the TX queue
    uint32_t hs_per_axis[kMaxAxes];         // 0x1xx by axis index, rx + own tx
    uint32_t bits_nominal;                  // rx + own tx
    uint32_t bits_worst;
    uint32_t tx_refused;                    // own frames the full TX queue refused
    uint32_t rx_drain_max;                  // most frames read in one process() call
    uint32_t rx_poll_gap_max_us;            // longest gap between process() calls

    uint32_t total_frames(FrameClass c) const { return rx[c] + tx[c]; }
    uint32_t own_tx_total() const {
        uint32_t n = 0;
        for (uint8_t c = 0; c < CLASS_COUNT; c++) n += tx[c];
        return n;
    }
};

class Counters {
    public:
        void on_rx(uint32_t id, uint8_t dlc) {
            count(_rx, id, dlc);
        }
        void on_tx(uint32_t id, uint8_t dlc) {
            count(_tx, id, dlc);
        }
        void on_tx_refused() {
            _tx_refused.fetch_add(1, std::memory_order_relaxed);
        }
        // Once per process() call, with the number of frames it drained. A value
        // at the per-call cap means frames were left in the RX queue.
        void on_drain(uint32_t frames) {
            update_max(_rx_drain_max, frames);
        }
        // Time since the previous process() call. With a 40-deep RX queue and
        // ~3 frames/ms, a gap above ~13 ms overflows the queue (rx_missed).
        void on_poll_gap(uint32_t gap_us) {
            update_max(_rx_poll_gap_max_us, gap_us);
        }

        // Snapshot and reset. Each counter is swapped with 0 on its own, so a
        // frame counted concurrently lands wholly in this or the next interval
        // (class and bits can straddle by one frame; irrelevant at 1 s).
        void take(Snapshot &out, uint32_t now_us) {
            out.interval_us = _have_start ? (now_us - _start_us) : 0;
            _start_us = now_us;
            _have_start = true;
            for (uint8_t c = 0; c < CLASS_COUNT; c++) {
                out.rx[c] = _rx[c].exchange(0, std::memory_order_relaxed);
                out.tx[c] = _tx[c].exchange(0, std::memory_order_relaxed);
            }
            for (uint8_t a = 0; a < kMaxAxes; a++) {
                out.hs_per_axis[a] = _hs_per_axis[a].exchange(0, std::memory_order_relaxed);
            }
            out.bits_nominal = _bits_nominal.exchange(0, std::memory_order_relaxed);
            out.bits_worst = _bits_worst.exchange(0, std::memory_order_relaxed);
            out.tx_refused = _tx_refused.exchange(0, std::memory_order_relaxed);
            out.rx_drain_max = _rx_drain_max.exchange(0, std::memory_order_relaxed);
            out.rx_poll_gap_max_us = _rx_poll_gap_max_us.exchange(0, std::memory_order_relaxed);
        }

    private:
        void count(std::atomic<uint32_t> *per_class, uint32_t id, uint8_t dlc) {
            FrameClass c = classify(id);
            per_class[c].fetch_add(1, std::memory_order_relaxed);
            if (c == CLASS_HS) {
                uint8_t axis_idx = id & 0x00F;
                if (axis_idx < kMaxAxes) _hs_per_axis[axis_idx].fetch_add(1, std::memory_order_relaxed);
            }
            _bits_nominal.fetch_add(frame_bits_nominal(dlc), std::memory_order_relaxed);
            _bits_worst.fetch_add(frame_bits_worst(dlc), std::memory_order_relaxed);
        }
        static void update_max(std::atomic<uint32_t> &slot, uint32_t v) {
            uint32_t cur = slot.load(std::memory_order_relaxed);
            while (v > cur && !slot.compare_exchange_weak(cur, v, std::memory_order_relaxed)) {
            }
        }

        std::atomic<uint32_t> _rx[CLASS_COUNT] = {};
        std::atomic<uint32_t> _tx[CLASS_COUNT] = {};
        std::atomic<uint32_t> _hs_per_axis[kMaxAxes] = {};
        std::atomic<uint32_t> _bits_nominal{0};
        std::atomic<uint32_t> _bits_worst{0};
        std::atomic<uint32_t> _tx_refused{0};
        std::atomic<uint32_t> _rx_drain_max{0};
        std::atomic<uint32_t> _rx_poll_gap_max_us{0};
        // Only touched by take(), which runs on one task.
        uint32_t _start_us = 0;
        bool _have_start = false;
};

}  // namespace BusStats
