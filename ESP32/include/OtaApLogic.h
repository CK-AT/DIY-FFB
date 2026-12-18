#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <atomic>

// Decisions of the gateway's OTA access-point session (Plan 31 §2.2, §3.3,
// §3.5): channel pick, credentials, the per-axis state machine and the session
// timeouts, plus the UART0 debug command parser. Pure logic with an injected
// clock, so the native tests cover it; the WiFi/CAN glue is OtaApSession.cpp.
namespace OtaAp {

// ---- timeouts (Plan 31 §2.2) ------------------------------------------------
// Session start: image verify + MD5 + channel scan + AP up.
constexpr uint32_t k_start_timeout_ms = 10000;
// Axis joins the AP = its first update_info.json request. The axis itself
// gives up after its 20 s WiFi timeout, after a ~2-3 s diagnostic scan.
constexpr uint32_t k_join_timeout_ms = 30000;
// update_info.json fetched but no firmware.bin request: the axis declined
// (equal version without force, older without allow_downgrades, other board),
// or its next connection failed (see classify_decline). It fetches the JSON
// twice ~100 ms apart and the .bin right after. Counted from the latest JSON
// fetch; 25 s covers a >= 0.4.9 axis retrying a failed GET 3 times (1 s apart,
// up to ~5 s TCP connect timeout each) before it gives up.
constexpr uint32_t k_declined_timeout_ms = 25000;
// No bytes accepted by the socket for this long while downloading. The axis
// aborts on its side after 10 s without data (ESP32OTAPull.h).
constexpr uint32_t k_stall_timeout_ms = 15000;
// Last byte sent -> DeviceInfo from the freshly booted axis. Update.end()
// verify + delay(1000) + reboot + CAN online takes ~5-6 s.
constexpr uint32_t k_confirm_timeout_ms = 60000;
// No axis in progress and no HTTP request for this long: stop the AP.
constexpr uint32_t k_idle_timeout_ms = 60000;
// Absolute session cap.
constexpr uint32_t k_hard_cap_ms = 600000;
// Fix requested by the user (phase 4): an axis that is briefly gone from CAN
// (a ping gap, still re-homing after its own reboot) is not failed as
// "offline" at once. When its turn comes it stays queued, without holding a
// batch slot, and is relayed as soon as it is back; only after this long is it
// failed as "offline". A failed relay (ISO-TP) is retried within the same bound.
constexpr uint32_t k_online_wait_ms = 30000;
constexpr uint32_t k_relay_retry_ms = 500;
// A DeviceInfo counts as "after the reboot" if the axis' uptime is at most the
// time since the last byte plus this margin.
constexpr uint32_t k_fresh_boot_margin_ms = 2000;

constexpr uint8_t k_max_axes = 8;
constexpr uint8_t k_default_max_connections = 4;
constexpr uint8_t k_password_len = 16;

// ---- parallel serving (Plan 31 phase 4) ---------------------------------------
// At most this many axes at once (StartOtaUpdate.parallel_axes is clamped to
// it). Every downloading axis holds one HTTP worker for ~20 s; the server runs
// k_max_parallel + 1 workers (OtaApSession.cpp, k_max_http_workers) so a full
// batch still leaves one for a retry's JSON fetch or a stale connection.
constexpr uint8_t k_max_parallel = 4;
// Between telling consecutive axes to fetch. The download is flash-bound
// (~17-20 s per axis), so the axes then finish, reboot and re-home ~5 s apart
// instead of all at once: a whole rig moving and drawing homing current at
// the same moment is the safety and power concern (§6.1, §6.2). Tunable.
constexpr uint32_t k_stagger_ms = 5000;
// AP stations beyond the axes being served: a station from an earlier attempt
// (a retry) may still be associated when the next axis joins.
constexpr uint8_t k_station_slack = 2;

// 0 = "not given" (a 0.4.8-era request): the caller keeps its current value.
inline uint8_t clamp_parallel(uint32_t requested) {
    if (requested == 0) return 1;
    return requested > k_max_parallel ? k_max_parallel : (uint8_t)requested;
}

// SoftAP max stations: room for the most axes a session can serve at once plus
// slack, and for every queued axis. The batch size may still grow after the AP
// is up (a later request), so this does not depend on the current batch.
inline uint8_t ap_max_stations(uint8_t queued) {
    uint8_t n = k_max_parallel + k_station_slack;
    if (k_default_max_connections > n) n = k_default_max_connections;
    if (queued > n) n = queued;
    return n > k_max_axes ? k_max_axes : n;
}

// When the session may tell the next queued axis to fetch: a free slot in the
// batch, and k_stagger_ms since the previous relay. An axis occupies its slot
// from the relay until it is confirmed or failed, so its reboot and re-homing
// count too, not just the download.
struct Batch {
        uint8_t parallel = 1;
        bool relayed = false;          // any relay in this session yet
        uint32_t t_last_relay_ms = 0;

        bool may_start(uint8_t in_flight, uint32_t now) const {
            if (in_flight >= parallel) return false;
            return !relayed || (now - t_last_relay_ms) >= k_stagger_ms;
        }
        // A relay that reached the axis. Not for an axis that failed before
        // it (offline / relay failed): nothing moves, so the next one needn't wait.
        void on_relayed(uint32_t now) {
            relayed = true;
            t_last_relay_ms = now;
        }
};

inline bool time_reached(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

// ---- channel pick (§3.3) ----------------------------------------------------
// Least-occupied of the non-overlapping channels 1/6/11. An AP on channel c
// interferes with candidate x when |c - x| < 5 (20 MHz channels, 5 MHz apart).
// Ties go to 6 (also the fallback for a failed/empty scan), then 1, then 11.
inline uint8_t pick_channel(const uint8_t *ap_channels, size_t count) {
    static const uint8_t k_candidates[3] = {6, 1, 11};  // tie-break order
    uint8_t best = 6;
    size_t best_count = (size_t)-1;
    for (uint8_t candidate : k_candidates) {
        size_t n = 0;
        for (size_t i = 0; i < count; i++) {
            int d = (int)ap_channels[i] - (int)candidate;
            if (ap_channels[i] >= 1 && ap_channels[i] <= 14 && d > -5 && d < 5) n++;
        }
        if (n < best_count) {
            best_count = n;
            best = candidate;
        }
    }
    return best;
}

// ---- credentials (§3.3, §6.3) -----------------------------------------------
// rnd() returns 32 random bits (esp_random() on the device). The modulo bias
// over 2^32 for 62 symbols is ~1e-8, irrelevant for a key that lives a minute.
template <typename RandFn>
void make_password(char (&out)[k_password_len + 1], RandFn rnd) {
    static const char k_alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789";
    for (uint8_t i = 0; i < k_password_len; i++) out[i] = k_alphabet[rnd() % (sizeof(k_alphabet) - 1)];
    out[k_password_len] = '\0';
}

// "DIY-FFB-OTA-<gw id>-<4 hex>", not hidden (§3.3): the axis' diagnostic scan
// then logs channel/RSSI of the AP, or "SSID not seen in scan".
inline size_t make_ssid(char *out, size_t out_len, unsigned gateway_id, uint32_t random_bits) {
    int n = snprintf(out, out_len, "DIY-FFB-OTA-%u-%04X", gateway_id, (unsigned)(random_bits & 0xFFFF));
    if (n <= 0 || (size_t)n >= out_len) return 0;
    return (size_t)n;
}

// ---- per-axis state machine (§2.2) ------------------------------------------
enum class AxisPhase : uint8_t {
    Queued,
    RequestSent,   // StartOtaUpdate relayed over ISO-TP
    Joined,        // update_info.json fetched
    Downloading,   // firmware.bin requested
    DownloadDone,  // every byte handed to the socket; waiting for the reboot
    Confirmed,     // DeviceInfo after the reboot shows the gateway's version
    Failed,
};

inline const char *phase_name(AxisPhase phase) {
    switch (phase) {
        case AxisPhase::Queued: return "queued";
        case AxisPhase::RequestSent: return "request_sent";
        case AxisPhase::Joined: return "joined";
        case AxisPhase::Downloading: return "downloading";
        case AxisPhase::DownloadDone: return "download_done";
        case AxisPhase::Confirmed: return "confirmed";
        case AxisPhase::Failed: return "failed";
    }
    return "?";
}

// What the HTTP server and the CAN side have seen for this axis since the
// request was relayed (the session clears the counters at relay time).
struct AxisObservation {
        uint32_t json_hits = 0;      // update_info.json responses sent
        uint32_t bin_requests = 0;   // firmware.bin requests
        uint32_t bin_aborts = 0;     // firmware.bin transfers that ended early
        bool bin_complete = false;   // a firmware.bin transfer sent every byte
        uint32_t bytes_sent = 0;     // of the current firmware.bin transfer
        // Latest DeviceInfo from this axis (relayed over ISO-TP).
        bool info_seen = false;
        uint32_t info_rx_ms = 0;
        uint32_t info_uptime_s = 0;
        bool info_version_match = false;  // fw_version == the served version
        bool info_rolled_back = false;
};

// Per-axis HTTP counters, written by the server's worker tasks and read by
// the session (Plan 31 phase 4: robust to overlapping transfers).
//
// Two transfers for one axis can overlap: a retry is relayed while the stalled
// transfer of the previous attempt still holds its worker (up to its 10 s
// send stall), or the axis restarts a download. Only the most recent transfer
// counts: every firmware.bin request and every reset bumps `generation`, a
// transfer remembers the generation it started with, and its completion or
// abort is recorded *as that generation*. A late end of an older transfer
// therefore never reads as an abort or completion of the current one. Progress
// bytes are written only while the transfer is current (a stale write in the
// microseconds around a new start is overwritten by the next slice).
struct AxisCounters {
        std::atomic<uint32_t> generation{0};
        std::atomic<uint32_t> json_hits{0};
        std::atomic<uint32_t> bin_requests{0};
        std::atomic<uint32_t> bytes_sent{0};
        std::atomic<uint32_t> complete_gen{0};  // generation that sent every byte (0 = none)
        std::atomic<uint32_t> aborted_gen{0};   // generation that ended early (0 = none)

        // Session: before relaying a (new) request for this axis.
        void reset() {
            generation++;
            json_hits = 0;
            bin_requests = 0;
            bytes_sent = 0;
            complete_gen = 0;
            aborted_gen = 0;
        }
        void json_served() {
            json_hits++;
        }
        // Worker: a firmware.bin GET. Returns the transfer's generation (never 0).
        uint32_t begin_transfer() {
            uint32_t g = ++generation;
            if (g == 0) g = ++generation;  // wrap: 0 means "none"
            bytes_sent = 0;
            bin_requests++;
            return g;
        }
        bool is_current(uint32_t g) const {
            return generation.load() == g;
        }
        void progress(uint32_t g, uint32_t bytes) {
            if (is_current(g)) bytes_sent = bytes;
        }
        // Returns false for a stale transfer (its end is ignored).
        bool end_transfer(uint32_t g, bool complete) {
            if (!is_current(g)) return false;
            (complete ? complete_gen : aborted_gen) = g;
            return true;
        }
};

// What the session sees of the current transfer (fills AxisObservation's HTTP part).
inline void observe_counters(const AxisCounters &c, uint32_t &json_hits, uint32_t &bin_requests, uint32_t &bin_aborts,
                             bool &bin_complete, uint32_t &bytes_sent) {
    uint32_t g = c.generation.load();
    json_hits = c.json_hits.load();
    bin_requests = c.bin_requests.load();
    bin_complete = c.complete_gen.load() == g;
    bin_aborts = (c.aborted_gen.load() == g) ? 1u : 0u;
    bytes_sent = c.bytes_sent.load();
    if (g == 0) bin_complete = false;
}

struct AxisRun {
        uint8_t axis = 0;
        AxisPhase phase = AxisPhase::Queued;
        bool force = false;
        bool allow_downgrades = false;
        uint32_t t_request_ms = 0;   // relayed
        uint32_t t_phase_ms = 0;     // entered the current phase
        uint32_t t_progress_ms = 0;  // last change of bytes_sent
        uint32_t last_bytes = 0;
        uint32_t t_bin_start_ms = 0;
        uint32_t last_json_hits = 0;  // a new JSON fetch restarts the declined window
        uint32_t t_done_ms = 0;      // last byte sent
        uint8_t last_quarter = 0;    // 25 % log lines already written
        // Its turn came but it could not be relayed yet (offline / relay failed).
        bool waiting = false;
        bool offline_now = false;    // last check: not online on CAN (-> "waiting_online")
        uint32_t t_wait_start_ms = 0;
        bool relay_retry = false;    // a relay failed; retry at k_relay_retry_ms
        uint32_t t_last_try_ms = 0;  // last relay attempt that failed
        const char *fail_reason = "";
};

// OtaSessionStatus.detail of a queued axis that waits for CAN.
constexpr const char *k_detail_waiting_online = "waiting_online";

enum class RelayGate : uint8_t { Ready, Wait, GiveUp };

// Whether a queued axis whose turn it is (or which is already waiting) can be
// relayed now. Starts the bounded wait the first time it is offline; the
// clock only restarts with a successful relay (on_request_sent), so an axis
// that flickers on and off can't wait forever.
inline RelayGate relay_gate(AxisRun &run, bool online, uint32_t now) {
    run.offline_now = !online;
    if (online) {
        // Back (or never gone). After a failed relay, retry at a gentle pace.
        if (run.relay_retry && (now - run.t_last_try_ms) < k_relay_retry_ms) return RelayGate::Wait;
        return RelayGate::Ready;
    }
    if (!run.waiting) {
        run.waiting = true;
        run.t_wait_start_ms = now;
    }
    return (now - run.t_wait_start_ms) >= k_online_wait_ms ? RelayGate::GiveUp : RelayGate::Wait;
}

// The relay failed: true = keep it queued and retry, false = give up
// ("relay_failed"), both bounded by k_online_wait_ms from the first trouble.
inline bool relay_failed_retry(AxisRun &run, uint32_t now) {
    if (!run.waiting) {
        run.waiting = true;
        run.t_wait_start_ms = now;
    }
    run.relay_retry = true;
    run.t_last_try_ms = now;
    return (now - run.t_wait_start_ms) < k_online_wait_ms;
}

// Occupies a batch slot: relayed and not finished yet.
inline bool in_flight(const AxisRun &run) {
    return run.phase == AxisPhase::RequestSent || run.phase == AxisPhase::Joined || run.phase == AxisPhase::Downloading ||
           run.phase == AxisPhase::DownloadDone;
}

inline bool is_finished(AxisPhase phase) {
    return phase == AxisPhase::Confirmed || phase == AxisPhase::Failed;
}

inline void enter(AxisRun &run, AxisPhase phase, uint32_t now) {
    run.phase = phase;
    run.t_phase_ms = now;
}

inline void fail(AxisRun &run, const char *reason, uint32_t now) {
    run.fail_reason = reason;
    enter(run, AxisPhase::Failed, now);
}

// Call after relaying the request.
inline void on_request_sent(AxisRun &run, uint32_t now) {
    run.waiting = false;
    run.offline_now = false;
    run.relay_retry = false;
    run.t_request_ms = now;
    run.last_bytes = 0;
    run.t_progress_ms = now;
    run.fail_reason = "";
    enter(run, AxisPhase::RequestSent, now);
}

// One step; returns true if the phase changed. Call repeatedly until false
// (a poll can see a join and a download start at once).
inline bool step(AxisRun &run, const AxisObservation &obs, uint32_t now) {
    switch (run.phase) {
        case AxisPhase::RequestSent:
            if (obs.json_hits > 0) {
                run.last_json_hits = obs.json_hits;
                enter(run, AxisPhase::Joined, now);
                return true;
            }
            if (now - run.t_phase_ms >= k_join_timeout_ms) {
                fail(run, "no_join", now);
                return true;
            }
            return false;
        case AxisPhase::Joined:
            if (obs.json_hits != run.last_json_hits) {
                run.last_json_hits = obs.json_hits;
                run.t_phase_ms = now;
            }
            if (obs.bin_requests > 0) {
                run.t_bin_start_ms = now;
                run.t_progress_ms = now;
                run.last_bytes = 0;
                enter(run, AxisPhase::Downloading, now);
                return true;
            }
            if (now - run.t_phase_ms >= k_declined_timeout_ms) {
                fail(run, "declined", now);
                return true;
            }
            return false;
        case AxisPhase::Downloading:
            if (obs.bin_complete) {
                run.last_bytes = obs.bytes_sent;
                run.t_done_ms = now;
                enter(run, AxisPhase::DownloadDone, now);
                return true;
            }
            if (obs.bin_aborts > 0) {
                fail(run, "download_aborted", now);
                return true;
            }
            if (obs.bytes_sent != run.last_bytes) {
                run.last_bytes = obs.bytes_sent;
                run.t_progress_ms = now;
            } else if (now - run.t_progress_ms >= k_stall_timeout_ms) {
                fail(run, "stalled", now);
                return true;
            }
            return false;
        case AxisPhase::DownloadDone:
            // Only a DeviceInfo received after the last byte, from a board that
            // booted since then, says anything about the new image. One from
            // before the reboot (e.g. a relayed DeviceInfoRequest) has a long
            // uptime and is ignored.
            if (obs.info_seen && time_reached(obs.info_rx_ms, run.t_done_ms) &&
                (uint64_t)obs.info_uptime_s * 1000u <= (uint64_t)(obs.info_rx_ms - run.t_done_ms) + k_fresh_boot_margin_ms) {
                if (obs.info_version_match) {
                    enter(run, AxisPhase::Confirmed, now);
                } else {
                    fail(run, obs.info_rolled_back ? "rolled_back" : "old_version", now);
                }
                return true;
            }
            if (now - run.t_phase_ms >= k_confirm_timeout_ms) {
                fail(run, "no_confirm", now);
                return true;
            }
            return false;
        default:
            return false;
    }
}

// Progress in quarters (0..4) for the 25 % log lines.
inline uint8_t progress_quarter(uint32_t bytes, uint32_t total) {
    if (total == 0) return 0;
    uint64_t q = ((uint64_t)bytes * 4u) / total;
    return (uint8_t)(q > 4 ? 4 : q);
}

// ---- declined vs. a failed client (phase 4, reported by the user) ----------------
// "JSON fetched, no firmware.bin" is either the axis deciding not to update
// (ESP32OTAPull's version/board rule, Plan 31 §4) or its next HTTP connection
// failing (the JSON is fetched twice, then the .bin; 0.4.x axes have no retry).
// Only a decision is final, so "declined" is reported only when the axis' last
// known DeviceInfo explains it; anything else is the retryable "client_failed".
constexpr const char *k_fail_declined = "declined";
constexpr const char *k_fail_client = "client_failed";

// Numeric per dot component, like ESP32OTAPull's versionCmp: <0, 0, >0.
inline int version_cmp(const char *a, const char *b) {
    while (*a || *b) {
        long va = 0, vb = 0;
        while (*a && *a != '.') {
            if (*a >= '0' && *a <= '9') va = va * 10 + (*a - '0');
            a++;
        }
        while (*b && *b != '.') {
            if (*b >= '0' && *b <= '9') vb = vb * 10 + (*b - '0');
            b++;
        }
        if (va != vb) return va < vb ? -1 : 1;
        if (*a == '.') a++;
        if (*b == '.') b++;
    }
    return 0;
}

// axis_version / axis_board: from the axis' latest DeviceInfo, "" = unknown.
inline const char *classify_decline(const char *axis_version, const char *axis_board, const char *served_version,
                                    const char *served_board, bool force, bool allow_downgrades) {
    if (axis_board && axis_board[0] && strcmp(axis_board, served_board) != 0) return k_fail_declined;  // other board
    if (!axis_version || !axis_version[0]) return k_fail_client;  // can't explain a decline
    if (force) return k_fail_client;                                // Version "" always installs
    int cmp = version_cmp(axis_version, served_version);
    if (cmp == 0) return k_fail_declined;                           // equal never reinstalls
    if (cmp > 0 && !allow_downgrades) return k_fail_declined;       // newer, no downgrade
    return k_fail_client;                                           // should have downloaded
}

// ---- retry policy (phase 4, reported by the user) --------------------------------
// The plugin's policy, also run by the gateway itself for console-started
// sessions: every failure is retried (unknown codes too), up to k_retry_count
// times, then once more in a final round after every other axis is done, so a
// transient problem neither blocks the batch nor depends on timing luck.
// Final at once: an expected decline, a second rollback (the image is bad on
// that axis), and a session stopped on purpose.
constexpr uint8_t k_retry_count = 2;

inline bool is_final_failure(const char *reason, uint8_t rollbacks) {
    if (!reason) return false;
    if (!strcmp(reason, k_fail_declined)) return true;
    if (!strcmp(reason, "rolled_back")) return rollbacks >= 2;
    if (!strcmp(reason, "aborted")) return true;  // session stopped (host / console)
    return false;
}

enum class RetryDecision : uint8_t { Retry, FinalRound, Final };

// attempts: relays made for this axis so far (>= 1 after a failure).
inline RetryDecision retry_decision(const char *reason, uint8_t attempts, uint8_t rollbacks, bool final_round_used) {
    if (is_final_failure(reason, rollbacks)) return RetryDecision::Final;
    if (attempts < 1 + k_retry_count) return RetryDecision::Retry;
    return final_round_used ? RetryDecision::Final : RetryDecision::FinalRound;
}

// ---- session end (§2.2 end condition) ---------------------------------------
enum class StopReason : uint8_t { None, Idle, HardCap, HostGone };

inline const char *stop_reason_name(StopReason reason) {
    switch (reason) {
        case StopReason::None: return "none";
        case StopReason::Idle: return "idle";
        case StopReason::HardCap: return "hard_cap";
        case StopReason::HostGone: return "usb_host_gone";
    }
    return "?";
}

struct SessionObservation {
        uint32_t now_ms = 0;
        uint32_t t_start_ms = 0;
        uint32_t t_last_activity_ms = 0;  // last HTTP request, relay or axis finish
        bool axis_in_progress = false;
        bool queue_empty = true;
        // The USB host had the CDC port open at some point during the session
        // and has closed it since. A session started without a host (UART0
        // debug trigger on the bench) is not tied to one.
        bool host_lost = false;
};

inline StopReason should_stop(const SessionObservation &s) {
    if (s.now_ms - s.t_start_ms >= k_hard_cap_ms) return StopReason::HardCap;
    if (s.host_lost) return StopReason::HostGone;
    if (!s.axis_in_progress && s.queue_empty && (s.now_ms - s.t_last_activity_ms >= k_idle_timeout_ms)) return StopReason::Idle;
    return StopReason::None;
}

// ---- status to the host (Plan 31 phase 2, OtaSessionStatus) -----------------
// Refusal / failure / stop reasons travel as these short codes in
// OtaSessionStatus.detail (max 20 chars); the plugin turns them into plain
// words. The log keeps the readable text below.
constexpr const char *k_refused_sta_ota = "sta_ota_busy";
constexpr const char *k_refused_unconfirmed = "image_unconfirmed";
constexpr const char *k_refused_stopping = "stopping";
constexpr const char *k_refused_invalid_axis = "invalid_axis";
constexpr const char *k_refused_queue_full = "queue_full";

inline const char *refusal_text(const char *code) {
    if (!code) return "";
    if (!strcmp(code, k_refused_sta_ota)) return "gateway's own WiFi OTA is running";
    if (!strcmp(code, k_refused_unconfirmed)) return "gateway image not confirmed yet (self-test pending), retry in a few seconds";
    if (!strcmp(code, k_refused_stopping)) return "previous session still stopping";
    if (!strcmp(code, k_refused_invalid_axis)) return "invalid axis";
    if (!strcmp(code, k_refused_queue_full)) return "queue full";
    return code;
}

// Send rate of one status stream (one per axis, one for the session): on
// every change at once; while downloading at most every k_status_progress_ms
// and only if bytes moved; otherwise a heartbeat every k_status_heartbeat_ms
// while the session runs. 1436 B slices at ~70 KB/s would otherwise mean ~50
// records/s; 2 Hz is plenty for a progress bar and keeps the USB link free.
constexpr uint32_t k_status_progress_ms = 500;
constexpr uint32_t k_status_heartbeat_ms = 2000;

struct StatusRate {
        bool sent = false;
        uint32_t t_last_ms = 0;
        uint32_t last_bytes = 0;
};

inline bool status_due(const StatusRate &rate, bool changed, bool downloading, uint32_t bytes, uint32_t now) {
    if (changed || !rate.sent) return true;
    uint32_t since = now - rate.t_last_ms;
    if (downloading && bytes != rate.last_bytes && since >= k_status_progress_ms) return true;
    return since >= k_status_heartbeat_ms;
}

inline void status_sent(StatusRate &rate, uint32_t bytes, uint32_t now) {
    rate.sent = true;
    rate.t_last_ms = now;
    rate.last_bytes = bytes;
}

// Phase 4: with several axes downloading, the per-axis rule alone would mean
// N x 2 records/s. Progress and heartbeat records (not phase changes, which
// always go out at once) therefore share one budget: at most one every
// k_status_shared_gap_ms over all axes, i.e. <= 4 Hz (Plan 31 §7.1), and the
// axis whose last record is oldest goes first, so every axis' bar keeps
// moving (batch 4: each about once a second; batch 2: every 500 ms).
constexpr uint32_t k_status_shared_gap_ms = 250;

struct StatusBudget {
        bool sent = false;
        uint32_t t_last_ms = 0;
};

inline bool budget_allows(const StatusBudget &b, uint32_t now) {
    return !b.sent || (now - b.t_last_ms) >= k_status_shared_gap_ms;
}

inline void budget_used(StatusBudget &b, uint32_t now) {
    b.sent = true;
    b.t_last_ms = now;
}

// Of the candidates (due by their own StatusRate, not changed), the one whose
// last record is the oldest; -1 if none. Never-sent first.
inline int pick_oldest_due(const StatusRate *rates, const bool *due, size_t n, uint32_t now) {
    int best = -1;
    uint32_t best_age = 0;
    for (size_t i = 0; i < n; i++) {
        if (!due[i]) continue;
        uint32_t age = rates[i].sent ? now - rates[i].t_last_ms : 0xFFFFFFFFu;
        if (best < 0 || age > best_age) {
            best = (int)i;
            best_age = age;
        }
    }
    return best;
}

// ---- UART0 debug command (Plan 31 phase 1 trigger) --------------------------
//   ota-ap <axes|all> [force] [downgrade] [batch N]   axes: "1", "1,3", "2 4"
//                                                      N: 1..4 axes at once (phase 4)
//   ota-ap stop
//   ota-ap status
//   ota-ap key      bench only: print the session's WPA2 key to UART0
enum class ConsoleCmd : uint8_t { None, Start, Stop, Status, Key, Help };

struct ConsoleRequest {
        ConsoleCmd cmd = ConsoleCmd::None;
        uint8_t axis_mask = 0;  // bit (k-1) for axis k; Start with all = 0
        bool all = false;       // every axis online on CAN
        bool force = false;
        bool downgrade = false;
        uint8_t batch = 0;      // 0 = not given (session default / current)
};

inline bool token_eq(const char *tok, size_t len, const char *word) {
    return strlen(word) == len && strncmp(tok, word, len) == 0;
}

// Not an "ota-ap" line -> ConsoleCmd::None (left for other consumers). An
// "ota-ap" line that does not parse -> Help.
inline ConsoleRequest parse_console(const char *line) {
    ConsoleRequest req;
    const char *p = line;
    auto next_token = [&p](const char *&tok, size_t &len) {
        while (*p == ' ' || *p == '\t' || *p == ',' || *p == '\r' || *p == '\n') p++;
        tok = p;
        while (*p && *p != ' ' && *p != '\t' && *p != ',' && *p != '\r' && *p != '\n') p++;
        len = (size_t)(p - tok);
        return len > 0;
    };
    const char *tok;
    size_t len;
    if (!next_token(tok, len) || !token_eq(tok, len, "ota-ap")) return req;
    req.cmd = ConsoleCmd::Help;
    bool any = false;
    while (next_token(tok, len)) {
        if (token_eq(tok, len, "stop") && !any) {
            req.cmd = ConsoleCmd::Stop;
            return req;
        }
        if (token_eq(tok, len, "status") && !any) {
            req.cmd = ConsoleCmd::Status;
            return req;
        }
        if (token_eq(tok, len, "key") && !any) {
            req.cmd = ConsoleCmd::Key;
            return req;
        }
        if (token_eq(tok, len, "all")) {
            req.all = true;
        } else if (token_eq(tok, len, "force")) {
            req.force = true;
        } else if (token_eq(tok, len, "downgrade")) {
            req.downgrade = true;
        } else if (token_eq(tok, len, "batch")) {
            // "batch N": N is a digit like an axis, so it is consumed here.
            if (!next_token(tok, len) || len != 1 || tok[0] < '1' || tok[0] > ('0' + k_max_parallel)) {
                req.cmd = ConsoleCmd::Help;
                return req;
            }
            req.batch = (uint8_t)(tok[0] - '0');
        } else if (len == 1 && tok[0] >= '1' && tok[0] <= ('0' + k_max_axes)) {
            req.axis_mask |= (uint8_t)(1u << (tok[0] - '1'));
        } else {
            req.cmd = ConsoleCmd::Help;
            return req;
        }
        any = true;
    }
    if (req.all || req.axis_mask) {
        req.cmd = ConsoleCmd::Start;
    } else {
        req.cmd = ConsoleCmd::Help;
        req.force = req.downgrade = false;
        req.batch = 0;
    }
    return req;
}

}  // namespace OtaAp
