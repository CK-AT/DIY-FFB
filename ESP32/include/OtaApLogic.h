#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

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
// (equal version without force, older without allow_downgrades, other board).
// It fetches the JSON twice ~100 ms apart and the .bin right after.
constexpr uint32_t k_declined_timeout_ms = 15000;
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
// A DeviceInfo counts as "after the reboot" if the axis' uptime is at most the
// time since the last byte plus this margin.
constexpr uint32_t k_fresh_boot_margin_ms = 2000;

constexpr uint8_t k_max_axes = 8;
constexpr uint8_t k_default_max_connections = 4;
constexpr uint8_t k_password_len = 16;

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
        uint32_t t_done_ms = 0;      // last byte sent
        const char *fail_reason = "";
};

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
                enter(run, AxisPhase::Joined, now);
                return true;
            }
            if (now - run.t_phase_ms >= k_join_timeout_ms) {
                fail(run, "no_join", now);
                return true;
            }
            return false;
        case AxisPhase::Joined:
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

// ---- UART0 debug command (Plan 31 phase 1 trigger) --------------------------
//   ota-ap <axes|all> [force] [downgrade]   axes: "1", "1,3", "2 4"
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
    }
    return req;
}

}  // namespace OtaAp
