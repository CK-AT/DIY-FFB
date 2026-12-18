#include <OtaApServer.h>
#include <OtaApSession.h>
#include <OtaHttp.h>
#include <Version.h>
#include <Version_Board.h>
#include <WiFi.h>

#include "esp_random.h"
#include "esp_wifi.h"

using OtaAp::AxisObservation;
using OtaAp::AxisPhase;
using OtaAp::AxisRun;
using OtaApServer::log_line;

namespace {
// Active scan dwell per channel: 13 channels -> ~1.6 s (Plan 31 §3.3: "quick
// scan, ~2 s"). The scan only has to find the busy channels, not every beacon.
constexpr uint32_t k_scan_ms_per_channel = 120;
constexpr uint32_t k_scan_timeout_ms = 4000;
constexpr size_t k_scan_max_aps = 40;
constexpr uint32_t k_station_poll_ms = 500;
// Plan 31 §3.3 / decisions: 8.5 dBm. At 1-2 m with antennas that still gives
// about -45..-65 dBm at the axis, and it cuts the gateway's TX current peaks
// (the unexplained gateway USB drops, §6.2).
constexpr wifi_power_t k_ap_tx_power = WIFI_POWER_8_5dBm;
// One worker per downloading axis plus one spare: with every batch slot busy, a
// retried axis's JSON fetch or a stale connection still gets served instead of
// being closed unanswered (which fails that axis). 4 KB stack each, only while in
// use; 5 workers + listener stay well inside CONFIG_LWIP_MAX_SOCKETS (16).
constexpr uint8_t k_max_http_workers = OtaAp::k_max_parallel + 1;

float secs(uint32_t ms) {
    return ms / 1000.0f;
}
}  // namespace

const char *OtaApSession::state_name(State state) {
    switch (state) {
        case State::Idle: return "idle";
        case State::Scanning: return "scanning";
        case State::Starting: return "starting";
        case State::Up: return "up";
        case State::Stopping: return "stopping";
    }
    return "?";
}

const char *OtaApSession::request_axis(AxisID axis, bool allow_downgrades, bool force, uint8_t gateway_id, uint32_t parallel,
                                       bool console) {
    if (!MessageTools::check_axis_id(axis)) return OtaAp::k_refused_invalid_axis;
    if (_state == State::Stopping) return OtaAp::k_refused_stopping;
    uint8_t k = (uint8_t)axis;
    if (_state == State::Idle) {
        // A new session: its status masks start empty. Any record of the
        // previous session was flushed by the poll() that ended it.
        _queued_mask = _confirmed_mask = _failed_mask = 0;
        _axis_dirty = 0;
        _session_detail = "";
        for (auto &rate : _axis_rate) rate = OtaAp::StatusRate();
        _session_rate = OtaAp::StatusRate();
        _progress_budget = OtaAp::StatusBudget();
        _batch = OtaAp::Batch();  // sequential unless the request says otherwise
        _console_retries = console;
        _final_round_used = false;
        _final_candidates = 0;
    } else if (!console && _console_retries) {
        // The host takes over a console session: it retries, we don't.
        _console_retries = false;
        _final_candidates = 0;
    }
    // The latest non-zero batch size wins, also on a duplicate. Lowering it
    // never stops an axis already in flight; it only delays the next one.
    if (parallel) {
        uint8_t n = OtaAp::clamp_parallel(parallel);
        if (n != _batch.parallel) {
            log_line("OTA AP: batch size %u (%u requested)", (unsigned)n, (unsigned)parallel);
            _batch.parallel = n;
        }
    }
    if (_state != State::Idle) {
        // Already running or queued: a duplicate request. Still answered with
        // the axis' current record, so the host always hears back.
        bool duplicate = is_active(k);
        for (uint8_t i = 0; i < _queue_len && !duplicate; i++) duplicate = (_queue[i] == k);
        if (duplicate) {
            mark_axis_dirty(k);
            return nullptr;
        }
    }
    if (_queue_len >= OtaAp::k_max_axes) return OtaAp::k_refused_queue_full;
    AxisRun &run = _runs[k - 1];
    run = AxisRun();
    run.axis = k;
    run.force = force;
    run.allow_downgrades = allow_downgrades;
    _attempts[k - 1] = 0;
    _rollbacks[k - 1] = 0;
    _final_candidates &= (uint8_t)~(1u << (k - 1));
    _queue[_queue_len++] = k;
    _queued_mask |= (uint8_t)(1u << (k - 1));
    _confirmed_mask &= (uint8_t)~(1u << (k - 1));  // a retry of a finished axis
    _failed_mask &= (uint8_t)~(1u << (k - 1));
    mark_axis_dirty(k);
    log_line("OTA AP: axis %u queued (%u in queue%s%s)", (unsigned)k, (unsigned)_queue_len, force ? ", force" : "",
        allow_downgrades ? ", downgrades allowed" : "");
    if (_state == State::Idle) begin_session(gateway_id);
    return nullptr;
}

void OtaApSession::begin_session(uint8_t gateway_id) {
    uint32_t now = millis();
    _t_start_ms = now;
    _t_state_ms = now;
    _t_last_activity_ms = now;
    _t_last_station_poll_ms = now;
    _stations = 0;
    _confirmed = 0;
    _failed = 0;
    _active_mask = 0;
    memset(_bytes, 0, sizeof(_bytes));
    _host[0] = '\0';
    _host_seen = _hooks.host_connected && _hooks.host_connected();
    for (auto &info : _info) info = AxisObservation();
    // Fresh credentials per session, from the hardware RNG (RF is about to be
    // on, so esp_random() is true random). Never stored, never sent to the PC,
    // never logged: they only travel over ISO-TP to the axes.
    OtaAp::make_ssid(_ssid, sizeof(_ssid), gateway_id, esp_random());
    OtaAp::make_password(_password, []() { return (uint32_t)esp_random(); });

    if (!OtaApServer::start(VERSION, CONTROL_BOARD, k_max_http_workers)) {
        log_line("OTA AP: session refused, HTTP server %s", OtaApServer::is_running() ? "still shutting down" : OtaApServer::error());
        abort_all("ap_start", now);
        _session_detail = "ap_start";
        set_state(State::Idle, now);
        return;
    }
    set_state(State::Scanning, now);
    log_line("OTA AP: session start, serving v%s; scanning for a channel", VERSION);
    // The scan needs STA mode; the AP itself runs alone (WIFI_AP) afterwards.
    WiFi.mode(WIFI_STA);
    if (WiFi.scanNetworks(true, false, false, k_scan_ms_per_channel) == WIFI_SCAN_FAILED) {
        log_line("OTA AP: channel scan could not start, using channel 6");
        bring_up_ap(6);
    }
}

void OtaApSession::bring_up_ap(uint8_t channel) {
    uint32_t now = millis();
    _channel = channel;
    // Room for the largest batch plus slack (a stale station from a retry must
    // not lock out the next axis) and for every queued axis; cap 8. Phase 4:
    // independent of the current batch, which a later request may raise.
    _max_connections = OtaAp::ap_max_stations(_queue_len);
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(_ssid, _password, channel, 0 /*not hidden*/, _max_connections, false, WIFI_AUTH_WPA2_PSK)) {
        log_line("OTA AP: softAP() failed");
        abort_all("ap_start", now);
        stop("ap_start");
        return;
    }
    WiFi.setTxPower(k_ap_tx_power);
    int8_t quarter_dbm = 0;
    esp_wifi_get_max_tx_power(&quarter_dbm);
    log_line("OTA AP: AP '%s' on channel %u, WPA2 (16-char session key), TX %.1f dBm, max %u stations", _ssid, (unsigned)channel,
        quarter_dbm * 0.25f, (unsigned)_max_connections);
    set_state(State::Starting, now);
}

void OtaApSession::stop(const char *why) {
    if (_state == State::Idle) {
        // Answer a stop with nothing to stop; keeps "every request gets a
        // record" true for the host's old-gateway detection.
        _session_detail = "not_running";
        _session_dirty = true;
        return;
    }
    if (_state == State::Stopping) return;
    uint32_t now = millis();
    // Settle the active axes first: the host confirms an axis from the relayed
    // DeviceInfo and may send its stop before our next poll() has stepped that
    // axis to Confirmed. It would otherwise be logged/reported as "aborted".
    if (_state == State::Up) {
        for (uint8_t k = 1; k <= OtaAp::k_max_axes; k++) {
            if (is_active(k)) step_axis(k, now, true);
        }
    }
    abort_all("aborted", now);
    OtaApServer::request_stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_OFF);
    log_line("OTA AP: session stopped (%s) after %.1f s: %u confirmed, %u failed; AP down", why, secs(now - _t_start_ms),
        (unsigned)_confirmed, (unsigned)_failed);
    memset(_password, 0, sizeof(_password));
    _session_detail = why;
    set_state(State::Stopping, now);
}

void OtaApSession::set_state(State state, uint32_t now) {
    _state = state;
    _t_state_ms = now;
    _session_dirty = true;
}

void OtaApSession::abort_all(const char *reason, uint32_t now) {
    _aborting = true;
    _final_candidates = 0;
    for (uint8_t k = 1; k <= OtaAp::k_max_axes; k++) {
        if (!is_active(k)) continue;
        OtaAp::fail(_runs[k - 1], reason, now);
        finish_axis(_runs[k - 1], now);
    }
    while (_queue_len) {
        uint8_t k = _queue[0];
        for (uint8_t i = 1; i < _queue_len; i++) _queue[i - 1] = _queue[i];
        _queue_len--;
        OtaAp::fail(_runs[k - 1], reason, now);
        finish_axis(_runs[k - 1], now);
    }
    _aborting = false;
}

void OtaApSession::finish_axis(AxisRun &run, uint32_t now) {
    uint8_t k = run.axis;
    uint8_t bit = (uint8_t)(1u << (k - 1));
    mark_axis_dirty(k);
    _active_mask &= (uint8_t)~bit;  // frees its batch slot
    _t_last_activity_ms = now;
    if (run.phase == AxisPhase::Confirmed) {
        _confirmed_mask |= bit;
        _confirmed++;
        log_line("OTA AP: axis %u CONFIRMED on v%s, %.1f s after the request", (unsigned)k, VERSION, secs(now - run.t_request_ms));
        return;
    }
    if (!strcmp(run.fail_reason, "rolled_back") && _rollbacks[k - 1] < 255) _rollbacks[k - 1]++;
    // Failed before any relay (offline / relay_failed): still an attempt, so
    // the retries stay bounded.
    if (!run.t_request_ms && _attempts[k - 1] < 255) _attempts[k - 1]++;
    // Console-started session: the gateway applies the plugin's retry policy
    // itself (phase 4, after the user saw a sporadic "OTA: HTTP failed" axis
    // stay failed). Requeued at the end, so the stagger and the other axes'
    // turns are respected.
    if (_console_retries && _state == State::Up && !_aborting) {
        OtaAp::RetryDecision d = OtaAp::retry_decision(run.fail_reason, _attempts[k - 1], _rollbacks[k - 1], _final_round_used);
        if (d == OtaAp::RetryDecision::Retry) {
            log_line("OTA AP: axis %u failed (%s), retry %u/%u", (unsigned)k, run.fail_reason, (unsigned)_attempts[k - 1],
                (unsigned)OtaAp::k_retry_count);
            requeue(k);
            return;
        }
        if (d == OtaAp::RetryDecision::FinalRound) {
            _final_candidates |= bit;
            log_line("OTA AP: axis %u failed (%s) after %u retries; once more in the final round", (unsigned)k, run.fail_reason,
                (unsigned)OtaAp::k_retry_count);
        }
    }
    _failed_mask |= bit;
    _failed++;
    log_line("OTA AP: axis %u FAILED (%s)%s", (unsigned)k, run.fail_reason, run.t_request_ms ? "" : ", never started");
}

// Back into the queue for another attempt (gateway-side retry), keeping its
// flags and its attempt/rollback counts.
void OtaApSession::requeue(uint8_t k) {
    AxisRun &run = _runs[k - 1];
    bool force = run.force, downgrades = run.allow_downgrades;
    run = AxisRun();
    run.axis = k;
    run.force = force;
    run.allow_downgrades = downgrades;
    uint8_t bit = (uint8_t)(1u << (k - 1));
    _failed_mask &= (uint8_t)~bit;
    mark_axis_dirty(k);
    if (_queue_len < OtaAp::k_max_axes) _queue[_queue_len++] = k;
}

uint8_t OtaApSession::in_flight_count(void) const {
    uint8_t n = 0;
    for (uint8_t m = _active_mask; m; m &= (uint8_t)(m - 1)) n++;
    return n;
}

void OtaApSession::dequeue(uint8_t index) {
    for (uint8_t i = index + 1; i < _queue_len; i++) _queue[i - 1] = _queue[i];
    _queue_len--;
}

// Relays the queued axes whose turn it is, in request order. A free batch slot
// and the stagger gate every relay (OtaAp::Batch). An axis that is not online
// on CAN when its turn comes (or whose relay fails) stays queued without a
// slot, so the axes behind it go ahead; it is relayed once it is back, or
// failed after OtaAp::k_online_wait_ms (fix requested by the user: a short CAN
// gap must not skip an axis).
void OtaApSession::serve_queue(uint32_t now) {
    uint8_t i = 0;
    while (i < _queue_len) {
        uint8_t k = _queue[i];
        AxisRun &run = _runs[k - 1];
        bool turn = _batch.may_start(in_flight_count(), now);
        if (!turn && !run.waiting) {
            i++;
            continue;
        }
        bool was_offline = run.waiting && run.offline_now;
        OtaAp::RelayGate gate = OtaAp::relay_gate(run, _hooks.axis_online(AxisID(k)), now);
        if (run.offline_now != was_offline) {
            mark_axis_dirty(k);  // QUEUED + "waiting_online" on, or off again
            if (run.offline_now) {
                log_line("OTA AP: axis %u is not online on CAN, waiting up to %u s for it", (unsigned)k,
                    (unsigned)(OtaAp::k_online_wait_ms / 1000));
            } else {
                log_line("OTA AP: axis %u is back on CAN after %.1f s", (unsigned)k, secs(now - run.t_wait_start_ms));
            }
        }
        if (gate == OtaAp::RelayGate::GiveUp) {
            dequeue(i);
            OtaAp::fail(run, "offline", now);
            finish_axis(run, now);
            continue;
        }
        if (gate == OtaAp::RelayGate::Wait || !turn) {
            i++;
            continue;
        }
        if (relay_axis(k, now)) {
            dequeue(i);
            continue;  // the stagger now holds back the next one
        }
        if (!OtaAp::relay_failed_retry(run, now)) {
            dequeue(i);
            OtaAp::fail(run, "relay_failed", now);
            finish_axis(run, now);
            continue;
        }
        log_line("OTA AP: relay to axis %u failed, retrying", (unsigned)k);
        i++;
    }
}

bool OtaApSession::relay_axis(uint8_t k, uint32_t now) {
    AxisRun &run = _runs[k - 1];
    _bytes[k - 1] = 0;
    run.last_quarter = 0;
    // Counters first, so nothing from an earlier attempt counts for this one.
    OtaApServer::reset_axis(k);
    _info[k - 1] = AxisObservation();
    OtaApServer::allow_axis(k, run.force);

    // A fresh request the unchanged 0.4.x axis already understands (Plan 31
    // §3.5, §4): target AXES_ONLY + its own ID passes its "ignoring request
    // for axis" check; it joins our AP and pulls from our URL.
    Message msg = Message_init_zero;
    msg.which_payload = Message_start_ota_update_tag;
    StartOtaUpdate &req = msg.payload.start_ota_update;
    req.has_wifi_info = true;
    strncpy(req.wifi_info.ssid, _ssid, sizeof(req.wifi_info.ssid) - 1);
    strncpy(req.wifi_info.password, _password, sizeof(req.wifi_info.password) - 1);
    OtaHttp::build_info_url(req.info_json_url, sizeof(req.info_json_url), _host, k);
    req.allow_downgrades = run.allow_downgrades;
    req.target = OtaTarget_OTA_TARGET_AXES_ONLY;  // never AXES_FROM_GATEWAY / ALL: the gateway never updates itself here
    req.target_axis_id = AxisID(k);
    if (!_hooks.relay(AxisID(k), msg)) return false;
    if (_hooks.arm_quiet_window) _hooks.arm_quiet_window();
    OtaAp::on_request_sent(run, now);
    if (_attempts[k - 1] < 255) _attempts[k - 1]++;
    _active_mask |= (uint8_t)(1u << (k - 1));
    _batch.on_relayed(now);  // the next axis waits k_stagger_ms (staggered reboots)
    mark_axis_dirty(k);
    _t_last_activity_ms = now;
    log_line("OTA AP: axis %u told to fetch %s%s%s (%u of %u in flight)", (unsigned)k, req.info_json_url, run.force ? " (force)" : "",
        run.allow_downgrades ? " (downgrades allowed)" : "", (unsigned)in_flight_count(), (unsigned)_batch.parallel);
    return true;
}

void OtaApSession::log_progress(AxisRun &run, const AxisObservation &obs, uint32_t now) {
    if (run.phase != AxisPhase::Downloading) return;
    uint32_t total = OtaApServer::image().len;
    uint8_t q = OtaAp::progress_quarter(obs.bytes_sent, total);
    if (q <= run.last_quarter || q >= 4) return;
    run.last_quarter = q;
    uint32_t elapsed = now - run.t_bin_start_ms;
    log_line("OTA AP: axis %u %u%% (%lu/%lu B, %.0f KB/s)", (unsigned)run.axis, (unsigned)(q * 25), (unsigned long)obs.bytes_sent,
        (unsigned long)total, elapsed ? obs.bytes_sent / 1.024f / elapsed : 0.0f);
}

void OtaApSession::poll(void) {
    uint32_t now = millis();
    if (_state != State::Idle) poll_session(now);
    flush_status(millis());
}

void OtaApSession::poll_session(uint32_t now) {
    switch (_state) {
        case State::Scanning: {
            int16_t n = WiFi.scanComplete();
            if (n == WIFI_SCAN_RUNNING && (now - _t_state_ms) < k_scan_timeout_ms) break;
            uint8_t channels[k_scan_max_aps];
            size_t count = 0;
            for (int16_t i = 0; i < n && count < k_scan_max_aps; i++) channels[count++] = (uint8_t)WiFi.channel(i);
            uint8_t channel = OtaAp::pick_channel(channels, count);
            log_line("OTA AP: scan %s, %d networks; channel %u", n >= 0 ? "done" : "failed/timed out", n >= 0 ? (int)n : 0,
                (unsigned)channel);
            WiFi.scanDelete();
            bring_up_ap(channel);
            break;
        }
        case State::Starting:
            if (OtaApServer::has_failed()) {
                log_line("OTA AP: HTTP server failed: %s", OtaApServer::error());
                abort_all("ap_start", now);
                stop("ap_start");
                break;
            }
            if (OtaApServer::image_state() == OtaApServer::ImageState::Ready && OtaApServer::is_listening()) {
                IPAddress ip = WiFi.softAPIP();
                snprintf(_host, sizeof(_host), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
                OtaApServer::set_host(_host);
                log_line("OTA AP: up after %.1f s, serving http://%s/a/<k>/update_info.json", secs(now - _t_start_ms), _host);
                set_state(State::Up, now);
                _t_last_activity_ms = now;
                break;
            }
            if (now - _t_start_ms >= OtaAp::k_start_timeout_ms) {
                log_line("OTA AP: not up within %u s (image %s)", (unsigned)(OtaAp::k_start_timeout_ms / 1000),
                    OtaApServer::image_state() == OtaApServer::ImageState::Ready ? "ready" : "not ready");
                abort_all("ap_start", now);
                stop("ap_start");
            }
            break;
        case State::Up: {
            if (now - _t_last_station_poll_ms >= k_station_poll_ms) {
                _t_last_station_poll_ms = now;
                uint8_t stations = WiFi.softAPgetStationNum();
                if (stations != _stations) {
                    log_line("OTA AP: %u station(s) connected", (unsigned)stations);
                    _stations = stations;
                }
            }
            uint32_t last_request = OtaApServer::last_request_ms();
            if (last_request && static_cast<int32_t>(last_request - _t_last_activity_ms) > 0) _t_last_activity_ms = last_request;

            // Every axis in flight runs its own state machine and timeouts.
            for (uint8_t k = 1; k <= OtaAp::k_max_axes; k++) {
                if (is_active(k)) step_axis(k, now, true);
            }
            // Fill free batch slots, one relay per k_stagger_ms; axes waiting
            // for CAN don't hold a slot.
            serve_queue(now);
            // Console sessions: the final round, once everything else is done.
            if (_final_candidates && !_active_mask && !_queue_len) {
                _final_round_used = true;
                log_line("OTA AP: final round for the failed axes (mask 0x%02X)", (unsigned)_final_candidates);
                for (uint8_t k = 1; k <= OtaAp::k_max_axes; k++) {
                    if (!(_final_candidates & (1u << (k - 1)))) continue;
                    if (_failed) _failed--;
                    requeue(k);
                }
                _final_candidates = 0;
                serve_queue(now);
            }
            break;
        }
        case State::Stopping:
            if (!OtaApServer::is_running()) {
                set_state(State::Idle, now);  // detail stays: why it stopped
                log_line("OTA AP: session ended");
            }
            return;
        default:
            return;
    }
    if (_state == State::Idle || _state == State::Stopping) return;

    // USB host: a session is tied to a host only once one was seen (the UART0
    // trigger on the bench may run without one).
    bool host = _hooks.host_connected && _hooks.host_connected();
    OtaAp::SessionObservation so;
    so.now_ms = now;
    so.t_start_ms = _t_start_ms;
    so.t_last_activity_ms = _t_last_activity_ms;
    so.axis_in_progress = (_active_mask != 0) || _state != State::Up;
    so.queue_empty = (_queue_len == 0);
    so.host_lost = _host_seen && !host;
    if (host) _host_seen = true;
    OtaAp::StopReason reason = OtaAp::should_stop(so);
    if (reason != OtaAp::StopReason::None) stop(OtaAp::stop_reason_name(reason));
}

void OtaApSession::step_axis(uint8_t k, uint32_t now, bool log_steps) {
    AxisRun &run = _runs[k - 1];
    AxisObservation obs = _info[k - 1];
    OtaApServer::observe(k, obs);
    _bytes[k - 1] = obs.bytes_sent;
    while (OtaAp::step(run, obs, now)) {
        mark_axis_dirty(k);
        if (!log_steps) continue;
        switch (run.phase) {
            case AxisPhase::Joined:
                log_line("OTA AP: axis %u joined, fetched update_info.json %.1f s after the request", (unsigned)k,
                    secs(now - run.t_request_ms));
                break;
            case AxisPhase::DownloadDone: {
                uint32_t ms = now - run.t_bin_start_ms;
                log_line("OTA AP: axis %u download done, %lu B in %.1f s (%.0f KB/s); waiting for it to reboot", (unsigned)k,
                    (unsigned long)run.last_bytes, secs(ms), ms ? run.last_bytes / 1.024f / ms : 0.0f);
                break;
            }
            default:
                break;
        }
    }
    if (log_steps) log_progress(run, obs, now);
    // "JSON, no firmware" is a decision only if the axis' last DeviceInfo
    // explains it; otherwise its HTTP client failed (retryable). Phase 4,
    // after the user's "OTA: HTTP failed" axis.
    if (run.phase == AxisPhase::Failed && !strcmp(run.fail_reason, OtaAp::k_fail_declined)) {
        run.fail_reason = OtaAp::classify_decline(_axis_version[k - 1], _axis_board[k - 1], VERSION, CONTROL_BOARD, run.force,
                                                  run.allow_downgrades);
        if (log_steps) {
            log_line("OTA AP: axis %u fetched update_info.json but no firmware.bin; last DeviceInfo v%s%s -> %s", (unsigned)k,
                _axis_version[k - 1][0] ? _axis_version[k - 1] : "?", run.force ? " (force)" : "", run.fail_reason);
        }
    }
    if (OtaAp::is_finished(run.phase)) finish_axis(run, now);
}

void OtaApSession::on_axis_device_info(AxisID axis, const DeviceInfo &info) {
    if (!MessageTools::check_axis_id(axis)) return;
    strncpy(_axis_version[axis - 1], info.fw_version, sizeof(_axis_version[0]) - 1);
    strncpy(_axis_board[axis - 1], info.board, sizeof(_axis_board[0]) - 1);
    if (_state == State::Idle) return;
    AxisObservation &obs = _info[axis - 1];
    obs.info_seen = true;
    obs.info_rx_ms = millis();
    obs.info_uptime_s = info.uptime_s;
    obs.info_version_match = (strcmp(info.fw_version, VERSION) == 0);
    obs.info_rolled_back = info.rolled_back;
    log_line("OTA AP: axis %u DeviceInfo v%s, up %lu s%s", (unsigned)axis, info.fw_version, (unsigned long)info.uptime_s,
        info.rolled_back ? ", ROLLED BACK" : "");
}

// ---- status to the host (Plan 31 phase 2) ------------------------------------

namespace {
uint8_t wire_phase(AxisPhase phase) {
    switch (phase) {
        case AxisPhase::Queued: return OtaAxisPhase_OTA_AXIS_PHASE_QUEUED;
        case AxisPhase::RequestSent: return OtaAxisPhase_OTA_AXIS_PHASE_REQUEST_SENT;
        case AxisPhase::Joined: return OtaAxisPhase_OTA_AXIS_PHASE_JOINED;
        case AxisPhase::Downloading: return OtaAxisPhase_OTA_AXIS_PHASE_DOWNLOADING;
        case AxisPhase::DownloadDone: return OtaAxisPhase_OTA_AXIS_PHASE_DOWNLOAD_DONE;
        case AxisPhase::Confirmed: return OtaAxisPhase_OTA_AXIS_PHASE_CONFIRMED;
        case AxisPhase::Failed: return OtaAxisPhase_OTA_AXIS_PHASE_FAILED;
    }
    return OtaAxisPhase_OTA_AXIS_PHASE_NONE;
}
}  // namespace

const char *OtaApSession::axis_detail(const AxisRun &run) {
    if (run.phase == AxisPhase::Failed) return run.fail_reason;
    if (run.phase == AxisPhase::Queued && run.waiting && run.offline_now) return OtaAp::k_detail_waiting_online;
    return "";
}

void OtaApSession::send_record(uint8_t axis, uint8_t phase, uint32_t bytes, const char *detail) {
    if (!_hooks.send_status) return;
    OtaSessionStatus st = OtaSessionStatus_init_zero;
    switch (_state) {
        case State::Idle: st.state = OtaSessionState_OTA_SESSION_STATE_IDLE; break;
        case State::Scanning:
        case State::Starting: st.state = OtaSessionState_OTA_SESSION_STATE_STARTING; break;
        case State::Up: st.state = OtaSessionState_OTA_SESSION_STATE_UP; break;
        case State::Stopping: st.state = OtaSessionState_OTA_SESSION_STATE_STOPPING; break;
    }
    st.axis_id = axis ? AxisID(axis) : AxisID_AXIS_UNDEFINED;
    st.phase = (OtaAxisPhase)phase;
    st.bytes_sent = bytes;
    st.bytes_total = OtaApServer::image_state() == OtaApServer::ImageState::Ready ? OtaApServer::image().len : 0;
    if (detail) strncpy(st.detail, detail, sizeof(st.detail) - 1);
    st.queued_axes = _queued_mask;
    st.confirmed_axes = _confirmed_mask;
    st.failed_axes = _failed_mask;
    _hooks.send_status(st);
}

void OtaApSession::report_refusal(AxisID axis, const char *code) {
    send_record(MessageTools::check_axis_id(axis) ? (uint8_t)axis : 0, OtaAxisPhase_OTA_AXIS_PHASE_REFUSED, 0, code);
}

// Records are coalesced: a poll that sees an axis join and start downloading
// sends one record with the latest phase. Axis records go first, so the
// session-end record comes after the axes' final phases.
//
// Phase 4: phase changes of every axis go out at once; progress and heartbeat
// records of the axes in flight share one budget (OtaAp::StatusBudget, <= 4 Hz
// overall), oldest record first, so N axes never mean N x the USB traffic.
void OtaApSession::flush_status(uint32_t now) {
    bool running = (_state != State::Idle && _state != State::Stopping);
    bool due[OtaAp::k_max_axes] = {};
    for (uint8_t k = 1; k <= OtaAp::k_max_axes; k++) {
        uint8_t bit = (uint8_t)(1u << (k - 1));
        if (!(_queued_mask & bit)) continue;
        const AxisRun &run = _runs[k - 1];
        uint32_t bytes = is_active(k) ? _bytes[k - 1] : run.last_bytes;
        if (_axis_dirty & bit) {
            send_record(k, wire_phase(run.phase), bytes, axis_detail(run));
            OtaAp::status_sent(_axis_rate[k - 1], bytes, now);
            _axis_dirty &= (uint8_t)~bit;
            continue;
        }
        // Heartbeat/progress only for the axes being served.
        if (running && is_active(k)) {
            due[k - 1] = OtaAp::status_due(_axis_rate[k - 1], false, run.phase == AxisPhase::Downloading, bytes, now);
        }
    }
    if (OtaAp::budget_allows(_progress_budget, now)) {
        int i = OtaAp::pick_oldest_due(_axis_rate, due, OtaAp::k_max_axes, now);
        if (i >= 0) {
            uint8_t k = (uint8_t)(i + 1);
            const AxisRun &run = _runs[i];
            send_record(k, wire_phase(run.phase), _bytes[i], axis_detail(run));
            OtaAp::status_sent(_axis_rate[i], _bytes[i], now);
            OtaAp::budget_used(_progress_budget, now);
        }
    }
    // Session heartbeat only while nothing is being served (starting, or
    // waiting for the idle timeout); otherwise the axis records carry the state.
    bool live = running && _active_mask == 0;
    if (!_session_dirty && !live) return;
    if (!OtaAp::status_due(_session_rate, _session_dirty, false, 0, now)) return;
    send_record(0, OtaAxisPhase_OTA_AXIS_PHASE_NONE, 0, running ? "" : _session_detail);
    OtaAp::status_sent(_session_rate, 0, now);
    _session_dirty = false;
}

void OtaApSession::print_key_to_uart(void) {
    if (_state == State::Idle || _state == State::Stopping) {
        Serial.printf("ota-ap: no session\n");
        return;
    }
    Serial.printf("ota-ap: SSID '%s' key '%s' (this session only)\n", _ssid, _password);
}

void OtaApSession::log_status(void) {
    if (_state == State::Idle) {
        log_line("OTA AP: idle (image %s)", OtaApServer::image_state() == OtaApServer::ImageState::Ready ? OtaApServer::image().md5 : "not prepared");
        return;
    }
    uint32_t now = millis();
    log_line("OTA AP: %s for %.1f s, '%s' ch %u, %u station(s), %u of %u in flight, %u queued, %u confirmed, %u failed", state_name(_state),
        secs(now - _t_start_ms), _ssid, (unsigned)_channel, (unsigned)_stations, (unsigned)in_flight_count(), (unsigned)_batch.parallel,
        (unsigned)_queue_len, (unsigned)_confirmed, (unsigned)_failed);
    for (uint8_t k = 1; k <= OtaAp::k_max_axes; k++) {
        if (!is_active(k)) continue;
        const AxisRun &run = _runs[k - 1];
        AxisObservation obs;
        OtaApServer::observe(k, obs);
        log_line("OTA AP: axis %u %s for %.1f s, json %lu, bin %lu, %lu/%lu B", (unsigned)k, OtaAp::phase_name(run.phase),
            secs(now - run.t_phase_ms), (unsigned long)obs.json_hits, (unsigned long)obs.bin_requests, (unsigned long)obs.bytes_sent,
            (unsigned long)OtaApServer::image().len);
    }
}
