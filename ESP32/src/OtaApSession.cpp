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
constexpr uint8_t k_max_http_workers = 4;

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

const char *OtaApSession::request_axis(AxisID axis, bool allow_downgrades, bool force, uint8_t gateway_id) {
    if (!MessageTools::check_axis_id(axis)) return OtaAp::k_refused_invalid_axis;
    if (_state == State::Stopping) return OtaAp::k_refused_stopping;
    uint8_t k = (uint8_t)axis;
    if (_state != State::Idle) {
        // Already running or queued: a duplicate request. Still answered with
        // the axis' current record, so the host always hears back.
        bool duplicate = (_active_axis == k);
        for (uint8_t i = 0; i < _queue_len && !duplicate; i++) duplicate = (_queue[i] == k);
        if (duplicate) {
            mark_axis_dirty(k);
            return nullptr;
        }
    }
    if (_queue_len >= OtaAp::k_max_axes) return OtaAp::k_refused_queue_full;
    if (_state == State::Idle) {
        // A new session: its status masks start empty. Any record of the
        // previous session was flushed by the poll() that ended it.
        _queued_mask = _confirmed_mask = _failed_mask = 0;
        _axis_dirty = 0;
        _session_detail = "";
        for (auto &rate : _axis_rate) rate = OtaAp::StatusRate();
        _session_rate = OtaAp::StatusRate();
    }
    AxisRun &run = _runs[k - 1];
    run = AxisRun();
    run.axis = k;
    run.force = force;
    run.allow_downgrades = allow_downgrades;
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
    _active_axis = 0;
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
    // Room for every queued axis, so a stale station from a retry can't lock
    // out the next one (sequential v1 needs only one). Default 4, cap 8.
    _max_connections = _queue_len > OtaAp::k_default_max_connections ? _queue_len : OtaAp::k_default_max_connections;
    if (_max_connections > OtaAp::k_max_axes) _max_connections = OtaAp::k_max_axes;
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
    // Settle the active axis first: the host confirms an axis from the relayed
    // DeviceInfo and may send its stop before our next poll() has stepped that
    // axis to Confirmed. It would otherwise be logged/reported as "aborted".
    if (_active_axis && _state == State::Up) {
        AxisRun &run = _runs[_active_axis - 1];
        AxisObservation obs = _info[_active_axis - 1];
        OtaApServer::observe(_active_axis, obs);
        while (OtaAp::step(run, obs, now)) mark_axis_dirty(run.axis);
        if (OtaAp::is_finished(run.phase)) finish_axis(run, now);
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
    if (_active_axis) {
        OtaAp::fail(_runs[_active_axis - 1], reason, now);
        finish_axis(_runs[_active_axis - 1], now);
    }
    while (_queue_len) {
        uint8_t k = _queue[0];
        for (uint8_t i = 1; i < _queue_len; i++) _queue[i - 1] = _queue[i];
        _queue_len--;
        OtaAp::fail(_runs[k - 1], reason, now);
        finish_axis(_runs[k - 1], now);
    }
}

void OtaApSession::finish_axis(AxisRun &run, uint32_t now) {
    uint8_t bit = (uint8_t)(1u << (run.axis - 1));
    mark_axis_dirty(run.axis);
    if (run.phase == AxisPhase::Confirmed) {
        _confirmed_mask |= bit;
        _confirmed++;
        log_line("OTA AP: axis %u CONFIRMED on v%s, %.1f s after the request", (unsigned)run.axis, VERSION, secs(now - run.t_request_ms));
    } else {
        _failed_mask |= bit;
        _failed++;
        log_line("OTA AP: axis %u FAILED (%s)%s", (unsigned)run.axis, run.fail_reason,
            run.t_request_ms ? "" : ", never started");
    }
    if (_active_axis == run.axis) _active_axis = 0;
    _t_last_activity_ms = now;
}

void OtaApSession::start_next_axis(uint32_t now) {
    uint8_t k = _queue[0];
    for (uint8_t i = 1; i < _queue_len; i++) _queue[i - 1] = _queue[i];
    _queue_len--;
    AxisRun &run = _runs[k - 1];
    _active_axis = k;
    _active_bytes = 0;
    if (!_hooks.axis_online(AxisID(k))) {
        OtaAp::fail(run, "offline", now);
        finish_axis(run, now);
        return;
    }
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
    if (!_hooks.relay(AxisID(k), msg)) {
        OtaAp::fail(run, "relay_failed", now);
        finish_axis(run, now);
        return;
    }
    if (_hooks.arm_quiet_window) _hooks.arm_quiet_window();
    OtaAp::on_request_sent(run, now);
    mark_axis_dirty(k);
    _last_quarter = 0;
    _t_last_activity_ms = now;
    log_line("OTA AP: axis %u told to fetch %s%s%s", (unsigned)k, req.info_json_url, run.force ? " (force)" : "",
        run.allow_downgrades ? " (downgrades allowed)" : "");
}

void OtaApSession::log_progress(AxisRun &run, const AxisObservation &obs, uint32_t now) {
    if (run.phase != AxisPhase::Downloading) return;
    uint32_t total = OtaApServer::image().len;
    uint8_t q = OtaAp::progress_quarter(obs.bytes_sent, total);
    if (q <= _last_quarter || q >= 4) return;
    _last_quarter = q;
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

            if (_active_axis) {
                AxisRun &run = _runs[_active_axis - 1];
                AxisObservation obs = _info[_active_axis - 1];
                OtaApServer::observe(_active_axis, obs);
                _active_bytes = obs.bytes_sent;
                while (OtaAp::step(run, obs, now)) {
                    mark_axis_dirty(run.axis);
                    switch (run.phase) {
                        case AxisPhase::Joined:
                            log_line("OTA AP: axis %u joined, fetched update_info.json %.1f s after the request", (unsigned)run.axis,
                                secs(now - run.t_request_ms));
                            break;
                        case AxisPhase::DownloadDone: {
                            uint32_t ms = now - run.t_bin_start_ms;
                            log_line("OTA AP: axis %u download done, %lu B in %.1f s (%.0f KB/s); waiting for it to reboot", (unsigned)run.axis,
                                (unsigned long)run.last_bytes, secs(ms), ms ? run.last_bytes / 1.024f / ms : 0.0f);
                            break;
                        }
                        default:
                            break;
                    }
                }
                log_progress(run, obs, now);
                if (OtaAp::is_finished(run.phase)) finish_axis(run, now);
            }
            if (!_active_axis && _queue_len) start_next_axis(now);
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
    so.axis_in_progress = (_active_axis != 0) || _state != State::Up;
    so.queue_empty = (_queue_len == 0);
    so.host_lost = _host_seen && !host;
    if (host) _host_seen = true;
    OtaAp::StopReason reason = OtaAp::should_stop(so);
    if (reason != OtaAp::StopReason::None) stop(OtaAp::stop_reason_name(reason));
}

void OtaApSession::on_axis_device_info(AxisID axis, const DeviceInfo &info) {
    if (_state == State::Idle || !MessageTools::check_axis_id(axis)) return;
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
void OtaApSession::flush_status(uint32_t now) {
    bool running = (_state != State::Idle && _state != State::Stopping);
    for (uint8_t k = 1; k <= OtaAp::k_max_axes; k++) {
        uint8_t bit = (uint8_t)(1u << (k - 1));
        if (!(_queued_mask & bit)) continue;
        const AxisRun &run = _runs[k - 1];
        bool changed = (_axis_dirty & bit) != 0;
        bool live = running && (k == _active_axis);  // heartbeat/progress only for the axis being served
        if (!changed && !live) continue;
        uint32_t bytes = (k == _active_axis) ? _active_bytes : run.last_bytes;
        if (!OtaAp::status_due(_axis_rate[k - 1], changed, run.phase == AxisPhase::Downloading, bytes, now)) continue;
        send_record(k, wire_phase(run.phase), bytes, run.phase == AxisPhase::Failed ? run.fail_reason : "");
        OtaAp::status_sent(_axis_rate[k - 1], bytes, now);
        _axis_dirty &= (uint8_t)~bit;
    }
    // Session heartbeat only while nothing is being served (starting, or
    // waiting for the idle timeout); otherwise the axis record carries the state.
    bool live = running && _active_axis == 0;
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
    log_line("OTA AP: %s for %.1f s, '%s' ch %u, %u station(s), active axis %u, %u queued, %u confirmed, %u failed", state_name(_state),
        secs(now - _t_start_ms), _ssid, (unsigned)_channel, (unsigned)_stations, (unsigned)_active_axis, (unsigned)_queue_len,
        (unsigned)_confirmed, (unsigned)_failed);
    if (_active_axis) {
        const AxisRun &run = _runs[_active_axis - 1];
        AxisObservation obs;
        OtaApServer::observe(_active_axis, obs);
        log_line("OTA AP: axis %u %s for %.1f s, json %lu, bin %lu, %lu/%lu B", (unsigned)run.axis, OtaAp::phase_name(run.phase),
            secs(now - run.t_phase_ms), (unsigned long)obs.json_hits, (unsigned long)obs.bin_requests, (unsigned long)obs.bytes_sent,
            (unsigned long)OtaApServer::image().len);
    }
}
