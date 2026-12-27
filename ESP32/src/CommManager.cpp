#include <CANManager.h>
#include <CommManager.h>
#include <ConfigManager.h>
#include <DiyUsb.h>
#include <Esp.h>
#include <esp_heap_caps.h>
#include <Joystick_ESP32S2.h>
#include <LogOutput.h>
#include <OtaRollback.h>
#include <OtaSelfTest.h>
#include <SerialManager.h>
#include <Version.h>
#include <Version_Board.h>

#include "queue.h"

// RTDebugOutputService debugOutput = RTDebugOutputService();
QueueHandle_t _log_queue_data;

#ifndef GIT_HASH
    #define GIT_HASH ""
#endif

namespace {
constexpr uint32_t k_ota_wifi_timeout_us = 20000000;

// WiFi diagnostics for OTA. The disconnect event fires on the Arduino event task;
// it only records the reason here, the OTA state machine logs it from its own task.
// The event task writes the reason/BSSID/RSSI fields, then bumps the count; the
// OTA task reads them when it sees a new count. A torn read between two events
// only mislabels one diagnostic line, so no lock.
volatile uint8_t s_wifi_last_reason = 0;
volatile int8_t s_wifi_last_rssi = 0;
volatile uint8_t s_wifi_last_bssid[6] = {};
volatile uint32_t s_wifi_fail_count = 0;
uint32_t s_wifi_fail_logged = 0;
uint8_t s_wifi_reason_logged = 0;
uint8_t s_wifi_bssid_logged[6] = {};
bool s_wifi_event_registered = false;

void on_wifi_sta_disconnected(arduino_event_id_t, arduino_event_info_t info) {
    s_wifi_last_reason = info.wifi_sta_disconnected.reason;
    s_wifi_last_rssi = info.wifi_sta_disconnected.rssi;
    for (int i = 0; i < 6; i++) s_wifi_last_bssid[i] = info.wifi_sta_disconnected.bssid[i];
    s_wifi_fail_count = s_wifi_fail_count + 1;
}

const char *wifi_auth_name(wifi_auth_mode_t mode) {
    switch (mode) {
        case WIFI_AUTH_OPEN: return "open";
        case WIFI_AUTH_WEP: return "WEP";
        case WIFI_AUTH_WPA_PSK: return "WPA";
        case WIFI_AUTH_WPA2_PSK: return "WPA2";
        case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2";
        case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-Enterprise";
        case WIFI_AUTH_WPA3_PSK: return "WPA3";
        case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3";
        case WIFI_AUTH_OWE: return "OWE";
        default: return "other";
    }
}

// Max matching APs listed per scan (each is one log line).
constexpr int k_wifi_scan_max_listed = 8;

const char *wifi_reason_name(uint8_t reason) {
    switch (reason) {
        case WIFI_REASON_NO_AP_FOUND: return "no AP with this SSID found";
        case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY: return "no AP with compatible security (2.4 GHz WPA2/WPA3?)";
        case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD: return "AP security below WPA2";
        case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD: return "AP signal too weak";
        case WIFI_REASON_AUTH_FAIL: return "authentication failed";
        case WIFI_REASON_AUTH_EXPIRE: return "authentication expired";
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
        case WIFI_REASON_HANDSHAKE_TIMEOUT: return "handshake timeout (wrong password?)";
        case WIFI_REASON_ASSOC_FAIL: return "association failed";
        case WIFI_REASON_BEACON_TIMEOUT: return "beacon timeout (signal lost)";
        case WIFI_REASON_CONNECTION_FAIL: return "connection failed";
        case WIFI_REASON_STA_LEAVING: return "AP sent the station away (steering / min-RSSI / roaming?)";
        default: return "other";
    }
}
constexpr uint32_t k_axis_ota_quiet_window_us = 180000000;
constexpr uint8_t k_force_pos_decimation = 10;

void copy_string(char *dest, size_t dest_len, const char *src) {
    if (!dest || dest_len == 0) return;
    if (!src) {
        dest[0] = '\0';
        return;
    }
    strncpy(dest, src, dest_len - 1);
    dest[dest_len - 1] = '\0';
}

bool time_reached(uint32_t now, uint32_t deadline) {
    return static_cast<int32_t>(now - deadline) >= 0;
}

bool has_multiple_linked_axes(const AxisID *linked_axes) {
    if (!linked_axes) return false;
    uint8_t count = 0;
    for (uint8_t idx = 0; idx < (sizeof(FunctionBase::linked_axes) / sizeof(FunctionBase::linked_axes[0])); idx++) {
        AxisID axis_id = AxisID(linked_axes[idx] & AxisID_AXIS_ID_MASK);
        if (!MessageTools::check_axis_id(axis_id)) return false;
        count++;
        if (count > 1) return true;
    }
    return false;
}
}  // namespace

Joystick_ _joystick =
    Joystick_(JOYSTICK_DEFAULT_REPORT_ID, JOYSTICK_TYPE_GAMEPAD, CommManager::JOYSTICK_BUTTON_COUNT, 0,  // Button Count, Hat Switch Count
              true, true, true,                                                                          // X, Y, Z
              true, true, true,                                                                          // Rx, Ry, Rz
              true, true,                                                                                // rudder, throttle
              true, true, true);                                                                         // accelerator, brake, steering

void CommManager::periodic_task_func(void) {
    if (!_config_manager_initialized && (_config_manager->get_mode() != ConfigManager::MODE_UNDEFINED)) {
        setup_can(_can_config);
        setup_joystick();
        _config_manager_initialized = true;
        refresh_force_pos_rate(_config_manager->get_function_config()->base.linked_axes);
    } else {
        if (!_physics_task_started || _ota_state != OtaState::OTA_IDLE) {
            // process() is usually called by the physics task, but it hasn't been
            // started yet (gateway) or is suspended during OTA. Pump it here so
            // CAN/ISOTP keeps flowing — notably axis log egress to the gateway,
            // which otherwise goes silent while updating. (During the blocking
            // download itself periodic_task can't loop, so logs still pause then.)
            process();
        }
        can_manager.process_isotp();
        uint32_t now = micros();
        if ((now - ti_last_state_updates) > 10000) {
            ti_last_state_updates = now;
            uint8_t online_flags = 0;
            if (is_gateway()) {
                for (uint8_t axis_idx = 0; axis_idx < MessageTools::MAX_AXES_COUNT; axis_idx++) {
                    AxisID axis_id = MessageTools::axis_id_from_index(axis_idx);
                    send_axis_state_message(axis_id, online_flags);
                }
            } else {
                send_axis_state_message(get_axis_id(), online_flags);
            }
            send_gateway_state_message(_config_manager->get_gateway_id(), online_flags);
        }
        if ((now - ti_last_joystick_update) > 10000) {
            ti_last_joystick_update = now;
            send_joystick_values();
        }
        if (is_gateway()) {
            // Master DDS phase advance every periodic tick (~1 ms);
            // broadcast 0x0F0 sync frame at 100 Hz.
            _master_dds.tick(now);
            if ((now - _ti_last_dds_sync) > 10000 && active_downlink_channel != nullptr) {
                _ti_last_dds_sync = now;
                active_downlink_channel->send_dds_sync(
                    _master_dds.get_fundamental(0), _master_dds.get_phase(0),
                    _master_dds.get_fundamental(1), _master_dds.get_phase(1));
            }
        }
        if (is_gateway()) {
            update_can_bus_stats(now);
            update_debug_stream_gateway();
        } else if (_is_axis) {
            update_debug_stream_axis();
        }
        // Gateway: re-send DeviceInfo whenever a host (re)opens the USB port, not
        // just once after boot. A USB-only reconnect (hub/cable/EMI) then reports
        // a long uptime, a real reboot a short one plus its reset reason.
        // DTR only (DiyUsb::host_connected): the plugin never raises RTS, so the
        // core's `(bool)cdc()` (DTR && RTS) missed every plugin open.
        if (is_gateway()) {
            bool host = DiyUsb::host_connected();
            if (host && !_host_connected) {
                _device_info_sent = false;
                _host_edge_us = now;
                _info_repeat_idx = 0;
                _host_frame_seen = false;
            }
            if (!host && _host_connected) {
                // Plan 32 §2.2: nobody reads the stream any more, free the bus now
                // rather than after the lease.
                gateway_debug_stop_all("USB host gone");
            }
            _host_connected = host;
        }
        if (!_device_info_sent) {
            _device_info_sent = send_device_info(is_gateway() ? CommChannel::USB_SERIAL : CommChannel::ISOTP);
        } else if (is_gateway() && _host_connected && _info_repeat_idx < k_info_repeats && !_host_frame_seen) {
            // Same schedule as the InputController's Info: 250 ms, 1 s, 2.5 s after
            // the DTR edge, stopped by the first frame the host sends.
            static constexpr uint32_t k_info_repeat_us[k_info_repeats] = {250000, 1000000, 2500000};
            if ((now - _host_edge_us) >= k_info_repeat_us[_info_repeat_idx]) {
                _info_repeat_idx++;
                send_device_info(CommChannel::USB_SERIAL);
            }
        }
    }
    update_joystick_state();
    update_ota_state();
    update_ota_self_test();
    if (is_gateway()) {
        process_ota_ap_requests();
        _ota_ap.poll();
    }
    pump_log(5);
}

// Plan 31 phase 1. Why a gateway refuses to start/extend an AP session.
const char *CommManager::ota_ap_refusal(void) {
    // The radio can't be a STA on the household channel and an AP on ours at
    // the same time without constraining the channel; the two never overlap.
    if (_ota_state != OTA_IDLE) return OtaAp::k_refused_sta_ota;
    // Decision: an unconfirmed image (installed by OTA, self-test pending) is
    // not served. If it is broken it would be pushed to every axis before the
    // gateway proved it, and its own rollback would then leave the gateway and
    // the axes on different versions. USB-flashed images are never pending
    // (no otadata entry), so this only delays an OTA'd gateway by <= 10-120 s.
    if (OtaRollback::pending_verify()) return OtaAp::k_refused_unconfirmed;
    return nullptr;
}

// StartOtaUpdate{target = OTA_TARGET_AXES_FROM_GATEWAY} from the host. A valid
// target_axis_id queues that axis; parallel_axes (phase 4) sets how many are
// served at once (0 = unchanged, 1 for a new session); AXIS_UNDEFINED ends the
// session. wifi_info/info_json_url of the request are ignored: the gateway
// makes its own credentials and URLs.
//
// Runs on SerialManagerTask. The session (queue, state, status records) is
// owned by CommManagerTask, which polls it, so the request only goes into a
// small mailbox here; process_ota_ap_requests() handles it within ~1 ms.
void CommManager::handle_ota_ap_request(const StartOtaUpdate &request) {
    OtaApHostRequest req;
    req.axis = (uint8_t)request.target_axis_id;
    req.allow_downgrades = request.allow_downgrades;
    req.force = request.force;
    req.parallel = request.parallel_axes > 255 ? 255 : (uint8_t)request.parallel_axes;
    if (!_ota_ap_requests || xQueueSend(_ota_ap_requests, &req, 0) != pdTRUE) {
        LogOutput::printf("OTA AP: request for axis %d dropped (mailbox full)", int(req.axis));
    }
}

// CommManagerTask. Every request is answered with at least one OtaSessionStatus
// record (accepted -> the axis' record, refused -> REFUSED, stop -> the
// session's), which the plugin's old-gateway detection relies on.
void CommManager::process_ota_ap_requests(void) {
    OtaApHostRequest req;
    while (_ota_ap_requests && xQueueReceive(_ota_ap_requests, &req, 0) == pdTRUE) {
        AxisID axis = AxisID(req.axis);
        if (!MessageTools::check_axis_id(axis)) {
            _ota_ap.stop("host_request");
            continue;
        }
        const char *refusal = ota_ap_refusal();
        if (!refusal) refusal = _ota_ap.request_axis(axis, req.allow_downgrades, req.force, get_gateway_id(), req.parallel);
        if (refusal) {
            LogOutput::printf("OTA AP: request for axis %d refused: %s", int(axis), OtaAp::refusal_text(refusal));
            _ota_ap.report_refusal(axis, refusal);
        }
    }
}

// Plan 31 phase 0: decide when an OTA-installed image (PENDING_VERIFY) is good
// enough to keep. Until then any reset rolls it back (see OtaRollback.cpp);
// conditions and timings are in OtaSelfTest.h. Runs on CommManagerTask, which
// owns all inputs except the physics heartbeat (a counter, sampled here).
void CommManager::update_ota_self_test() {
    if (_self_test_done || !OtaRollback::pending_verify()) return;
    uint32_t now_ms = millis();
    if ((now_ms - _ti_last_self_test_ms) < 250) return;
    _ti_last_self_test_ms = now_ms;

    uint32_t heartbeat = _physics_heartbeat;
    if (heartbeat != _physics_heartbeat_seen) {
        _physics_heartbeat_seen = heartbeat;
        _ti_physics_heartbeat_ms = now_ms;
    }

    OtaSelfTest::Inputs in;
    in.uptime_ms = now_ms;
    in.pending_verify = true;
    in.ota_active = (_ota_state != OTA_IDLE);
    in.setup_done = _setup_done;
    in.role = !_config_manager_initialized ? OtaSelfTest::Role::Unknown
              : (_is_axis ? OtaSelfTest::Role::Axis : OtaSelfTest::Role::Gateway);
    in.physics_started = _physics_task_started;
    in.physics_run_ms = _physics_task_started ? (now_ms - _physics_start_ms) : 0;
    in.physics_idle_ms = (_physics_heartbeat_seen != 0) ? (now_ms - _ti_physics_heartbeat_ms) : UINT32_MAX;
    if (in.role == OtaSelfTest::Role::Axis) {
        in.can_online = can_manager.is_bus_online();
        in.gateway_seen = can_manager.is_gateway_online();
    } else if (in.role == OtaSelfTest::Role::Gateway) {
        // DTR only: `(bool)cdc()` also needs RTS, which the plugin never raises.
        in.usb_host = DiyUsb::host_connected();
        // "CAN up" on the gateway means an axis answered: the bus state alone
        // reads ONLINE without any peer (see CANManager::is_bus_online).
        for (uint8_t axis_idx = 0; axis_idx < MessageTools::MAX_AXES_COUNT; axis_idx++) {
            if (can_manager.is_online(MessageTools::axis_id_from_index(axis_idx))) {
                in.axis_seen = true;
                break;
            }
        }
    }

    OtaSelfTest::Decision decision = OtaSelfTest::evaluate(in);
    if (decision == OtaSelfTest::Decision::ValidHealthy || decision == OtaSelfTest::Decision::ValidFallback) {
        bool fallback = (decision == OtaSelfTest::Decision::ValidFallback);
        _self_test_done = true;
        char line[MAX_LOG_LINE_LENGTH] = {};
        if (!OtaRollback::mark_valid(fallback)) {
            snprintf(line, sizeof(line), "OTA self-test: esp_ota_mark_app_valid_cancel_rollback FAILED, v%s rolls back at the next reset", VERSION);
        } else if (fallback) {
            snprintf(line, sizeof(line), "OTA self-test: v%s marked valid by the %u s bench fallback (missing: %s)", VERSION,
                     (unsigned)(OtaSelfTest::k_fallback_uptime_ms / 1000), OtaSelfTest::missing(in));
        } else if (in.role == OtaSelfTest::Role::Axis) {
            snprintf(line, sizeof(line), "OTA self-test: v%s marked valid after %.1f s (physics running, CAN online, gateway seen)", VERSION,
                     now_ms / 1000.0f);
        } else {
            snprintf(line, sizeof(line), "OTA self-test: v%s marked valid after %.1f s (%s%s%s)", VERSION, now_ms / 1000.0f,
                     in.usb_host ? "USB host" : "", (in.usb_host && in.axis_seen) ? ", " : "", in.axis_seen ? "axis on CAN" : "");
        }
        // UART0 too: the line that matters when the USB side is the problem.
        Serial.printf("%s\n", line);
        LogOutput::printf("%s", line);
        return;
    }
    // Only reachable without validation if a basic condition fails (no role,
    // physics dead): say once that this image will not survive a reset.
    if (!_self_test_stuck_logged && in.uptime_ms >= OtaSelfTest::k_fallback_uptime_ms) {
        _self_test_stuck_logged = true;
        char line[MAX_LOG_LINE_LENGTH] = {};
        snprintf(line, sizeof(line), "OTA self-test: v%s still unconfirmed after %u s (%s), rolls back at the next reset", VERSION,
                 (unsigned)(in.uptime_ms / 1000), OtaSelfTest::missing(in));
        Serial.printf("%s\n", line);
        LogOutput::printf("%s", line);
    }
}

void CommManager::setup_joystick() {
    // Unique PID per device so the OS distinguishes them reliably.
    // Gateway N: 0x8210 + N  (gateway 1 = 0x8211 for backward compat)
    // Axis N:    0x8220 + N
    uint16_t pid;
    if (_is_gateway) {
        pid = 0x8210 + get_gateway_id();
        snprintf(_usb_product_name, sizeof(_usb_product_name) - 1, "DIY-FFB-Gateway-%d", get_gateway_id());
    } else {
        pid = 0x8220 + get_axis_id();
        snprintf(_usb_product_name, sizeof(_usb_product_name) - 1, "DIY-FFB-Axis-%d", get_axis_id());
    }
    DiyUsb::start(0x303b, pid, _usb_product_name, "OpenSource");
    switch_joystick_state(JOYSTICK_USB_UP);
}

void CommManager::update_joystick_state() {
    switch (_joystick_state) {
        case JOYSTICK_USB_UP:
            if ((micros() - _ti_joystick_state) > 1000000) {
                _joystick.setXAxisRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setYAxisRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setZAxisRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setRxAxisRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setRyAxisRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setRzAxisRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setRudderRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setThrottleRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setAcceleratorRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setBrakeRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.setSteeringRange(JOYSTICK_MIN, JOYSTICK_MAX);
                _joystick.begin(false);
                switch_joystick_state(JOYSTICK_PRE_READY);
            }
            break;
        case JOYSTICK_PRE_READY:
            if ((micros() - _ti_joystick_state) > 100000) {
                switch_joystick_state(JOYSTICK_READY);
            }
        default:
            break;
    }
}

void CommManager::update_ota_state() {
    ESP32OTAPull::ErrorCode result;
    switch (_ota_state) {
        case OTA_PREPARE_WIFI:
            if ((micros() - _ti_ota_state) > 100000) {
                // TODO: Deinit ESPNow
                LogOutput::printf("OTA: Initializing WiFi...");
                if (!s_wifi_event_registered) {
                    WiFi.onEvent(on_wifi_sta_disconnected, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
                    s_wifi_event_registered = true;
                }
                s_wifi_fail_count = 0;
                s_wifi_fail_logged = 0;
                s_wifi_reason_logged = 0;
                memset(s_wifi_bssid_logged, 0, sizeof(s_wifi_bssid_logged));
                // Diagnostic scan first: list every AP broadcasting the SSID (channel,
                // signal, security), so a failing join can be traced to a specific AP.
                // Async, so the comm loop keeps running during the ~2-4 s scan.
                WiFi.mode(WIFI_STA);
                if (WiFi.scanNetworks(true) == WIFI_SCAN_FAILED) {
                    LogOutput::printf("OTA: WiFi scan could not start, connecting anyway");
                    connect_ota_wifi();
                } else {
                    switch_ota_state(OTA_SCAN_WIFI);
                }
            }
            break;
        case OTA_SCAN_WIFI: {
            int16_t n = WiFi.scanComplete();
            if (n == WIFI_SCAN_RUNNING && (micros() - _ti_ota_state) < 10000000) break;
            if (n < 0) {
                LogOutput::printf("OTA: WiFi scan failed or timed out, connecting anyway");
            } else {
                int matches = 0;
                for (int16_t i = 0; i < n; i++) {
                    if (WiFi.SSID(i) != _wifi_info.ssid) continue;
                    if (++matches <= k_wifi_scan_max_listed) {
                        LogOutput::printf("OTA: AP %s  ch %d  %d dBm  %s", WiFi.BSSIDstr(i).c_str(), (int)WiFi.channel(i),
                                          (int)WiFi.RSSI(i), wifi_auth_name(WiFi.encryptionType(i)));
                    }
                }
                if (matches == 0) {
                    LogOutput::printf("OTA: SSID '%s' not seen in scan (%d networks found; 2.4 GHz only)", _wifi_info.ssid, (int)n);
                } else {
                    LogOutput::printf("OTA: %d AP(s) broadcast '%s', %d networks in total", matches, _wifi_info.ssid, (int)n);
                }
            }
            WiFi.scanDelete();
            connect_ota_wifi();
            break;
        }
        case OTA_WAIT_FOR_WIFI:
            // Log each failed attempt whose reason differs from the last one logged
            // (the core retries on its own; identical retries would only spam).
            if (s_wifi_fail_count != s_wifi_fail_logged) {
                s_wifi_fail_logged = s_wifi_fail_count;
                uint8_t reason = s_wifi_last_reason;
                uint8_t bssid[6];
                for (int i = 0; i < 6; i++) bssid[i] = s_wifi_last_bssid[i];
                if (reason != s_wifi_reason_logged || memcmp(bssid, s_wifi_bssid_logged, sizeof(bssid)) != 0) {
                    s_wifi_reason_logged = reason;
                    memcpy(s_wifi_bssid_logged, bssid, sizeof(bssid));
                    LogOutput::printf("OTA: WiFi failed: %s (reason %u), AP %02X:%02X:%02X:%02X:%02X:%02X %d dBm",
                                      wifi_reason_name(reason), (unsigned)reason, bssid[0], bssid[1], bssid[2], bssid[3],
                                      bssid[4], bssid[5], (int)s_wifi_last_rssi);
                }
            }
            if (WiFi.isConnected()) {
                LogOutput::printf("OTA: WiFi online (channel %d, RSSI %d dBm, AP %s)", (int)WiFi.channel(), (int)WiFi.RSSI(),
                                  WiFi.BSSIDstr().c_str());
                switch_ota_state(OTA_CHECK);
            } else if ((micros() - _ti_ota_state) > k_ota_wifi_timeout_us) {
                LogOutput::printf("OTA: Failed to connect to WiFi within %u s (%u failed attempts, last: %s)",
                                  static_cast<unsigned>(k_ota_wifi_timeout_us / 1000000), (unsigned)s_wifi_fail_count,
                                  s_wifi_fail_count ? wifi_reason_name(s_wifi_last_reason) : "no response");
                switch_ota_state(OTA_ERROR);
            }
            break;
        case OTA_CHECK:
            if ((micros() - _ti_ota_state) > _ota_state_delay_us) {
                ota.OverrideBoard(CONTROL_BOARD);
                result = ESP32OTAPull::ErrorCode(ota.CheckForOTAUpdate(_ota_url.c_str(), VERSION, ESP32OTAPull::ActionType::DONT_DO_UPDATE));
                switch (result) {
                    case ESP32OTAPull::ErrorCode::HTTP_FAILED:
                        if (ota_http_retry("update info GET", int(result))) break;
                        LogOutput::printf("OTA: HTTP failed");
                        switch_ota_state(OTA_ERROR);
                        break;
                    case ESP32OTAPull::ErrorCode::JSON_PROBLEM:
                        LogOutput::printf("OTA: JSON problem");
                        switch_ota_state(OTA_ERROR);
                        break;
                    case ESP32OTAPull::ErrorCode::NO_UPDATE_AVAILABLE:
                        LogOutput::printf("OTA: No update available");
                        switch_ota_state(OTA_ERROR);
                        break;
                    case ESP32OTAPull::ErrorCode::NO_UPDATE_PROFILE_FOUND:
                        LogOutput::printf("OTA: No update profile found");
                        switch_ota_state(OTA_ERROR);
                        break;
                    case ESP32OTAPull::ErrorCode::UPDATE_AVAILABLE:
                        LogOutput::printf("OTA: Update available, installing...");
                        switch_ota_state(OTA_UPDATE);
                        break;
                    default:
                        LogOutput::printf("OTA: Negative HTTP response: %d", int(result));
                        switch_ota_state(OTA_ERROR);
                        break;
                }
            }
            break;
        case OTA_UPDATE:
            if ((micros() - _ti_ota_state) > _ota_state_delay_us) {
                result = ESP32OTAPull::ErrorCode(ota.CheckForOTAUpdate(_ota_url.c_str(), VERSION));
                // Connection-level failures of the JSON GET (HTTP_FAILED) or of
                // the firmware GET (DoOTAUpdate returns HTTPClient's negative
                // code, e.g. -1 refused, -11 read timeout). Nothing was written
                // yet in either case. WRITE_ERROR / MD5_ERROR (mid-transfer)
                // are left to the gateway / plugin retry.
                if ((result == ESP32OTAPull::ErrorCode::HTTP_FAILED || int(result) < 0) && ota_http_retry("update GET", int(result))) break;
                switch (result) {
                    case ESP32OTAPull::ErrorCode::OTA_UPDATE_FAIL:
                        LogOutput::printf("OTA: Failed to begin update: %s", ota.GetUpdateFailReason());
                        switch_ota_state(OTA_ERROR);
                        break;
                    case ESP32OTAPull::ErrorCode::WRITE_ERROR:
                        LogOutput::printf("OTA: Write error: %s at %d/%d bytes", ota.GetWriteFailReason(), ota.GetWriteFailOffset(),
                                          ota.GetWriteFailTotal());
                        switch_ota_state(OTA_ERROR);
                        break;
                    case ESP32OTAPull::ErrorCode::MD5_ERROR:
                        LogOutput::printf("OTA: MD5 error");
                        switch_ota_state(OTA_ERROR);
                        break;
                    default:
                        LogOutput::printf("OTA: Negative HTTP response: %d", int(result));
                        switch_ota_state(OTA_ERROR);
                        break;
                }
            }
            break;
        case OTA_ERROR:
            WiFi.disconnect(true);
            switch_ota_state(OTA_IDLE);
            break;
        default:
            break;
    }
}

// Schedules another attempt of the current OTA state (CHECK / UPDATE) in 1 s.
// False once the retries are used up.
bool CommManager::ota_http_retry(const char *what, int code) {
    if (_ota_http_retries >= k_ota_http_retries) return false;
    _ota_http_retries++;
    LogOutput::printf("OTA: %s failed (%d), retry %u/%u in 1 s", what, code, (unsigned)_ota_http_retries, (unsigned)k_ota_http_retries);
    _ti_ota_state = micros();
    _ota_state_delay_us = k_ota_http_retry_delay_us;
    return true;
}

void CommManager::send_gateway_state_message(GatewayID gateway_id, uint8_t online_flags) {
    _state_message.which_payload = Message_gateway_state_tag;
    _state_message.payload.gateway_state.axes_present = online_flags;
    _state_message.payload.gateway_state.rssi = 255;  // TODO: make this depend on active_intercom_channel
    _state_message.payload.gateway_state.gateway_id = gateway_id;
    send_message_to_host(_state_message);
}

// Plan 32 phase 0. The snapshot is taken every second whether or not a host is
// connected, so the first message after a connect covers one real second
// rather than everything since boot. Sent only with DTR up: nobody reads it
// otherwise, and a closed port would just stall the writer.
// _state_message is reused (same task as the AxisState/GatewayState sends) to
// keep another ~1.5 KB Message off this task's stack (Plan 30 §10.1).
void CommManager::update_can_bus_stats(uint32_t now) {
    if ((now - _ti_last_can_bus_stats) < k_can_bus_stats_interval_us) return;
    _ti_last_can_bus_stats = now;
    CANManager::BusStatsReport r = {};
    can_manager.take_bus_stats(r);
    uint32_t usb_lost = serial_manager.usb_lost_frames();
    uint32_t usb_lost_delta = BusStats::counter_delta(_usb_lost_prev, usb_lost);
    _usb_lost_prev = usb_lost;
    const BusStats::Snapshot &f = r.frames;
    uint8_t refused = _debug_refused_mask;
    _debug_refused_mask = 0;
    if (f.interval_us == 0) return;
    // Admission control (Plan 32 §4.3) works on the last measured second.
    _last_load_worst_permille = BusStats::load_permille(f.bits_worst, f.interval_us, r.bitrate_bps);
    for (uint8_t a = 0; a < MessageTools::MAX_AXES_COUNT; a++) {
        _last_hs_fps[a] = (uint32_t)(((uint64_t)f.hs_per_axis[a] * 1000000ull + f.interval_us / 2) / f.interval_us);
    }
    if (!DiyUsb::host_connected()) return;

    _state_message.which_payload = Message_can_bus_stats_tag;
    CanBusStats &m = _state_message.payload.can_bus_stats;
    m = CanBusStats_init_zero;
    m.gateway_id = _config_manager->get_gateway_id();
    m.interval_ms = (f.interval_us + 500) / 1000;
    m.hs_axis_frames = f.total_frames(BusStats::CLASS_HS);
    m.ffb_frames = f.total_frames(BusStats::CLASS_FFB);
    m.ls_axis_frames = f.total_frames(BusStats::CLASS_LS);
    m.isotp_frames = f.total_frames(BusStats::CLASS_ISOTP);
    m.debug_frames = f.total_frames(BusStats::CLASS_DEBUG);
    m.other_frames = f.total_frames(BusStats::CLASS_OTHER);
    m.dds_frames = f.total_frames(BusStats::CLASS_DDS);
    m.ping_frames = f.total_frames(BusStats::CLASS_PING);
    m.own_tx_frames = f.own_tx_total();
    m.isotp_tx_frames = f.tx[BusStats::CLASS_ISOTP];
    m.load_worst_permille = _last_load_worst_permille;
    m.load_nominal_permille = BusStats::load_permille(f.bits_nominal, f.interval_us, r.bitrate_bps);
    m.rx_missed = r.rx_missed;
    m.rx_overrun = r.rx_overrun;
    m.tx_dropped = f.tx_refused;
    m.tx_failed = r.tx_failed;
    m.arb_lost = r.arb_lost;
    m.bus_errors = r.bus_errors;
    m.tec = r.tec;
    m.rec = r.rec;
    m.usb_dropped_frames = usb_lost_delta;
    m.rx_drain_max = f.rx_drain_max;
    m.rx_poll_gap_max_us = f.rx_poll_gap_max_us;
    portENTER_CRITICAL(&_debug_relay_mux);
    uint8_t debug_axis = _debug_relay.axis_idx();
    portEXIT_CRITICAL(&_debug_relay_mux);
    m.debug_axes = (debug_axis < MessageTools::MAX_AXES_COUNT) ? (1u << debug_axis) : 0;
    m.debug_refused_axes = refused;
    m.hs_frames_per_axis_count = BusStats::kMaxAxes;
    for (uint8_t a = 0; a < BusStats::kMaxAxes; a++) {
        m.hs_frames_per_axis[a] = f.hs_per_axis[a];
    }
    send_message_to_host(_state_message);
}

bool CommManager::send_axis_state_message(AxisID axis_id, uint8_t &online_flags) {
    if (!MessageTools::check_axis_id(axis_id)) return false;
    if (is_online(axis_id)) {
        online_flags |= (1 << MessageTools::axis_index_from_id(axis_id));
        _state_message.which_payload = Message_axis_state_tag;
        _state_message.payload.axis_state.axis_id = axis_id;
        get_force(axis_id, _state_message.payload.axis_state.force);
        get_position(axis_id, _state_message.payload.axis_state.position);
        send_message_to_host(_state_message);
    }
    return true;
}

bool CommManager::send_device_info(CommChannel comm_channel) {
    Message msg = Message_init_zero;
    build_device_info_message(msg);
    if (is_gateway()) {
        return send_message_to_host(msg);
    }
    if (comm_channel == CommChannel::USB_SERIAL) {
        return send_message_to_host(msg);
    } else {
        return send_message_to_gateway(msg, comm_channel);
    }
}

void CommManager::build_device_info_message(Message &msg) {
    msg.which_payload = Message_device_info_tag;
    if (is_gateway()) {
        msg.payload.device_info.which_source = DeviceInfo_gateway_id_tag;
        msg.payload.device_info.source.gateway_id = get_gateway_id();
    } else {
        msg.payload.device_info.which_source = DeviceInfo_axis_id_tag;
        msg.payload.device_info.source.axis_id = get_axis_id();
    }

    copy_string(msg.payload.device_info.fw_version, sizeof(msg.payload.device_info.fw_version), VERSION);
    copy_string(msg.payload.device_info.build_timestamp, sizeof(msg.payload.device_info.build_timestamp), BUILD_TIMESTAMP);
    copy_string(msg.payload.device_info.git_hash, sizeof(msg.payload.device_info.git_hash), GIT_HASH);
    copy_string(msg.payload.device_info.board, sizeof(msg.payload.device_info.board), CONTROL_BOARD);

    uint64_t mac = ESP.getEfuseMac();
    char uid[13] = {};
    snprintf(uid, sizeof(uid), "%04x%08x", uint16_t(mac >> 32), uint32_t(mac));
    copy_string(msg.payload.device_info.device_uid, sizeof(msg.payload.device_info.device_uid), uid);

    copy_string(msg.payload.device_info.reset_reason, sizeof(msg.payload.device_info.reset_reason), reset_reason_name());
    msg.payload.device_info.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    // SERVES_OTA_AP: the gateway role can run the Plan 31 AP session; axes
    // run the same image but never serve. OTA_AP_PARALLEL (phase 4): it honours
    // StartOtaUpdate.parallel_axes; the plugin sends one axis at a time to a
    // gateway without it.
    // DEBUG_STREAM (Plan 32, 0.4.22+): axes stream, the gateway relays; the
    // plugin offers the stream only when both report it.
    msg.payload.device_info.capabilities =
        DeviceCapability_DEVICE_CAPABILITY_OTA_SELF_TEST | DeviceCapability_DEVICE_CAPABILITY_DEBUG_STREAM |
        (is_gateway() ? (DeviceCapability_DEVICE_CAPABILITY_SERVES_OTA_AP | DeviceCapability_DEVICE_CAPABILITY_OTA_AP_PARALLEL) : 0);
    msg.payload.device_info.rolled_back = OtaRollback::rolled_back();
    msg.payload.device_info.heap_free = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    msg.payload.device_info.heap_min_free = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
    msg.payload.device_info.heap_largest_block = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
}

// Starts the actual join after the diagnostic scan.
void CommManager::connect_ota_wifi() {
    // Scan all channels and join the strongest AP for the SSID. The core's
    // default FAST_SCAN takes the FIRST AP found (lowest channel), however
    // weak -- with several access points / mesh nodes that can be a distant
    // one the gateway never manages to associate with.
    WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
    WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
    WiFi.begin(_wifi_info.ssid, _wifi_info.password);
    switch_ota_state(OTA_WAIT_FOR_WIFI);
}

const char *CommManager::reset_reason_name(void) {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON: return "POWERON";
        case ESP_RST_EXT: return "EXT";
        case ESP_RST_SW: return "SW";
        case ESP_RST_PANIC: return "PANIC";
        case ESP_RST_INT_WDT: return "INT_WDT";
        case ESP_RST_TASK_WDT: return "TASK_WDT";
        case ESP_RST_WDT: return "WDT";
        case ESP_RST_BROWNOUT: return "BROWNOUT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_USB: return "USB";
        default: return "OTHER";
    }
}

void CommManager::setup(Stream *serial, CANConfig &can_config, ConfigManager *config_manager, OnFFBAction on_ffb_action,
                        OnAxisAction on_axis_action, OnDdsSync on_dds_sync, GripReader *grip_reader) {
    _config_manager = config_manager;
    _on_ffb_action = on_ffb_action;
    _on_axis_action = on_axis_action;
    _on_dds_sync = on_dds_sync;
    _can_config = can_config;
    _grip_reader = grip_reader;
    _log_queue_data = xQueueCreate(20, MAX_LOG_LINE_LENGTH);
    OtaApSession::Hooks ota_ap_hooks;
    ota_ap_hooks.relay = [this](AxisID axis_id, const Message &msg) { return send_message_to_axis(axis_id, msg); };
    ota_ap_hooks.axis_online = [this](AxisID axis_id) { return is_gateway() && active_downlink_channel->is_online(axis_id); };
    // DTR only (see DiyUsb.h): with `(bool)cdc()` a plugin-driven session never
    // saw a host, so "usb_host_gone" could never fire.
    ota_ap_hooks.host_connected = []() { return DiyUsb::host_connected(); };
    ota_ap_hooks.arm_quiet_window = [this]() { _axis_ota_quiet_until = micros() + k_axis_ota_quiet_window_us; };
    // A member Message, not one on the stack: the hook runs inside poll(),
    // whose callers may already hold a Message (~1 KB) of their own.
    ota_ap_hooks.send_status = [this](const OtaSessionStatus &status) {
        _ota_status_msg.which_payload = Message_ota_session_status_tag;
        _ota_status_msg.payload.ota_session_status = status;
        send_message_to_host(_ota_status_msg);
    };
    _ota_ap.setup(ota_ap_hooks);
    _ota_ap_requests = xQueueCreate(8, sizeof(OtaApHostRequest));
    setup_serial(serial);
    xTaskCreatePinnedToCore(this->periodic_task, "CommManagerTask", 8000, this, 1, nullptr, 0);
}

void CommManager::pump_log(int max_samples, int timeout) {
    char buff[MAX_LOG_LINE_LENGTH];
    while (max_samples) {
        // Peek first: a local-only line must not be held back by an uplink that
        // cannot currently accept relayed logs, otherwise CAN diagnostics are
        // suppressed precisely while the bus is in trouble.
        if (pdTRUE != xQueuePeek(_log_queue_data, buff, /*xTicksToWait=*/timeout)) break;
        bool local_only = (buff[0] == LOG_LOCAL_ONLY_MARK);
        if (!local_only && has_gateway()) {
            if (!active_uplink_channel->ready_to_receive_log_message()) return;
        }
        if (pdTRUE != xQueueReceive(_log_queue_data, buff, /*xTicksToWait=*/0)) break;
        const char *line = local_only ? buff + 1 : buff;
        if (_is_gateway) {
            send_gateway_log_msg(line);
        } else {
            send_axis_log_msg(line, local_only);
        }
        max_samples--;
    }
}

void CommManager::send_axis_log_msg(const char *buff, bool local_only) {
    log_msg.payload.axis_log_message.axis_id = get_axis_id();
    log_msg.which_payload = Message_axis_log_message_tag;
    memset(log_msg.payload.axis_log_message.msg, 0, sizeof(log_msg.payload.axis_log_message.msg));
    strncpy(log_msg.payload.axis_log_message.msg, buff, sizeof(log_msg.payload.axis_log_message.msg) - 1);
    // local_only: skip the ISO-TP relay, go straight out this axis's own USB.
    if (!local_only && has_gateway()) {
        send_message_to_gateway(log_msg, CommChannel::ISOTP);
    }
    send_message_to_host(log_msg);
}

void CommManager::send_gateway_log_msg(const char *buff) {
    log_msg.payload.gateway_log_message.gateway_id = get_gateway_id();
    log_msg.which_payload = Message_gateway_log_message_tag;
    memset(log_msg.payload.gateway_log_message.msg, 0, sizeof(log_msg.payload.gateway_log_message.msg));
    strncpy(log_msg.payload.gateway_log_message.msg, buff, sizeof(log_msg.payload.gateway_log_message.msg) - 1);
    send_message_to_host(log_msg);
}

bool CommManager::setup_serial(Stream *serial) {
    return serial_manager.setup(serial, this,
                                [this](const uint8_t *buffer, size_t size) { on_gateway_packet_received(buffer, size, CommChannel::USB_SERIAL); });
};

void CommManager::on_gateway_packet_received(const uint8_t *buffer, size_t size, CommChannel comm_channel) {
    Message msg = Message_init_zero;
    uint16_t crc = *reinterpret_cast<const uint16_t *>(buffer + size - sizeof(uint16_t));
    if (MessageTools::check_and_decode_message(msg, buffer, size - sizeof(uint16_t), crc)) {
        // A valid frame from the host proves it is reading: stop the DeviceInfo
        // repeats that follow a port open.
        if (comm_channel == CommChannel::USB_SERIAL) _host_frame_seen = true;
        on_gateway_message(msg, buffer, size, comm_channel);
    }
}

void CommManager::on_gateway_message(const Message &msg, const uint8_t *protobuf_msg, uint16_t len_protobuf_msg, CommChannel comm_channel) {
    ConfigManager::UpdateResult update_result;
    bool force;
    switch (msg.which_payload) {
        case Message_axis_config_tag:
            if (_config_manager->get_mode() == ConfigManager::MODE_GATEWAY_ONLY) {
                send_message_to_axis(msg.payload.axis_config.axis_id, msg, protobuf_msg, len_protobuf_msg);
            } else {
                force = (comm_channel == CommChannel::USB_SERIAL) && !is_gateway();
                update_result = _config_manager->update_axis_config(msg.payload.axis_config, protobuf_msg, len_protobuf_msg, force);
                if (update_result == ConfigManager::UpdateResult::UPDATE_OTHER_AXIS) {
                    send_message_to_axis(msg.payload.axis_config.axis_id, msg, protobuf_msg, len_protobuf_msg);
                }
            }
            break;
        case Message_function_config_tag:
            if (_config_manager->is_axis()) {
                if (_config_manager->update_function_config(msg.payload.function_config, protobuf_msg, len_protobuf_msg) ==
                    ConfigManager::UPDATE_OK) {
                    send_active_function_message(comm_channel);
                    refresh_force_pos_rate(msg.payload.function_config.base.linked_axes);
                }
            } else {
                // gateway only, no need to call _config_manager->update_function_config()
                _config_manager->update_lookup_tables(msg.payload.function_config);
            }
            if (is_gateway() && (comm_channel == CommChannel::USB_SERIAL)) {
                const AxisID *linked_axes = msg.payload.function_config.base.linked_axes;
                for (uint8_t idx = 0; idx < (sizeof(FunctionBase::linked_axes) / sizeof(FunctionBase::linked_axes[0])); idx++) {
                    auto linked_axis_id = AxisID(linked_axes[idx] & AxisID_AXIS_ID_MASK);
                    send_message_to_axis(linked_axis_id, msg, protobuf_msg, len_protobuf_msg);
                }
            }
            break;
        case Message_ffb_action_tag:
            if (_config_manager->is_axis()) {
                on_ffb_action(msg.payload.ffb_action);
            }
            // No FFB to the axes while an OTA AP session runs (Plan 31 §6.1):
            // they stop FFB and reboot one after another.
            if (is_gateway() && (comm_channel == CommChannel::USB_SERIAL) && !_ota_ap.active()) {
                // only the primary axis will process FFB actions, no need to send it to other axes
                AxisID primary_axis_id = _config_manager->get_primary_axis_id(msg.payload.ffb_action.function_id);
                if (MessageTools::check_axis_id(primary_axis_id)) {
                    send_message_to_axis(primary_axis_id, msg, protobuf_msg, len_protobuf_msg);
                }
            }
            break;
        case Message_dds_fundamentals_tag:
            if (is_gateway() && (comm_channel == CommChannel::USB_SERIAL)) {
                _master_dds.set_fundamental(0, msg.payload.dds_fundamentals.dds1_fundamental_hz);
                _master_dds.set_fundamental(1, msg.payload.dds_fundamentals.dds2_fundamental_hz);
            }
            break;
        case Message_axis_action_tag: {
            AxisID target_axis = msg.payload.axis_action.axis_id;
            if (_config_manager->is_axis() && _on_axis_action && (target_axis == _config_manager->get_axis_id())) {
                switch (msg.payload.axis_action.which_action) {
                    case AxisAction_return_axis_config_tag:
                        send_axis_config(comm_channel);
                        break;
                    case AxisAction_return_function_config_tag:
                        send_function_config(comm_channel);
                        break;
                    case AxisAction_return_active_function_tag:
                        send_active_function_message(comm_channel);
                        break;
                    case AxisAction_debug_stream_tag:
                        handle_debug_stream_request(msg.payload.axis_action.action.debug_stream);
                        break;
                    default:
                        if (_on_axis_action) {
                            _on_axis_action(msg.payload.axis_action, comm_channel);
                        }
                        break;
                }
            }
            if (is_gateway() && (comm_channel == CommChannel::USB_SERIAL)) {
                // Plan 32: a debug stream request passes admission control first;
                // a refused one is not forwarded.
                if ((msg.payload.axis_action.which_action == AxisAction_debug_stream_tag) &&
                    !gateway_debug_request(msg.payload.axis_action)) {
                    break;
                }
                if (!send_message_to_axis(target_axis, msg, protobuf_msg, len_protobuf_msg)) {
                    LogOutput::printf("Can't forward AxisAction: axis %d is offline", target_axis);
                }
            }
            break;
        }
        case Message_start_ota_update_tag: {
            OtaTarget target = msg.payload.start_ota_update.target;
            if (target == OtaTarget_OTA_TARGET_AXES_FROM_GATEWAY) {
                // Gateway-only (Plan 31 phase 1). Axes ignore it here, and so does
                // 0.4.6-and-older firmware: there the unknown value leaves
                // target_all/target_axes/target_gateway all false below.
                if (is_gateway() && (comm_channel == CommChannel::USB_SERIAL)) {
                    handle_ota_ap_request(msg.payload.start_ota_update);
                }
                break;
            }
            if (is_gateway() && _ota_ap.active()) {
                // The household-WiFi path (gateway STA or relayed to the axes)
                // waits until the AP session has ended.
                LogOutput::printf("OTA: refused, the gateway's OTA AP session is running");
                break;
            }
            bool target_all = (target == OtaTarget_OTA_TARGET_UNSPECIFIED || target == OtaTarget_OTA_TARGET_ALL);
            bool target_axes = target_all || (target == OtaTarget_OTA_TARGET_AXES_ONLY);
            bool target_gateway = target_all || (target == OtaTarget_OTA_TARGET_GATEWAY_ONLY);
            AxisID target_axis_id = msg.payload.start_ota_update.target_axis_id;
            bool has_target_axis = MessageTools::check_axis_id(target_axis_id);
            if (!is_gateway() && target_axes && has_target_axis && (target_axis_id != get_axis_id())) {
                LogOutput::printf("OTA: Ignoring request for axis %d", int(target_axis_id));
                break;
            }
            if (is_gateway() && (comm_channel == CommChannel::USB_SERIAL) && target_axes) {
                if (has_target_axis) {
                    if (!send_message_to_axis(target_axis_id, msg)) {
                        LogOutput::printf("CommManager: Axis %d offline, OTA skipped", int(target_axis_id));
                    }
                } else {
                    for (int axis_idx = 0; axis_idx < MessageTools::MAX_AXES_COUNT; axis_idx++) {
                        send_message_to_axis(MessageTools::axis_id_from_index(axis_idx), msg);
                    }
                }
                _axis_ota_quiet_until = micros() + k_axis_ota_quiet_window_us;
            }
            if ((is_gateway() && target_gateway) || (!is_gateway() && target_axes)) {
                // Arduino's Update writes the passive slot directly, skipping
                // esp_ota_begin()'s PENDING_VERIFY guard. That slot holds the
                // only known-good image while this one is unconfirmed; replacing
                // it would leave nothing valid to roll back to.
                if (OtaRollback::pending_verify()) {
                    LogOutput::printf("OTA: refused, v%s is not confirmed yet (self-test pending); retry in a few seconds", VERSION);
                    break;
                }
                ota.AllowDowngrades(msg.payload.start_ota_update.allow_downgrades);
                _wifi_info = msg.payload.start_ota_update.wifi_info;
                _ota_url = msg.payload.start_ota_update.info_json_url;
                switch_ota_state(OtaState::OTA_PREPARE_WIFI);
            }
            break;
        }
        case Message_device_info_request_tag: {
            if (msg.payload.device_info_request.which_target == DeviceInfoRequest_gateway_id_tag) {
                if (is_gateway() && (msg.payload.device_info_request.target.gateway_id == get_gateway_id())) {
                    send_device_info(comm_channel);
                }
                break;
            }
            if (msg.payload.device_info_request.which_target == DeviceInfoRequest_axis_id_tag) {
                AxisID target_axis = msg.payload.device_info_request.target.axis_id;
                if (_config_manager->is_axis() && (target_axis == get_axis_id())) {
                    send_device_info(comm_channel);
                    break;
                }
                if (is_gateway() && (comm_channel == CommChannel::USB_SERIAL)) {
                    if (!send_message_to_axis(target_axis, msg, protobuf_msg, len_protobuf_msg)) {
                        LogOutput::printf("Can't forward DeviceInfoRequest: axis %d is offline", target_axis);
                    }
                }
            }
            break;
        }
        default:
            LogOutput::printf("Unknown Message received");
            break;
    }
}

void CommManager::send_active_function_message(AxisID axis_id, FunctionID function_id, CommChannel comm_channel) {
    Message msg;
    msg.which_payload = Message_active_function_tag;
    msg.payload.active_function.axis_id = axis_id;
    msg.payload.active_function.function_id = function_id;
    send_message_to_gateway(msg, comm_channel);
}

void CommManager::send_active_function_message(CommChannel comm_channel) {
    send_active_function_message(_config_manager->get_axis_id(), _config_manager->get_function_id(), comm_channel);
}

void CommManager::send_axis_config(CommChannel comm_channel) {
    const uint8_t *raw_data = nullptr;
    uint16_t raw_len = 0;
    if (_config_manager && _config_manager->get_axis_config_raw(raw_data, raw_len)) {
        Message msg = Message_init_zero;
        msg.which_payload = Message_axis_config_tag;
        if (comm_channel == CommChannel::USB_SERIAL) {
            serial_manager.send_message_to_host(msg, raw_data, raw_len);
            return;
        }
        if (has_gateway()) {
            active_uplink_channel->send_message_to_gateway(msg, raw_data, raw_len);
            return;
        }
    }
    Message msg;
    _config_manager->get_axis_config_as_message(msg);
    send_message_to_gateway(msg, comm_channel);
}

void CommManager::send_function_config(CommChannel comm_channel) {
    Message msg;
    _config_manager->get_function_config_as_message(msg);
    send_message_to_gateway(msg, comm_channel);
}

void CommManager::on_axis_packet_received(AxisID axis_id, const uint8_t *data, size_t len, CommChannel comm_channel) {
    Message msg = Message_init_zero;
    uint16_t crc = *reinterpret_cast<const uint16_t *>(data + len - sizeof(uint16_t));
    if (MessageTools::check_and_decode_message(msg, data, len - sizeof(uint16_t), crc)) {
        on_axis_message(axis_id, msg, data, len, comm_channel);
    }
}

void CommManager::on_axis_message(AxisID axis_id, const Message &msg, const uint8_t *protobuf_msg, uint16_t len_protobuf_msg,
                                  CommChannel comm_channel) {
    switch (msg.which_payload) {
        case Message_function_config_tag:
            _config_manager->update_lookup_tables(msg.payload.function_config);
            send_active_function_message(axis_id, msg.payload.function_config.base.function_id, CommChannel::USB_SERIAL);
            break;
        case Message_device_info_tag:
            // An axis reports its version once after every boot: the OTA AP
            // session's confirmation that the new image runs.
            _ota_ap.on_axis_device_info(axis_id, msg.payload.device_info);
            break;
    }
    serial_manager.send_message_to_host(msg, protobuf_msg, len_protobuf_msg);
}

bool CommManager::setup_can(CANConfig &config) {
    AxisID axis_id = get_axis_id();
    _is_axis = MessageTools::check_axis_id(axis_id);
    _is_gateway = !_is_axis;
    can_manager.setup(axis_id, config.baud_rate, config.tx_pin, config.rx_pin,
                      std::bind(&CommManager::on_gateway_packet_received, this, std::placeholders::_1, std::placeholders::_2, CommChannel::ISOTP),
                      std::bind(&CommManager::on_ffb_action, this, std::placeholders::_1),
                      std::bind(&CommManager::on_axis_packet_received, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
                                CommChannel::ISOTP),
                      std::bind(&CommManager::on_axis_state_change, this, std::placeholders::_1, std::placeholders::_2),
                      std::bind(&CommManager::on_gateway_state_change, this, std::placeholders::_1, std::placeholders::_2),
                      _on_dds_sync);
    active_intercom_channel = &can_manager;
    if (_is_gateway) {
        active_downlink_channel = &can_manager;
        can_manager.set_gateway_mode(true);
        // Plan 32 §4.2: the relay task does the (blocking) USB writes of the debug
        // batches, so the CAN read path only ever copies 16 bytes. Core 0 next to
        // CommManagerTask, same priority. 6 KB: send_message_to_host() keeps a
        // ~1 KB encode buffer on the stack.
        can_manager.set_debug_sink(&CommManager::debug_sink, this);
        xTaskCreatePinnedToCore(&CommManager::debug_relay_task, "DebugRelayTask", 6144, this, 1, &_debug_relay_task, 0);
    }
    return true;
}

void CommManager::on_axis_state_change(AxisID axis_id, bool is_online) {
    if (axis_id == get_axis_id()) return;
    if (!is_gateway()) return;
    uint32_t now = micros();
    if (_axis_ota_quiet_until && !time_reached(now, _axis_ota_quiet_until)) return;
    if (_ota_state != OTA_IDLE) return;
    if (is_online) {
        LogOutput::printf("CommManager: Axis %d online, requesting function config", axis_id);
        if (!is_gateway()) return;
        Message msg = Message_init_default;
        msg.which_payload = Message_axis_action_tag;
        msg.payload.axis_action.axis_id = axis_id;
        msg.payload.axis_action.which_action = AxisAction_return_function_config_tag;
        msg.payload.axis_action.action.return_function_config = true;
        send_message_to_axis(axis_id, msg);
    } else {
        LogOutput::printf("CommManager: Axis %d offline", axis_id);
    }
}

void CommManager::refresh_force_pos_rate(const AxisID *linked_axes) {
    _force_pos_full_rate = has_multiple_linked_axes(linked_axes);
    _force_pos_tick = 0;
}

void CommManager::on_gateway_state_change(ICommChannel *comm_channel, bool is_online) {
    if (is_online) {
        if (!active_uplink_channel) {
            LogOutput::printf("CommManager: Uplink online");
            active_uplink_channel = comm_channel;
        }
    } else if (active_uplink_channel == comm_channel) {
        LogOutput::printf("CommManager: Uplink lost");
        active_uplink_channel = nullptr;
        stop_debug_stream_axis("gateway offline");
    }
}

void CommManager::process(void) {
    can_manager.process();
}

bool CommManager::send_force_and_position(float &f_contact_point, float &x_contact_point) {
    _f_contact_point_own = f_contact_point;
    _x_contact_point_own = x_contact_point;
    _fp_queued = false;
    // Debug full rate is a separate flag (Plan 32 §2.2): refresh_force_pos_rate()
    // on a FunctionConfig can't end a stream, and a stream can't change the
    // linked-axis behaviour.
    if (_force_pos_full_rate || _debug_full_rate) {
        _force_pos_tick = 0;
        _fp_queued = can_manager.send_force_and_position(f_contact_point, x_contact_point);
        return _fp_queued;
    }
    _force_pos_tick++;
    if (_force_pos_tick < k_force_pos_decimation) return true;
    _force_pos_tick = 0;
    _fp_queued = can_manager.send_force_and_position(f_contact_point, x_contact_point);
    return _fp_queued;
}

/*****************************************************************************************************************/
/* Debug stream (Plan 32 phases 1-2) */
/*****************************************************************************************************************/

// Pedal loop (core 1). seq counts loops while raw is on, sent or not, so a
// skipped frame shows downstream as a gap.
void CommManager::send_debug_raw(float raw_kg, float kalman_kg, uint32_t loop_us) {
    uint8_t frame[DebugStream::kRawFrameLen];
    DebugStream::pack_raw_frame(frame, _debug_seq++, raw_kg, kalman_kg, loop_us);
    // Allowed in the TX queue: the F&P frame this iteration queued, nothing else.
    CANManager::DebugTxResult result = can_manager.send_debug_raw(frame, sizeof(frame), _fp_queued ? 1 : 0);
    if (result == CANManager::DebugTxResult::Sent) {
        _debug_sent = _debug_sent + 1;
    } else {
        _debug_skipped = _debug_skipped + 1;
    }
}

// Axis: AxisAction.debug_stream from the gateway (CommManagerTask, ISO-TP) or
// from a host on the axis's own USB (SerialManagerTask). Renewals (every 2 s)
// are silent; start, stop and flag changes log one line.
void CommManager::handle_debug_stream_request(const DebugStreamRequest &request) {
    bool want = request.full_rate || request.raw_load_cell;
    if (want && _ota_state != OTA_IDLE) {
        LogOutput::printf("Debug stream: refused, OTA running");
        return;
    }
    uint32_t now_ms = millis();
    portENTER_CRITICAL(&_debug_mux);
    bool was_active = _debug_lease.active();
    bool was_full = _debug_lease.full_rate();
    bool was_raw = _debug_lease.raw();
    bool active = _debug_lease.request(request.full_rate, request.raw_load_cell, request.lease_ms, now_ms);
    _debug_full_rate = _debug_lease.full_rate();
    _debug_raw = _debug_lease.raw();
    portEXIT_CRITICAL(&_debug_mux);
    if (active && (!was_active || (was_raw != _debug_lease.raw()) || (was_full != _debug_lease.full_rate()))) {
        if (!was_active) {
            _debug_sent_start = _debug_sent;
            _debug_skipped_start = _debug_skipped;
            _debug_sent_prev = _debug_sent_start;
            _debug_skipped_prev = _debug_skipped_start;
            _ti_debug_window_ms = now_ms;
        }
        LogOutput::printf("Debug stream: %s (full rate %d, raw %d, lease %u ms)", was_active ? "changed" : "started",
                          request.full_rate ? 1 : 0, request.raw_load_cell ? 1 : 0,
                          (unsigned)DebugStream::DebugLease::clamp_ms(request.lease_ms));
    } else if (!active && was_active) {
        LogOutput::printf("Debug stream: stopped by request (raw sent %u, skipped %u)", (unsigned)(_debug_sent - _debug_sent_start),
                          (unsigned)(_debug_skipped - _debug_skipped_start));
    }
}

void CommManager::stop_debug_stream_axis(const char *why) {
    portENTER_CRITICAL(&_debug_mux);
    bool was_active = _debug_lease.active();
    _debug_lease.stop();
    _debug_full_rate = false;
    _debug_raw = false;
    portEXIT_CRITICAL(&_debug_mux);
    if (was_active) {
        LogOutput::printf("Debug stream: stopped, %s (raw sent %u, skipped %u)", why, (unsigned)(_debug_sent - _debug_sent_start),
                          (unsigned)(_debug_skipped - _debug_skipped_start));
    }
}

// Axis, CommManagerTask (~1 ms): lease expiry, OTA stop, the 5 % skip guard.
void CommManager::update_debug_stream_axis(void) {
    if (!_debug_lease.active()) return;
    uint32_t now_ms = millis();
    if (_ota_state != OTA_IDLE) {
        stop_debug_stream_axis("OTA started");
        return;
    }
    portENTER_CRITICAL(&_debug_mux);
    bool expired = _debug_lease.check_expired(now_ms);
    if (expired) {
        _debug_full_rate = false;
        _debug_raw = false;
    }
    portEXIT_CRITICAL(&_debug_mux);
    if (expired) {
        LogOutput::printf("Debug stream: lease expired, stopped (raw sent %u, skipped %u)", (unsigned)(_debug_sent - _debug_sent_start),
                          (unsigned)(_debug_skipped - _debug_skipped_start));
        return;
    }
    if ((now_ms - _ti_debug_window_ms) < 1000) return;
    _ti_debug_window_ms = now_ms;
    uint32_t sent = _debug_sent;
    uint32_t skipped = _debug_skipped;
    uint32_t d_sent = sent - _debug_sent_prev;
    uint32_t d_skipped = skipped - _debug_skipped_prev;
    _debug_sent_prev = sent;
    _debug_skipped_prev = skipped;
    if (_debug_raw && DebugStream::skip_rate_too_high(d_sent, d_skipped)) {
        portENTER_CRITICAL(&_debug_mux);
        _debug_lease.drop_raw();
        _debug_full_rate = _debug_lease.full_rate();
        _debug_raw = _debug_lease.raw();
        portEXIT_CRITICAL(&_debug_mux);
        LogOutput::printf("Debug stream: raw dropped, %u of %u frames skipped in 1 s (TX queue busy)", (unsigned)d_skipped,
                          (unsigned)(d_sent + d_skipped));
    }
}

// Gateway, SerialManagerTask: host request for an axis. True = forward it.
// Stop requests are always forwarded (also for an axis the relay doesn't know,
// e.g. after a gateway reboot).
bool CommManager::gateway_debug_request(const AxisAction &action) {
    AxisID axis = action.axis_id;
    if (!MessageTools::check_axis_id(axis)) return false;
    const DebugStreamRequest &req = action.action.debug_stream;
    uint8_t idx = MessageTools::axis_index_from_id(axis);
    uint32_t now_ms = millis();
    uint32_t now_us = micros();
    if (!req.full_rate && !req.raw_load_cell) {
        portENTER_CRITICAL(&_debug_relay_mux);
        bool was = (_debug_relay.axis_idx() == idx);
        if (was) _debug_relay.stop();
        uint32_t lost = _debug_relay.lost_samples();
        uint32_t dropped = _debug_relay.dropped_batches();
        portEXIT_CRITICAL(&_debug_relay_mux);
        if (was) {
            can_manager.set_debug_axis(DebugStream::DebugRelay::kNoAxis);
            if (_debug_relay_task) xTaskNotifyGive(_debug_relay_task);
            LogOutput::printf("Debug stream: axis %d stopped (lost %u samples, dropped %u batches)", int(axis), (unsigned)lost,
                              (unsigned)dropped);
        }
        return true;
    }
    const char *refusal = nullptr;
    if (_ota_state != OTA_IDLE || _ota_ap.active()) refusal = DebugStream::k_refused_ota;
    portENTER_CRITICAL(&_debug_relay_mux);
    uint8_t active_idx = _debug_relay.axis_idx();
    portEXIT_CRITICAL(&_debug_relay_mux);
    uint32_t load = _last_load_worst_permille;
    uint32_t inc = DebugStream::request_increment_permille(req.full_rate, req.raw_load_cell, _last_hs_fps[idx]);
    if (!refusal) {
        refusal = DebugStream::admission_refusal(active_idx, idx, req.full_rate, req.raw_load_cell, load, _last_hs_fps[idx]);
    }
    if (refusal) {
        _debug_refused_mask = _debug_refused_mask | (uint8_t)(1u << idx);
        if (refusal == DebugStream::k_refused_busy) {
            LogOutput::printf("Debug stream: axis %d refused: axis %d is streaming (one stream at a time)", int(axis),
                              int(MessageTools::axis_id_from_index(active_idx)));
        } else if (refusal == DebugStream::k_refused_load) {
            LogOutput::printf("Debug stream: axis %d refused: CAN load %u.%u %% + %u.%u %% > 70 %%", int(axis), (unsigned)(load / 10),
                              (unsigned)(load % 10), (unsigned)(inc / 10), (unsigned)(inc % 10));
        } else {
            LogOutput::printf("Debug stream: axis %d refused: %s", int(axis), refusal);
        }
        return false;
    }
    portENTER_CRITICAL(&_debug_relay_mux);
    bool is_new = (_debug_relay.axis_idx() != idx);
    _debug_relay.start(idx, req.full_rate, req.raw_load_cell, req.lease_ms, now_ms, now_us);
    portEXIT_CRITICAL(&_debug_relay_mux);
    can_manager.set_debug_axis(idx);
    if (is_new) {
        LogOutput::printf("Debug stream: axis %d granted (full rate %d, raw %d), CAN load %u.%u %% + ~%u.%u %%", int(axis),
                          req.full_rate ? 1 : 0, req.raw_load_cell ? 1 : 0, (unsigned)(load / 10), (unsigned)(load % 10),
                          (unsigned)(inc / 10), (unsigned)(inc % 10));
    }
    return true;
}

// Gateway, CommManagerTask: stop the stream on the axis and free the relay.
void CommManager::gateway_debug_stop_all(const char *why) {
    portENTER_CRITICAL(&_debug_relay_mux);
    uint8_t idx = _debug_relay.axis_idx();
    _debug_relay.stop();
    portEXIT_CRITICAL(&_debug_relay_mux);
    if (idx >= MessageTools::MAX_AXES_COUNT) return;
    can_manager.set_debug_axis(DebugStream::DebugRelay::kNoAxis);
    if (_debug_relay_task) xTaskNotifyGive(_debug_relay_task);
    AxisID axis = MessageTools::axis_id_from_index(idx);
    Message msg = Message_init_zero;
    msg.which_payload = Message_axis_action_tag;
    msg.payload.axis_action.axis_id = axis;
    msg.payload.axis_action.which_action = AxisAction_debug_stream_tag;
    msg.payload.axis_action.action.debug_stream = DebugStreamRequest_init_zero;  // both flags false = stop
    send_message_to_axis(axis, msg);
    LogOutput::printf("Debug stream: axis %d stopped, %s", int(axis), why);
}

// Gateway, CommManagerTask: OTA (household STA or AP session) ends any stream.
void CommManager::update_debug_stream_gateway(void) {
    if (_ota_state == OTA_IDLE && !_ota_ap.active()) return;
    portENTER_CRITICAL(&_debug_relay_mux);
    bool active = _debug_relay.active();
    portEXIT_CRITICAL(&_debug_relay_mux);
    if (active) gateway_debug_stop_all("OTA started");
}

// Gateway, CommManagerTask (CAN read path): O(1), a 16-byte copy under the lock.
void CommManager::debug_sink(void *ctx, uint8_t kind, uint8_t axis_idx, const uint8_t *data, uint8_t dlc, uint32_t now_us) {
    CommManager *self = static_cast<CommManager *>(ctx);
    portENTER_CRITICAL(&self->_debug_relay_mux);
    bool published = (kind == 0) ? self->_debug_relay.on_fp(axis_idx, data, dlc, now_us)
                                 : self->_debug_relay.on_raw(axis_idx, data, dlc, now_us);
    portEXIT_CRITICAL(&self->_debug_relay_mux);
    if (published && self->_debug_relay_task) xTaskNotifyGive(self->_debug_relay_task);
}

void CommManager::debug_relay_task(void *pv_parameters) {
    static_cast<CommManager *>(pv_parameters)->debug_relay_task_func();
}

// Gateway: sends one batch per FrameStream mutex acquisition, then yields, so
// the 10 ms state messages and config replies get the writer in between.
void CommManager::debug_relay_task_func(void) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
        uint32_t now_ms = millis();
        uint32_t now_us = micros();
        bool expired = false;
        uint8_t expired_idx;
        portENTER_CRITICAL(&_debug_relay_mux);
        expired_idx = _debug_relay.axis_idx();
        _debug_relay.tick(now_ms, now_us, expired);
        portEXIT_CRITICAL(&_debug_relay_mux);
        if (expired) {
            can_manager.set_debug_axis(DebugStream::DebugRelay::kNoAxis);
            LogOutput::printf("Debug stream: axis %d lease expired at the gateway (no renewal)",
                              int(MessageTools::axis_id_from_index(expired_idx)));
        }
        for (;;) {
            portENTER_CRITICAL(&_debug_relay_mux);
            bool have = _debug_relay.pop(_debug_batch);
            uint32_t lost = _debug_relay.lost_samples();
            uint32_t dropped = _debug_relay.dropped_batches();
            portEXIT_CRITICAL(&_debug_relay_mux);
            if (!have) break;
            if (!DiyUsb::host_connected()) continue;  // drain, nobody reads it
            _debug_msg.which_payload = Message_debug_sample_batch_tag;
            DebugSampleBatch &b = _debug_msg.payload.debug_sample_batch;
            b.axis_id = MessageTools::axis_id_from_index(_debug_batch.axis_idx);
            b.first_seq = _debug_batch.first_seq;
            b.sample_period_us = DebugStream::kSamplePeriodUs;
            b.gateway_time_us = _debug_batch.gateway_time_us;
            b.lost_samples = lost;
            b.dropped_batches = dropped;
            b.format = DebugStream::kRecordFormat;
            b.samples.size = (pb_size_t)(_debug_batch.count * DebugStream::kRecordSize);
            memcpy(b.samples.bytes, _debug_batch.records, b.samples.size);
            send_message_to_host(_debug_msg);
            taskYIELD();
        }
    }
}

bool CommManager::update_position_limits(float x_contact_point_min, float x_contact_point_max) {
    can_manager.update_position_limits(x_contact_point_min, x_contact_point_max);
    return true;
}

bool CommManager::update_function_id(FunctionID function_id) {
    can_manager.update_function_id(function_id);
    return true;
}

bool CommManager::get_force(AxisID axis_id, float &f_contact_point) {
    if (axis_id == get_axis_id()) {
        f_contact_point = _f_contact_point_own;
        return true;
    }
    if (!active_intercom_channel) return false;
    return active_intercom_channel->get_force(axis_id, f_contact_point);
}

bool CommManager::update_force(float &f_contact_point) {
    _f_contact_point_own = f_contact_point;
    return true;
}

bool CommManager::get_position(AxisID axis_id, float &x_contact_point) {
    if (axis_id == get_axis_id()) {
        x_contact_point = _x_contact_point_own;
        return true;
    }
    if (!active_intercom_channel) return false;
    return active_intercom_channel->get_position(axis_id, x_contact_point);
}

bool CommManager::pop_position(AxisID axis_id, float &x_contact_point, uint8_t &left) {
    left = 0;
    if (!active_intercom_channel) return false;
    return active_intercom_channel->pop_position(axis_id, x_contact_point, left);
}

bool CommManager::get_position_limits(AxisID axis_id, float &x_contact_point_min, float &x_contact_point_max) {
    if (!active_intercom_channel) return false;
    return active_intercom_channel->get_position_limits(axis_id, x_contact_point_min, x_contact_point_max);
}

bool CommManager::get_function_id(AxisID axis_id, FunctionID &function_id) {
    if (axis_id == get_axis_id()) {
        function_id = _config_manager->get_function_id();
        return true;
    }
    if (!active_intercom_channel) return false;
    return active_intercom_channel->get_function_id(axis_id, function_id);
}

bool CommManager::is_online(AxisID axis_id) {
    if (axis_id == get_axis_id()) return true;
    if (!active_intercom_channel) return false;
    return active_intercom_channel->is_online(axis_id);
}

bool CommManager::send_message_to_axis(AxisID axis_id, const Message &message) {
    if (!is_gateway()) return false;
    if (!active_downlink_channel->is_online(axis_id)) return false;
    uint8_t tx_buffer[MessageTools::MAX_ENCODED_SIZE + 2];
    uint16_t crc;
    uint16_t num_bytes_encoded = MessageTools::encode_message_and_calc_crc(message, tx_buffer, MessageTools::MAX_ENCODED_SIZE, crc);
    if (num_bytes_encoded) {
        memcpy(tx_buffer + num_bytes_encoded, &crc, sizeof(uint16_t));
        return active_downlink_channel->send_message_to_axis(axis_id, message, tx_buffer, num_bytes_encoded + sizeof(uint16_t));
    }
    return false;
}

bool CommManager::send_message_to_axis(AxisID axis_id, const Message &message, const uint8_t *raw_data, uint32_t len_raw_data) {
    if (!is_gateway()) return false;
    if (!active_downlink_channel->is_online(axis_id)) return false;
    return active_downlink_channel->send_message_to_axis(axis_id, message, raw_data, len_raw_data);
}

bool CommManager::send_message_to_gateway(const Message &message, CommChannel comm_channel) {
    uint8_t tx_buffer[MessageTools::MAX_ENCODED_SIZE + 2];
    uint16_t crc;
    uint16_t num_bytes_encoded = MessageTools::encode_message_and_calc_crc(message, tx_buffer, MessageTools::MAX_ENCODED_SIZE, crc);
    if (!num_bytes_encoded) return false;
    memcpy(tx_buffer + num_bytes_encoded, &crc, sizeof(uint16_t));
    if (comm_channel == CommChannel::USB_SERIAL) {
        return serial_manager.send_message_to_host(message, tx_buffer, num_bytes_encoded + sizeof(uint16_t));
    }
    bool result = false;
    if (has_gateway()) {
        result = active_uplink_channel->send_message_to_gateway(message, tx_buffer, num_bytes_encoded + sizeof(uint16_t));
    }
    return result;
}

bool CommManager::send_message_to_host(const Message &message) {
    uint8_t tx_buffer[MessageTools::MAX_ENCODED_SIZE + 2];
    uint16_t crc;
    uint16_t num_bytes_encoded = MessageTools::encode_message_and_calc_crc(message, tx_buffer, MessageTools::MAX_ENCODED_SIZE, crc);
    memcpy(tx_buffer + num_bytes_encoded, &crc, sizeof(uint16_t));
    if (!num_bytes_encoded) return false;
    return serial_manager.send_message_to_host(message, tx_buffer, num_bytes_encoded + sizeof(uint16_t));
}

AxisID CommManager::get_axis_id(void) {
    return _config_manager->get_axis_id();
}

GatewayID CommManager::get_gateway_id(void) {
    return _config_manager->get_gateway_id();
}

void CommManager::on_ffb_action(const FFBAction &ffb_action) {
    if (ffb_action.function_id != _config_manager->get_function_id()) return;
    if (_on_ffb_action) {
        _on_ffb_action(ffb_action);
    }
}

bool CommManager::calc_controller_output_value(FunctionBase &function_base, float &controller_output) {
    AxisID primary_axis_id = AxisID(function_base.linked_axes[0] & AxisID_AXIS_ID_MASK);
    float src_value;
    bool success = false;
    switch (function_base.output_mode) {
        case OutputMode_OUTPUT_MODE_FORCE:
            success = get_force(primary_axis_id, src_value);
            break;
        case OutputMode_OUTPUT_MODE_TRAVEL:
            success = get_position(primary_axis_id, src_value);
            break;
        default:
            break;
    }
    if (!success) return false;
    controller_output = normalize_value(src_value, function_base.output_min, function_base.output_max);
    return true;
}

void CommManager::set_controller_axis(ControllerAxis controller_axis, float &value) {
    uint16_t final_value = uint16_t(value * float(JOYSTICK_MAX));
    switch (controller_axis) {
        case ControllerAxis_CONTROLLER_AXIS_X:
            _joystick.setXAxis(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_Y:
            _joystick.setYAxis(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_Z:
            _joystick.setZAxis(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_R_X:
            _joystick.setRxAxis(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_R_Y:
            _joystick.setRyAxis(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_R_Z:
            _joystick.setRzAxis(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_RUD:
            _joystick.setRudder(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_THR:
            _joystick.setThrottle(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_ACC:
            _joystick.setAccelerator(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_BRK:
            _joystick.setBrake(final_value);
            break;
        case ControllerAxis_CONTROLLER_AXIS_STEER:
            _joystick.setSteering(final_value);
            break;
        default:
            break;
    }
}

void CommManager::send_joystick_values(void) {
    if (_joystick_state != JOYSTICK_READY) return;
    uint32_t function_flags = 0;
    FunctionID function_id;
    for (uint8_t axis_idx = 0; axis_idx < MessageTools::MAX_AXES_COUNT; axis_idx++) {
        if (get_function_id(MessageTools::axis_id_from_index(axis_idx), function_id)) {
            if (function_id < 32) {
                function_flags |= 1u << function_id;
            }
        }
    }
    float output_value;
    memset(controller_axis_values, 0, sizeof(controller_axis_values));
    memset(controller_button_values, 0, sizeof(controller_button_values));
    for (uint8_t function_idx = 0; function_idx < _FunctionID_MAX; function_idx++) {
        function_id = FunctionID(function_idx + 1);
        if (function_flags & (1 << function_id)) {
            FunctionBase *function_base = _config_manager->get_function_base(function_id);
            if (function_base && function_base->controller_output_axis) {
                if (calc_controller_output_value(*function_base, output_value)) {
                    if (MessageTools::check_controller_axis_id(function_base->controller_output_axis)) {
                        controller_axis_values[MessageTools::controller_axis_index_from_id(function_base->controller_output_axis)] = output_value;
                    }
                }
            }
        }
    }
    for (uint8_t function_idx = 0; function_idx < _FunctionID_MAX; function_idx++) {
        function_id = FunctionID(function_idx + 1);
        if (function_flags & (1 << function_id)) {
            auto result = _config_manager->get_aux_function(function_id);
            if (std::get<0>(result)) {
                std::get<0>(result)->process(*this, std::get<1>(result));
            }
        }
    }
    for (uint8_t controller_axis_idx = 0; controller_axis_idx < _ControllerAxis_MAX; controller_axis_idx++) {
        ControllerAxis controller_axis = MessageTools::controller_axis_id_from_index(controller_axis_idx);
        set_controller_axis(controller_axis, controller_axis_values[controller_axis_idx]);
    }
    // Read grip shift registers into the upper 24 buttons (indices 24–47).
    // Lower indices (0–23) are reserved for function outputs (e.g., shifter gears).
    if (_grip_reader && _grip_reader->isReady()) {
        _grip_reader->poll();
        for (uint8_t bit = 0; bit < _grip_reader->getNumBits(); bit++) {
            uint8_t buttonIdx = 24 + bit;
            if (buttonIdx < JOYSTICK_BUTTON_COUNT) {
                controller_button_values[buttonIdx] = _grip_reader->isPressed(bit) ? 1 : 0;
            }
        }
    }

    for (uint8_t button_idx = 0; button_idx < CommManager::JOYSTICK_BUTTON_COUNT; button_idx++) {
        _joystick.setButton(button_idx, controller_button_values[button_idx]);
    }
    _joystick.sendState();
}

bool CommManager::calc_input_force_sum(const AxisID *linked_axes, float &input_force) {
    float f_sum = 0.0f;
    float temp;
    bool is_subtractive_axis = false;
    AxisID own_axis_id = get_axis_id();
    bool own_independent = false;
    for (uint8_t idx = 0; idx < (sizeof(FunctionBase::linked_axes) / sizeof(FunctionBase::linked_axes[0])); idx++) {
        AxisID axis_id = AxisID(linked_axes[idx] & AxisID_AXIS_ID_MASK);
        if (axis_id == AxisID_AXIS_UNDEFINED) break;
        if (axis_id == own_axis_id && (linked_axes[idx] & AxisID_AXIS_INDEPENDENT)) {
            own_independent = true;
            break;
        }
    }
    for (uint8_t idx = 0; idx < (sizeof(FunctionBase::linked_axes) / sizeof(FunctionBase::linked_axes[0])); idx++) {
        AxisID axis_id = AxisID(linked_axes[idx] & AxisID_AXIS_ID_MASK);
        if (axis_id == AxisID_AXIS_UNDEFINED) break;
        bool entry_independent = (linked_axes[idx] & AxisID_AXIS_INDEPENDENT);
        if (own_independent) {
            if (axis_id != own_axis_id) continue;
        } else if (entry_independent && axis_id != own_axis_id) {
            continue;
        }
        temp = 0.0f;
        get_force(axis_id, temp);  // get_force won't touch temp if the associated axis is not online, no need to check the return value
        if (linked_axes[idx] & AxisID_AXIS_SUBTRACTIVE) {
            if (axis_id == own_axis_id) is_subtractive_axis = true;
            f_sum -= temp;
        } else {
            f_sum += temp;
        }
    }
    input_force = f_sum;
    return is_subtractive_axis;
}

bool CommManager::calc_input_force_sum(float &input_force) {
    // Topology is precomputed in ConfigManager::update_topology_cache(). The
    // walk over linked_axes happened at config-update time; the hot path just
    // sums the cached fetch list.
    float f_sum = 0.0f;
    uint8_t n = _config_manager->get_force_fetch_count();
    const AxisID own = get_axis_id();
    for (uint8_t i = 0; i < n; i++) {
        const ForceFetchEntry &entry = _config_manager->get_force_fetch_entry(i);
        float temp = 0.0f;
        if (_pf_buffer_on && entry.axis_id != own && MessageTools::check_axis_id(entry.axis_id) &&
            _pf_valid[MessageTools::axis_index_from_id(entry.axis_id)]) {
            temp = _pf_force[MessageTools::axis_index_from_id(entry.axis_id)];  // jitter-buffered partner force
        } else {
            get_force(entry.axis_id, temp);  // get_force won't touch temp if the associated axis is not online
        }
        f_sum += entry.sign * temp;
    }
    input_force = f_sum;
    return _config_manager->is_subtractive_axis();
}

// Partner forces on a linked primary: like the secondary's positions (Main.cpp),
// each loop finds 0, 1 or 2 new frames from a partner (separate ADC clocks, send
// time varying with the partner's loop runtime), so the force sum mixed a fresh
// own force with a randomly 0..2 samples old partner force. One queued frame per
// partner and loop instead, at most one in reserve (older dropped: clock drift);
// an empty queue holds the last value (no extrapolation: forces are noisy).
void CommManager::prepare_partner_forces(bool use_buffer) {
    _pf_buffer_on = use_buffer && active_intercom_channel;
    if (!_pf_buffer_on) {
        for (uint8_t i = 0; i < MessageTools::MAX_AXES_COUNT; i++) _pf_valid[i] = false;
        return;
    }
    const AxisID own = get_axis_id();
    const uint8_t n = _config_manager->get_force_fetch_count();
    for (uint8_t i = 0; i < n; i++) {
        const AxisID axis_id = _config_manager->get_force_fetch_entry(i).axis_id;
        if (axis_id == own || !MessageTools::check_axis_id(axis_id)) continue;
        const uint8_t idx = MessageTools::axis_index_from_id(axis_id);
        float f = 0.0f, x = 0.0f;
        uint8_t left = 0;
        bool got = active_intercom_channel->pop_force_and_position(axis_id, f, x, left);
        while (got && left > 1) {
            got = active_intercom_channel->pop_force_and_position(axis_id, f, x, left);
            _pf_dropped++;
        }
        if (got) {
            _pf_force[idx] = f;
            _pf_valid[idx] = true;
        } else if (_pf_valid[idx]) {
            _pf_bridged++;  // nothing new: keep the last value
        }
        if (!is_online(axis_id)) _pf_valid[idx] = false;  // offline: back to get_force() semantics
    }
}

bool CommManager::calc_final_position(float own_position, float &final_position) {
    switch (_config_manager->get_position_mode()) {
        case POSITION_MODE_USE_OWN:
            final_position = own_position;
            return true;
        case POSITION_MODE_FETCH_PRIMARY: {
            float other;
            if (!get_position(_config_manager->get_primary_axis_for_fetch(), other)) return false;
            final_position = other;
            return true;
        }
        case POSITION_MODE_FETCH_PRIMARY_MIRRORED: {
            float other;
            if (!get_position(_config_manager->get_primary_axis_for_fetch(), other)) return false;
            final_position = _config_manager->get_x_contact_point_center_2x() - other;
            return true;
        }
        case POSITION_MODE_NOT_MEMBER:
            return false;
    }
    return false;
}
