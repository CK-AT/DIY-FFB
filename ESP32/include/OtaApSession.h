#pragma once
#include <Arduino.h>
#include <MessageTools.h>

#include <functional>

#include "OtaApLogic.h"

// Gateway OTA access-point session (Plan 31 §3, phase 1): SoftAP + HTTP server
// (OtaApServer) serving the gateway's own image, and the per-axis sequence
// that tells each axis over ISO-TP to fetch it. Polled from CommManagerTask;
// the decisions are in OtaApLogic.h (natively tested).
//
// v1 is sequential: one axis at a time, in request order. A request for an
// axis queues it (and starts the session if none is running); the next axis is
// told only after the previous one is confirmed or failed.
//
// The gateway never updates itself here: the relayed target is always
// OTA_TARGET_AXES_ONLY with an explicit axis ID, and the gateway's own STA OTA
// state machine is never touched.
class OtaApSession {
    public:
        struct Hooks {
                // Encode + send over ISO-TP (CommManager::send_message_to_axis).
                std::function<bool(AxisID, const Message &)> relay;
                std::function<bool(AxisID)> axis_online;
                // USB host has the CDC port open (DTR).
                std::function<bool()> host_connected;
                // Arm the 180 s window in which the gateway does not ask an axis
                // that drops off / comes back on CAN for its config.
                std::function<void()> arm_quiet_window;
                // Plan 31 phase 2: one OtaSessionStatus record to the host
                // (CommManager::send_message_to_host). Only called from poll()
                // and report_refusal(), i.e. on CommManagerTask.
                std::function<void(const OtaSessionStatus &)> send_status;
        };

        void setup(const Hooks &hooks) {
            _hooks = hooks;
        }
        // Queues axis k. Starts the session if idle. nullptr = accepted,
        // otherwise a refusal code (OtaAp::k_refused_*; OtaAp::refusal_text()
        // for the log). Accepted requests, duplicates included, are answered
        // with the axis' status record at the next poll().
        const char *request_axis(AxisID axis, bool allow_downgrades, bool force, uint8_t gateway_id);
        // Ends the session. why: short code, logged and sent to the host as the
        // session-end detail. When idle, the host still gets an IDLE record
        // ("not_running"), so its stop request is answered too.
        void stop(const char *why);
        // Sends an OTA_AXIS_PHASE_REFUSED record at once (code: OtaAp::k_refused_*).
        void report_refusal(AxisID axis, const char *code);
        // Runs the session and sends due status records. Call every loop, also
        // when idle (a session end or a stop answer may still be pending).
        void poll(void);
        // DeviceInfo relayed from an axis (gateway's on_axis_message).
        void on_axis_device_info(AxisID axis, const DeviceInfo &info);
        // Session not idle (starting, up or stopping): FFB to axes stays off,
        // the gateway's own STA OTA is refused.
        bool active(void) const {
            return _state != State::Idle;
        }
        void log_status(void);
        // Bench aid ("ota-ap key"): the WPA2 key, to UART0 only, never to the
        // host log. Whoever is on the CH343 can reflash the board anyway.
        void print_key_to_uart(void);

    private:
        enum class State : uint8_t { Idle, Scanning, Starting, Up, Stopping };
        static const char *state_name(State state);
        void begin_session(uint8_t gateway_id);
        void bring_up_ap(uint8_t channel);
        void start_next_axis(uint32_t now);
        void finish_axis(OtaAp::AxisRun &run, uint32_t now);
        void abort_all(const char *reason, uint32_t now);
        void log_progress(OtaAp::AxisRun &run, const OtaAp::AxisObservation &obs, uint32_t now);
        void poll_session(uint32_t now);
        void set_state(State state, uint32_t now);
        void mark_axis_dirty(uint8_t k) {
            _axis_dirty |= (uint8_t)(1u << (k - 1));
        }
        void flush_status(uint32_t now);
        void send_record(uint8_t axis, uint8_t phase, uint32_t bytes, const char *detail);

        Hooks _hooks;
        State _state = State::Idle;
        uint32_t _t_start_ms = 0;
        uint32_t _t_state_ms = 0;
        uint32_t _t_last_activity_ms = 0;
        uint32_t _t_last_station_poll_ms = 0;
        uint8_t _stations = 0;
        bool _host_seen = false;
        uint8_t _channel = 0;
        uint8_t _max_connections = OtaAp::k_default_max_connections;
        char _ssid[33] = {};
        char _password[OtaAp::k_password_len + 1] = {};
        char _host[24] = {};
        OtaAp::AxisRun _runs[OtaAp::k_max_axes];
        OtaAp::AxisObservation _info[OtaAp::k_max_axes];  // DeviceInfo part only
        uint8_t _queue[OtaAp::k_max_axes] = {};
        uint8_t _queue_len = 0;
        uint8_t _active_axis = 0;  // 0 = none
        uint8_t _last_quarter = 0;
        uint8_t _confirmed = 0;
        uint8_t _failed = 0;
        // Status to the host (phase 2). Masks: bit (k-1), this session only.
        uint8_t _queued_mask = 0;
        uint8_t _confirmed_mask = 0;
        uint8_t _failed_mask = 0;
        uint8_t _axis_dirty = 0;      // axis phase changed since its last record
        bool _session_dirty = false;  // session state changed since its last record
        const char *_session_detail = "";  // why it stopped / "not_running"
        uint32_t _active_bytes = 0;   // bytes_sent of the active axis, last poll
        OtaAp::StatusRate _axis_rate[OtaAp::k_max_axes];
        OtaAp::StatusRate _session_rate;
};
