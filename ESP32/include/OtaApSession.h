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
// A request for an axis queues it (and starts the session if none is
// running). Axes are told to fetch in request order, up to `parallel` at once
// (phase 4; 1 = the sequential v1, the default), and never two within
// OtaAp::k_stagger_ms of each other, so the axes reboot and re-home one after
// another. Each axis has its own state machine, timeouts and HTTP counters; an
// axis holds its slot until it is confirmed or failed. An axis that is not on
// CAN when its turn comes waits (bounded, OtaAp::k_online_wait_ms) without a
// slot and is reported QUEUED + "waiting_online" meanwhile.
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
        // parallel: StartOtaUpdate.parallel_axes (0 = keep the session's value,
        // 1 for a new session); clamped to OtaAp::k_max_parallel.
        // console: from the UART0 "ota-ap" command. Only a session that the
        // console started retries failed axes itself (OtaAp::retry_decision);
        // the plugin runs the same policy, so any host request turns the
        // gateway's own retries off for the session (no double retries).
        const char *request_axis(AxisID axis, bool allow_downgrades, bool force, uint8_t gateway_id, uint32_t parallel = 0,
                                 bool console = false);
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
        void serve_queue(uint32_t now);
        bool relay_axis(uint8_t k, uint32_t now);
        void dequeue(uint8_t index);
        static const char *axis_detail(const OtaAp::AxisRun &run);
        void step_axis(uint8_t k, uint32_t now, bool log_steps);
        void finish_axis(OtaAp::AxisRun &run, uint32_t now);
        void requeue(uint8_t k);
        bool is_active(uint8_t k) const {
            return (_active_mask & (1u << (k - 1))) != 0;
        }
        uint8_t in_flight_count(void) const;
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
        uint8_t _active_mask = 0;  // bit (k-1): relayed, not finished (holds a batch slot)
        OtaAp::Batch _batch;
        uint8_t _confirmed = 0;
        uint8_t _failed = 0;
        // Status to the host (phase 2). Masks: bit (k-1), this session only.
        uint8_t _queued_mask = 0;
        uint8_t _confirmed_mask = 0;
        uint8_t _failed_mask = 0;
        uint8_t _axis_dirty = 0;      // axis phase changed since its last record
        bool _session_dirty = false;  // session state changed since its last record
        const char *_session_detail = "";  // why it stopped / "not_running"
        uint32_t _bytes[OtaAp::k_max_axes] = {};  // bytes_sent per active axis, last poll
        OtaAp::StatusRate _axis_rate[OtaAp::k_max_axes];
        OtaAp::StatusRate _session_rate;
        // Progress/heartbeat records of all axes share this (OtaAp::StatusBudget).
        OtaAp::StatusBudget _progress_budget;
        // Gateway-side retries (console-started sessions only).
        bool _console_retries = false;
        bool _final_round_used = false;
        bool _aborting = false;            // abort_all running: never requeue
        uint8_t _final_candidates = 0;     // bit (k-1): failed after its retries, one more pass at the end
        uint8_t _attempts[OtaAp::k_max_axes] = {};   // relays since its last external request
        uint8_t _rollbacks[OtaAp::k_max_axes] = {};
        // Latest DeviceInfo of each axis, kept across sessions: explains (or
        // not) an axis that fetched the JSON but no firmware (classify_decline).
        char _axis_version[OtaAp::k_max_axes][33] = {};
        char _axis_board[OtaAp::k_max_axes][33] = {};
};
