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
        };

        void setup(const Hooks &hooks) {
            _hooks = hooks;
        }
        // Queues axis k. Starts the session if idle. nullptr = accepted,
        // otherwise a short refusal reason for the log.
        const char *request_axis(AxisID axis, bool allow_downgrades, bool force, uint8_t gateway_id);
        // Ends the session (no-op when idle). why: for the log.
        void stop(const char *why);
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
};
