#pragma once
#include <Arduino.h>
#include <MessageTools.h>

#include "CANManager.h"
#include "CommManager.fwd.h"
#include "DebugStream.h"
#include "ConfigManager.fwd.h"
#include "GripReader.h"
#include "ICommChannel.h"
#include "MasterDds.h"
#include "SerialManager.h"
#include "ESP32OTAPull.h"
#include "OtaApSession.h"

class CommManager {
    public:
        static constexpr uint8_t JOYSTICK_BUTTON_COUNT = 48;
        struct CANConfig {
            uint16_t baud_rate;
            int8_t tx_pin;
            int8_t rx_pin;
        };

        typedef std::function<void(const FFBAction &ffb_action)> OnFFBAction;
        typedef std::function<void(const AxisAction &axis_action, CommChannel comm_channel)> OnAxisAction;
        typedef std::function<void(bool ota_active)> OnOtaStateChange;
        typedef std::function<void(uint8_t dds_index, float phase, float hz)> OnDdsSync;
        void setup(Stream *serial, CANConfig &can_config, ConfigManager *config_manager, OnFFBAction on_ffb_action, OnAxisAction on_axis_action,
                   OnDdsSync on_dds_sync = nullptr, GripReader *grip_reader = nullptr);
        void set_ota_state_callback(OnOtaStateChange on_ota_state_change) {
            _on_ota_state_change = on_ota_state_change;
        }
        AxisID get_axis_id(void);
        GatewayID get_gateway_id(void);
        void process(void);
        bool send_force_and_position(float &f_contact_point, float &x_contact_point);
        // Debug stream, axis side (Plan 32 phase 1). Both run in the pedal loop:
        // debug_raw_enabled() is one volatile read; send_debug_raw() queues the
        // 0x780+axis frame without blocking (skipped if the TX queue is busy).
        bool debug_raw_enabled(void) const {
            return _debug_raw;
        }
        void send_debug_raw(float raw_kg, float kalman_kg, uint32_t loop_us);
        bool send_message_to_gateway(const Message &message, CommChannel comm_channel);
        bool send_message_to_host(const Message &message);
        void send_active_function_message(CommChannel comm_channel);
        void send_axis_config(CommChannel comm_channel);
        void send_function_config(CommChannel comm_channel);
        bool update_position_limits(float x_contact_point_min, float x_contact_point_max);
        bool update_function_id(FunctionID function_id);
        bool get_force(AxisID axis_id, float &f_contact_point);
        bool update_force(float &f_contact_point);
        bool pop_position(AxisID axis_id, float &x_contact_point, uint8_t &left);
        bool get_position(AxisID axis_id, float &x_contact_point);
        bool get_position_limits(AxisID axis_id, float &x_contact_point_min, float &x_contact_point_max);
        bool get_function_id(AxisID axis_id, FunctionID &function_id);
        bool is_online(AxisID axis_id);
        bool send_message_to_axis(AxisID axis_id, const Message &message);
        bool calc_controller_output_value(FunctionBase &function_base, float &controller_output);
        // esp_reset_reason() as a short name ("POWERON", "PANIC", ...). Shared by the
        // UART0 boot line (Main.cpp) and DeviceInfo.
        static const char *reset_reason_name(void);
        bool is_gateway(void) {
            return active_downlink_channel != nullptr;
        }
        bool has_gateway(void) {
            return active_uplink_channel != nullptr;
        }
        void on_physics_task_start(void) {
            _physics_start_ms = millis();
            _physics_task_started = true;
        }
        // Called once per physics loop iteration (core 1). Only a counter bump;
        // the OTA self-test samples it from CommManagerTask to see the loop alive.
        void on_physics_task_tick(void) {
            _physics_heartbeat = _physics_heartbeat + 1;
        }
        // End of setup(): one of the OTA self-test conditions.
        void on_setup_done(void) {
            _setup_done = true;
        }
        bool calc_input_force_sum(const AxisID *linked_axes, float &input_force);
        bool calc_input_force_sum(float &input_force);
        // Linked primary: once per loop, before calc_input_force_sum(), take one
        // queued force per partner axis (jitter buffer); false = use the newest
        // received force as before (e.g. on a secondary, which consumes the
        // primary's queue for its position instead).
        void prepare_partner_forces(bool use_buffer);
        uint32_t partner_force_bridged(void) const {
            return _pf_bridged;
        }
        uint32_t partner_force_dropped(void) const {
            return _pf_dropped;
        }
        bool calc_input_force_sum(float own_force, float &input_force) {
            update_force(own_force);
            return calc_input_force_sum(input_force);
        }
        bool calc_final_position(float own_position, float &final_position);
        float get_controller_output_value(ControllerAxis controller_axis) {
            return controller_axis_values[MessageTools::controller_axis_index_from_id(controller_axis)];
        }
        void set_controller_output_value(ControllerAxis controller_axis, float &value) {
            controller_axis_values[MessageTools::controller_axis_index_from_id(controller_axis)] = value;
        }
        bool set_controller_button_value(uint8_t button_index, bool pressed) {
            if (button_index >= JOYSTICK_BUTTON_COUNT) return false;
            controller_button_values[button_index] = pressed ? 1 : 0;
            return true;
        }

    private:
        bool _pf_buffer_on = false;
        float _pf_force[MessageTools::MAX_AXES_COUNT] = {};
        bool _pf_valid[MessageTools::MAX_AXES_COUNT] = {};
        uint32_t _pf_bridged = 0;
        uint32_t _pf_dropped = 0;
        enum JoystickState {
            JOYSTICK_PRE_INIT,
            JOYSTICK_USB_UP,
            JOYSTICK_PRE_READY,
            JOYSTICK_READY
        };
        enum OtaState {
            OTA_IDLE,
            OTA_PREPARE_WIFI,
            OTA_SCAN_WIFI,     // diagnostic scan for the SSID before connecting
            OTA_WAIT_FOR_WIFI,
            OTA_CHECK,
            OTA_UPDATE,
            OTA_ERROR
        };
        bool setup_can(CANConfig &can_config);
        bool setup_serial(Stream *serial);
        void connect_ota_wifi();
        void on_gateway_packet_received(const uint8_t *buffer, size_t size, CommChannel comm_channel);
        void on_gateway_message(const Message &msg, const uint8_t *protobuf_msg, uint16_t len_protobuf_msg, CommChannel comm_channel);
        void on_axis_packet_received(AxisID axis_id, const uint8_t *data, size_t len, CommChannel comm_channel);
        void on_axis_message(AxisID axis_id, const Message &msg, const uint8_t *protobuf_msg, uint16_t len_protobuf_msg, CommChannel comm_channel);
        bool send_message_to_axis(AxisID axis_id, const Message &message, const uint8_t *raw_data, uint32_t len_raw_data);
        void send_active_function_message(AxisID axis_id, FunctionID function_id, CommChannel comm_channel);
        void send_axis_log_msg(const char *buff, bool local_only = false);
        void send_gateway_log_msg(const char *buff);
        void pump_log(int max_samples, int timeout = 0);
        void on_ffb_action(const FFBAction &ffb_action);
        void periodic_task_func(void);
        void send_gateway_state_message(GatewayID gateway_id, uint8_t online_flags);
        void update_can_bus_stats(uint32_t now);
        bool send_axis_state_message(AxisID axis_id, uint8_t &online_flags);
        bool send_device_info(CommChannel comm_channel);
        void build_device_info_message(Message &msg);
        void send_joystick_values(void);
        void set_controller_axis(ControllerAxis controller_axis, float &value);
        void setup_joystick(void);
        void update_joystick_state();
        void refresh_force_pos_rate(const AxisID *linked_axes);
        // Debug stream (Plan 32). Axis: lease + flags; gateway: relay + admission.
        void handle_debug_stream_request(const DebugStreamRequest &request);
        void stop_debug_stream_axis(const char *why);
        void update_debug_stream_axis(void);
        bool gateway_debug_request(const AxisAction &action);
        void gateway_debug_stop_all(const char *why);
        void update_debug_stream_gateway(void);
        static void debug_sink(void *ctx, uint8_t kind, uint8_t axis_idx, const uint8_t *data, uint8_t dlc, uint32_t now_us);
        static void debug_relay_task(void *pv_parameters);
        void debug_relay_task_func(void);
        void switch_joystick_state(CommManager::JoystickState new_state) {
            _joystick_state = new_state;
            _ti_joystick_state = micros();
        }
        void update_ota_state();
        void update_ota_self_test();
        // Plan 31 phase 1: gateway serves its own image to the axes over a SoftAP.
        void handle_ota_ap_request(const StartOtaUpdate &request);
        void process_ota_ap_requests(void);
        const char *ota_ap_refusal(void);
        void switch_ota_state(CommManager::OtaState new_state) {
            _ota_state = new_state;
            _ti_ota_state = micros();
            _ota_http_retries = 0;
            _ota_state_delay_us = k_ota_state_delay_us;
            if (_on_ota_state_change) {
                _on_ota_state_change(new_state != OtaState::OTA_IDLE);
            }
        }
        void on_axis_state_change(AxisID axis_id, bool is_online);
        void on_gateway_state_change(ICommChannel *comm_channel, bool is_online);
        static void periodic_task(void *pv_parameters) {
            CommManager *log_output = (CommManager *)pv_parameters;
            for (;;) {
                log_output->periodic_task_func();
                delay(1);
            }
        }

        SerialManager serial_manager;
        CANManager can_manager;
        MasterDds _master_dds;
        uint32_t _ti_last_dds_sync = 0;
        // CanBusStats (Plan 32 phase 0): snapshot every second, sent while a host
        // holds the port open.
        static constexpr uint32_t k_can_bus_stats_interval_us = 1000000;
        uint32_t _ti_last_can_bus_stats = 0;
        uint32_t _usb_lost_prev = 0;
        ConfigManager *_config_manager;
        float _f_contact_point_own = 0.0f;
        float _x_contact_point_own = 0.0f;
        uint32_t ti_last_state_updates = 5000;
        uint32_t ti_last_joystick_update = 0;
        OnFFBAction _on_ffb_action;
        OnAxisAction _on_axis_action;
        OnDdsSync _on_dds_sync;
        OnOtaStateChange _on_ota_state_change;
        Message log_msg = Message_init_zero;
        Message _state_message = Message_init_default;
        ICommChannel *active_uplink_channel = nullptr;
        ICommChannel *active_intercom_channel = nullptr;
        ICommChannel *active_downlink_channel = nullptr;
        bool _is_axis = false;
        bool _is_gateway = false;
        bool _config_manager_initialized = false;
        CANConfig _can_config;
        char _usb_product_name[30] = {};
        static const uint16_t JOYSTICK_MIN = 0;
        static const uint16_t JOYSTICK_MAX = 65535;
        JoystickState _joystick_state = JOYSTICK_PRE_INIT;
        uint32_t _ti_joystick_state;
        bool _physics_task_started = false;
        bool _force_pos_full_rate = false;
        uint8_t _force_pos_tick = 0;
        // Debug stream, axis side. The lease is changed from CommManagerTask /
        // SerialManagerTask (requests, expiry) and the physics task (gateway
        // offline), under _debug_mux; the pedal loop only reads the two volatiles.
        portMUX_TYPE _debug_mux = portMUX_INITIALIZER_UNLOCKED;
        DebugStream::DebugLease _debug_lease;
        volatile bool _debug_full_rate = false;
        volatile bool _debug_raw = false;
        bool _fp_queued = false;           // pedal loop: F&P queued in this iteration
        uint8_t _debug_seq = 0;            // pedal loop only
        volatile uint32_t _debug_sent = 0;     // written by the pedal loop only
        volatile uint32_t _debug_skipped = 0;  // written by the pedal loop only
        uint32_t _debug_sent_prev = 0;
        uint32_t _debug_skipped_prev = 0;
        uint32_t _debug_sent_start = 0;
        uint32_t _debug_skipped_start = 0;
        uint32_t _ti_debug_window_ms = 0;
        // Debug stream, gateway side. One spinlock guards the relay; it is fed by
        // the CAN read path (CommManagerTask), controlled by host requests
        // (SerialManagerTask) and drained by DebugRelayTask.
        portMUX_TYPE _debug_relay_mux = portMUX_INITIALIZER_UNLOCKED;
        DebugStream::DebugRelay _debug_relay;
        DebugStream::Batch _debug_batch = {};  // relay task only
        TaskHandle_t _debug_relay_task = nullptr;
        Message _debug_msg = Message_init_zero;  // relay task only (not on its stack)
        volatile uint8_t _debug_refused_mask = 0;
        uint32_t _last_load_worst_permille = 0;  // last CanBusStats interval
        uint32_t _last_hs_fps[MessageTools::MAX_AXES_COUNT] = {};
        float controller_axis_values[_ControllerAxis_MAX] = {};
        uint8_t controller_button_values[JOYSTICK_BUTTON_COUNT] = {};
        GripReader *_grip_reader = nullptr;
        ESP32OTAPull ota = {};
        OtaState _ota_state = OtaState::OTA_IDLE;
        uint32_t _ti_ota_state;
        // Plan 31 phase 4 (the user saw an axis fail with "OTA: HTTP failed"):
        // a GET that fails at connection level (refused / timeout, typically
        // the first connect right after joining the gateway's AP) is retried
        // up to k_ota_http_retries times, 1 s apart, before giving up.
        static constexpr uint32_t k_ota_state_delay_us = 100000;  // before each CHECK / UPDATE attempt
        static constexpr uint32_t k_ota_http_retry_delay_us = 1000000;
        static constexpr uint8_t k_ota_http_retries = 3;
        uint8_t _ota_http_retries = 0;
        uint32_t _ota_state_delay_us = k_ota_state_delay_us;
        bool ota_http_retry(const char *what, int code);
        String _ota_url;
        WifiInfo _wifi_info;
        bool _device_info_sent = false;
        bool _host_connected = false;  // gateway: USB CDC DTR seen last loop
        // DeviceInfo repeats after a host opens the port (see the loop): the frame
        // sent right on the DTR edge can be thrown away by the host's open (.NET and
        // pyserial clear their RX buffer around Open()). Repeat until the host shows
        // it is reading (any valid frame from it over USB), at most k_info_repeats.
        static constexpr uint8_t k_info_repeats = 3;
        uint32_t _host_edge_us = 0;
        uint8_t _info_repeat_idx = k_info_repeats;
        volatile bool _host_frame_seen = false;  // set by the SerialManager task
        uint32_t _axis_ota_quiet_until = 0;
        // OTA self-test (Plan 31 phase 0), see update_ota_self_test()
        volatile bool _setup_done = false;
        volatile uint32_t _physics_heartbeat = 0;
        volatile uint32_t _physics_start_ms = 0;
        uint32_t _physics_heartbeat_seen = 0;
        uint32_t _ti_physics_heartbeat_ms = 0;
        uint32_t _ti_last_self_test_ms = 0;
        bool _self_test_done = false;
        bool _self_test_stuck_logged = false;
        // OTA access-point session (gateway only), see OtaApSession.h
        OtaApSession _ota_ap;
        // Host requests for the session, SerialManagerTask -> CommManagerTask
        // (Plan 31 phase 2: the session and its status records live on one task).
        struct OtaApHostRequest {
                uint8_t axis;  // AXIS_UNDEFINED = stop
                bool allow_downgrades;
                bool force;
                uint8_t parallel;  // StartOtaUpdate.parallel_axes, 0 = not given
        };
        QueueHandle_t _ota_ap_requests = nullptr;
        Message _ota_status_msg = Message_init_zero;
};
