#pragma once
#include <stdint.h>

// Phase-0 OTA self-test decision (Plan 31 §5): when may a freshly OTA'd image,
// booted in ESP_OTA_IMG_PENDING_VERIFY, be marked valid?
//
// Pure logic, no IDF calls, so the native tests cover it. The glue that feeds
// it and acts on the result is OtaRollback.cpp + CommManager::update_ota_self_test().
//
// Until the image is marked valid, ANY reset (panic, watchdog, brown-out, power
// cycle, ESP.restart()) makes the bootloader mark it ABORTED and boot the
// previous image. Hence two failure modes to balance:
//  - too strict: a healthy board on the bench (no bus, no host) is rolled back
//    at its next power cycle -> the 120 s fallback below;
//  - too loose: a broken image is confirmed and boot-loops/ships -> the healthy
//    path needs the things a broken build typically breaks (setup() completes,
//    physics loop runs, CAN talks to the peer, host talks USB).
namespace OtaSelfTest {

// Healthy path: minimum uptime before anything is confirmed. Covers crashes
// shortly after boot (e.g. first config upload, first CAN traffic).
constexpr uint32_t k_min_uptime_ms = 10000;
// Axis: the physics task must have been iterating for this long...
constexpr uint32_t k_min_physics_run_ms = 10000;
// ...and its last heartbeat must be fresher than this. The loop iterates at
// least every 10 ticks even without ADC samples, so 1 s means "stuck".
constexpr uint32_t k_physics_stall_ms = 1000;
// Bench fallback: confirm without the bus/host conditions after this long.
constexpr uint32_t k_fallback_uptime_ms = 120000;

enum class Role : uint8_t { Unknown, Axis, Gateway };

struct Inputs {
        uint32_t uptime_ms = 0;
        bool pending_verify = false;  // running image is ESP_OTA_IMG_PENDING_VERIFY
        bool ota_active = false;      // an OTA download is in progress
        bool setup_done = false;      // setup() returned
        Role role = Role::Unknown;
        // Axis
        bool physics_started = false;
        uint32_t physics_run_ms = 0;   // since the physics task's first iteration
        uint32_t physics_idle_ms = 0;  // since its last heartbeat
        bool can_online = false;       // CANManager bus state ONLINE (not BUS_OFF)
        bool gateway_seen = false;     // gateway pings received (CANManager::is_gateway_online)
        // Gateway
        bool usb_host = false;   // host has the CDC port open (DTR)
        bool axis_seen = false;  // at least one axis online on CAN
};

enum class Decision : uint8_t {
    NotPending,     // nothing to do (USB-flashed / already valid)
    Wait,           // keep the image unconfirmed for now
    ValidHealthy,   // all conditions met -> mark valid
    ValidFallback,  // bench fallback (no bus/host) after k_fallback_uptime_ms -> mark valid
};

inline bool physics_ok(const Inputs &in) {
    return in.physics_started && in.physics_run_ms >= k_min_physics_run_ms && in.physics_idle_ms < k_physics_stall_ms;
}

// The conditions the fallback still insists on: the image booted through
// setup(), knows its role and (axis) runs its control loop.
inline bool basics_ok(const Inputs &in) {
    if (!in.setup_done || in.role == Role::Unknown) return false;
    if (in.role == Role::Axis && !physics_ok(in)) return false;
    return true;
}

inline bool link_ok(const Inputs &in) {
    if (in.role == Role::Axis) return in.can_online && in.gateway_seen;
    if (in.role == Role::Gateway) return in.usb_host || in.axis_seen;
    return false;
}

inline Decision evaluate(const Inputs &in) {
    if (!in.pending_verify) return Decision::NotPending;
    // Never confirm mid-download: the physics task is suspended then, and the
    // decision should reflect normal operation.
    if (in.ota_active) return Decision::Wait;
    if (in.uptime_ms < k_min_uptime_ms || !basics_ok(in)) return Decision::Wait;
    if (link_ok(in)) return Decision::ValidHealthy;
    if (in.uptime_ms >= k_fallback_uptime_ms) return Decision::ValidFallback;
    return Decision::Wait;
}

// First unmet condition, for log lines ("still waiting: ...", "fallback: ...").
inline const char *missing(const Inputs &in) {
    if (!in.pending_verify) return "not pending";
    if (in.ota_active) return "OTA active";
    if (in.uptime_ms < k_min_uptime_ms) return "uptime < 10 s";
    if (!in.setup_done) return "setup() not done";
    if (in.role == Role::Unknown) return "role unknown";
    if (in.role == Role::Axis) {
        if (!in.physics_started) return "physics task not started";
        if (in.physics_idle_ms >= k_physics_stall_ms) return "physics task stalled";
        if (in.physics_run_ms < k_min_physics_run_ms) return "physics run < 10 s";
        if (!in.can_online) return "CAN not online";
        if (!in.gateway_seen) return "no gateway on CAN";
        return "";
    }
    if (!in.usb_host && !in.axis_seen) return "no USB host and no axis on CAN";
    return "";
}

inline const char *decision_name(Decision d) {
    switch (d) {
        case Decision::NotPending: return "not_pending";
        case Decision::Wait: return "wait";
        case Decision::ValidHealthy: return "valid";
        case Decision::ValidFallback: return "valid_fallback";
    }
    return "?";
}

}  // namespace OtaSelfTest
