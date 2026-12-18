#include <unity.h>

#include "OtaSelfTest.h"

using namespace OtaSelfTest;

namespace {

// A healthy axis at 15 s: everything the healthy path needs.
Inputs healthy_axis() {
    Inputs in;
    in.uptime_ms = 15000;
    in.pending_verify = true;
    in.setup_done = true;
    in.role = Role::Axis;
    in.physics_started = true;
    in.physics_run_ms = 12000;
    in.physics_idle_ms = 5;
    in.can_online = true;
    in.gateway_seen = true;
    return in;
}

Inputs healthy_gateway() {
    Inputs in;
    in.uptime_ms = 15000;
    in.pending_verify = true;
    in.setup_done = true;
    in.role = Role::Gateway;
    in.usb_host = true;
    return in;
}

}  // namespace

void setUp(void) {
}

void tearDown(void) {
}

// USB/serial-flashed or already valid image: never touched.
void test_not_pending(void) {
    Inputs in = healthy_axis();
    in.pending_verify = false;
    TEST_ASSERT_EQUAL(Decision::NotPending, evaluate(in));
    in.uptime_ms = 500000;
    TEST_ASSERT_EQUAL(Decision::NotPending, evaluate(in));
}

void test_axis_healthy(void) {
    TEST_ASSERT_EQUAL(Decision::ValidHealthy, evaluate(healthy_axis()));
    TEST_ASSERT_EQUAL_STRING("", missing(healthy_axis()));
}

void test_min_uptime(void) {
    Inputs in = healthy_axis();
    in.uptime_ms = k_min_uptime_ms - 1;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    in.uptime_ms = k_min_uptime_ms;
    TEST_ASSERT_EQUAL(Decision::ValidHealthy, evaluate(in));
}

void test_axis_physics_run_time(void) {
    Inputs in = healthy_axis();
    in.physics_run_ms = k_min_physics_run_ms - 1;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    TEST_ASSERT_EQUAL_STRING("physics run < 10 s", missing(in));
}

void test_axis_physics_stalled_never_validates(void) {
    Inputs in = healthy_axis();
    in.physics_idle_ms = k_physics_stall_ms;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    // not even by the fallback: a dead control loop must roll back
    in.uptime_ms = k_fallback_uptime_ms + 60000;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    TEST_ASSERT_EQUAL_STRING("physics task stalled", missing(in));
}

void test_axis_physics_not_started(void) {
    Inputs in = healthy_axis();
    in.physics_started = false;
    in.uptime_ms = k_fallback_uptime_ms;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
}

void test_axis_no_gateway_falls_back(void) {
    Inputs in = healthy_axis();
    in.gateway_seen = false;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    TEST_ASSERT_EQUAL_STRING("no gateway on CAN", missing(in));
    in.uptime_ms = k_fallback_uptime_ms - 1;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    in.uptime_ms = k_fallback_uptime_ms;
    TEST_ASSERT_EQUAL(Decision::ValidFallback, evaluate(in));
}

void test_axis_bus_off_waits(void) {
    Inputs in = healthy_axis();
    in.can_online = false;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    TEST_ASSERT_EQUAL_STRING("CAN not online", missing(in));
}

void test_setup_not_done_never_validates(void) {
    Inputs in = healthy_gateway();
    in.setup_done = false;
    in.uptime_ms = k_fallback_uptime_ms + 1;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
}

void test_role_unknown_never_validates(void) {
    Inputs in = healthy_gateway();
    in.role = Role::Unknown;
    in.uptime_ms = k_fallback_uptime_ms + 1;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    TEST_ASSERT_EQUAL_STRING("role unknown", missing(in));
}

void test_ota_active_waits(void) {
    Inputs in = healthy_axis();
    in.ota_active = true;
    in.uptime_ms = k_fallback_uptime_ms + 1;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
}

void test_gateway_usb_host(void) {
    TEST_ASSERT_EQUAL(Decision::ValidHealthy, evaluate(healthy_gateway()));
}

void test_gateway_axis_seen(void) {
    Inputs in = healthy_gateway();
    in.usb_host = false;
    in.axis_seen = true;
    TEST_ASSERT_EQUAL(Decision::ValidHealthy, evaluate(in));
}

// Gateway ignores the physics fields (no physics task on a gateway).
void test_gateway_needs_no_physics(void) {
    Inputs in = healthy_gateway();
    in.physics_started = false;
    in.physics_idle_ms = 0xFFFFFFFFu;
    TEST_ASSERT_EQUAL(Decision::ValidHealthy, evaluate(in));
}

void test_gateway_bench_fallback(void) {
    Inputs in = healthy_gateway();
    in.usb_host = false;
    TEST_ASSERT_EQUAL(Decision::Wait, evaluate(in));
    TEST_ASSERT_EQUAL_STRING("no USB host and no axis on CAN", missing(in));
    in.uptime_ms = k_fallback_uptime_ms;
    TEST_ASSERT_EQUAL(Decision::ValidFallback, evaluate(in));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_not_pending);
    RUN_TEST(test_axis_healthy);
    RUN_TEST(test_min_uptime);
    RUN_TEST(test_axis_physics_run_time);
    RUN_TEST(test_axis_physics_stalled_never_validates);
    RUN_TEST(test_axis_physics_not_started);
    RUN_TEST(test_axis_no_gateway_falls_back);
    RUN_TEST(test_axis_bus_off_waits);
    RUN_TEST(test_setup_not_done_never_validates);
    RUN_TEST(test_role_unknown_never_validates);
    RUN_TEST(test_ota_active_waits);
    RUN_TEST(test_gateway_usb_host);
    RUN_TEST(test_gateway_axis_seen);
    RUN_TEST(test_gateway_needs_no_physics);
    RUN_TEST(test_gateway_bench_fallback);
    return UNITY_END();
}
