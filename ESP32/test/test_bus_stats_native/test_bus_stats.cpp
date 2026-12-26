#include <unity.h>

#include "BusStats.h"

using namespace BusStats;

void setUp(void) {
}

void tearDown(void) {
}

// Plan 32 §5: 8-byte frame = 111 bits nominal, 135 worst case; the 0-byte
// ping = 47..55 bits.
void test_frame_bits_match_plan(void) {
    TEST_ASSERT_EQUAL_UINT32(111, frame_bits_nominal(8));
    TEST_ASSERT_EQUAL_UINT32(135, frame_bits_worst(8));
    TEST_ASSERT_EQUAL_UINT32(47, frame_bits_nominal(0));
    TEST_ASSERT_EQUAL_UINT32(55, frame_bits_worst(0));
    // 7-byte FLIGHT_VIB: 103 nominal, stuffed region 90 bits -> 22 stuff bits.
    TEST_ASSERT_EQUAL_UINT32(103, frame_bits_nominal(7));
    TEST_ASSERT_EQUAL_UINT32(125, frame_bits_worst(7));
    // A bogus DLC > 8 is clamped, never overcounted.
    TEST_ASSERT_EQUAL_UINT32(135, frame_bits_worst(15));
}

void test_classify(void) {
    TEST_ASSERT_EQUAL(CLASS_DDS, classify(0x0F0));
    TEST_ASSERT_EQUAL(CLASS_PING, classify(0x7FE));
    TEST_ASSERT_EQUAL(CLASS_HS, classify(0x100));
    TEST_ASSERT_EQUAL(CLASS_HS, classify(0x105));
    TEST_ASSERT_EQUAL(CLASS_FFB, classify(0x213));
    TEST_ASSERT_EQUAL(CLASS_LS, classify(0x311));
    TEST_ASSERT_EQUAL(CLASS_ISOTP, classify(0x700));
    TEST_ASSERT_EQUAL(CLASS_ISOTP, classify(0x735));
    TEST_ASSERT_EQUAL(CLASS_OTHER, classify(0x740));
    TEST_ASSERT_EQUAL(CLASS_DEBUG, classify(0x780));
    TEST_ASSERT_EQUAL(CLASS_DEBUG, classify(0x7BF));
    TEST_ASSERT_EQUAL(CLASS_OTHER, classify(0x7C0));
    TEST_ASSERT_EQUAL(CLASS_OTHER, classify(0x480));  // Plan 31 §10 reserved range
    TEST_ASSERT_EQUAL(CLASS_OTHER, classify(0x000));
}

// Plan 32 §5 table, scenario A: 2 686 eight-byte frames/s -> 29.9 % nominal,
// 36.3 % worst at 1 Mbit/s.
void test_load_permille_against_plan_table(void) {
    const uint32_t n = 2686;
    TEST_ASSERT_EQUAL_UINT32(298, load_permille((uint64_t)n * 111, 1000000, 1000000));
    TEST_ASSERT_EQUAL_UINT32(363, load_permille((uint64_t)n * 135, 1000000, 1000000));
    // Scenario E: 6 486 frames/s -> 87.6 % worst.
    TEST_ASSERT_EQUAL_UINT32(876, load_permille((uint64_t)6486 * 135, 1000000, 1000000));
    // Interval not exactly 1 s: 500 ms with half the bits is the same load.
    TEST_ASSERT_EQUAL_UINT32(363, load_permille((uint64_t)n * 135 / 2, 500000, 1000000));
    // 500 kbit/s doubles it.
    TEST_ASSERT_EQUAL_UINT32(725, load_permille((uint64_t)n * 135, 1000000, 500000));
    TEST_ASSERT_EQUAL_UINT32(0, load_permille(1000, 0, 1000000));
    TEST_ASSERT_EQUAL_UINT32(0, load_permille(1000, 1000000, 0));
}

void test_counter_delta(void) {
    TEST_ASSERT_EQUAL_UINT32(5, counter_delta(10, 15));
    TEST_ASSERT_EQUAL_UINT32(0, counter_delta(10, 10));
    // Driver reinstalled (restart/recover): counter restarted from 0.
    TEST_ASSERT_EQUAL_UINT32(3, counter_delta(1000, 3));
}

void test_counts_and_bits(void) {
    Counters c;
    Snapshot s = {};
    c.take(s, 0);  // first take: starts the interval, reports nothing
    TEST_ASSERT_EQUAL_UINT32(0, s.interval_us);

    for (int i = 0; i < 1000; i++) c.on_rx(0x100, 8);  // axis 1 at 1 kHz
    for (int i = 0; i < 100; i++) c.on_rx(0x103, 8);   // axis 4 at 100 Hz
    c.on_rx(0x311, 8);
    c.on_rx(0x710, 8);
    c.on_tx(0x0F0, 8);
    c.on_tx(0x7FE, 0);
    c.on_tx(0x231, 7);
    c.on_tx(0x700, 3);
    c.on_tx_refused();
    c.on_tx_refused();

    c.take(s, 1000000);
    TEST_ASSERT_EQUAL_UINT32(1000000, s.interval_us);
    TEST_ASSERT_EQUAL_UINT32(1100, s.rx[CLASS_HS]);
    TEST_ASSERT_EQUAL_UINT32(1000, s.hs_per_axis[0]);
    TEST_ASSERT_EQUAL_UINT32(100, s.hs_per_axis[3]);
    TEST_ASSERT_EQUAL_UINT32(1, s.rx[CLASS_LS]);
    TEST_ASSERT_EQUAL_UINT32(1, s.rx[CLASS_ISOTP]);
    TEST_ASSERT_EQUAL_UINT32(1, s.tx[CLASS_ISOTP]);
    TEST_ASSERT_EQUAL_UINT32(2, s.total_frames(CLASS_ISOTP));
    TEST_ASSERT_EQUAL_UINT32(1, s.tx[CLASS_DDS]);
    TEST_ASSERT_EQUAL_UINT32(1, s.tx[CLASS_PING]);
    TEST_ASSERT_EQUAL_UINT32(1, s.tx[CLASS_FFB]);
    TEST_ASSERT_EQUAL_UINT32(4, s.own_tx_total());
    TEST_ASSERT_EQUAL_UINT32(2, s.tx_refused);
    // Refused frames never reached the bus, so they add no bits.
    // 1102 eight-byte rx + the 8-byte DDS tx, then ping (0 B), vib (7 B), ISO-TP (3 B).
    uint32_t worst = 1103 * 135 + 55 + 125 + frame_bits_worst(3);
    uint32_t nominal = 1103 * 111 + 47 + 103 + frame_bits_nominal(3);
    TEST_ASSERT_EQUAL_UINT32(worst, s.bits_worst);
    TEST_ASSERT_EQUAL_UINT32(nominal, s.bits_nominal);
}

void test_take_resets(void) {
    Counters c;
    Snapshot s = {};
    c.take(s, 100);
    c.on_rx(0x100, 8);
    c.on_tx(0x0F0, 8);
    c.on_tx_refused();
    c.on_drain(7);
    c.on_poll_gap(1500);
    c.take(s, 1000100);
    TEST_ASSERT_EQUAL_UINT32(1, s.rx[CLASS_HS]);
    TEST_ASSERT_EQUAL_UINT32(7, s.rx_drain_max);

    c.take(s, 2000100);
    TEST_ASSERT_EQUAL_UINT32(1000000, s.interval_us);
    for (uint8_t k = 0; k < CLASS_COUNT; k++) {
        TEST_ASSERT_EQUAL_UINT32(0, s.rx[k]);
        TEST_ASSERT_EQUAL_UINT32(0, s.tx[k]);
    }
    for (uint8_t a = 0; a < kMaxAxes; a++) TEST_ASSERT_EQUAL_UINT32(0, s.hs_per_axis[a]);
    TEST_ASSERT_EQUAL_UINT32(0, s.bits_worst);
    TEST_ASSERT_EQUAL_UINT32(0, s.bits_nominal);
    TEST_ASSERT_EQUAL_UINT32(0, s.tx_refused);
    TEST_ASSERT_EQUAL_UINT32(0, s.rx_drain_max);
    TEST_ASSERT_EQUAL_UINT32(0, s.rx_poll_gap_max_us);
}

void test_maxima_and_micros_wrap(void) {
    Counters c;
    Snapshot s = {};
    c.take(s, 0xFFFFFF00u);  // micros() about to wrap
    c.on_drain(3);
    c.on_drain(40);
    c.on_drain(12);
    c.on_poll_gap(900);
    c.on_poll_gap(14000);
    c.on_poll_gap(1100);
    c.take(s, 0x000F4140u);  // wrapped: 1 000 000 us later
    TEST_ASSERT_EQUAL_UINT32(40, s.rx_drain_max);
    TEST_ASSERT_EQUAL_UINT32(14000, s.rx_poll_gap_max_us);
    TEST_ASSERT_EQUAL_UINT32(0x000F4140u + 0x100u, s.interval_us);
}

// HS IDs whose low nibble is not a valid axis index are counted in the class
// but not per axis (and must not write out of bounds).
void test_hs_axis_index_out_of_range(void) {
    Counters c;
    Snapshot s = {};
    c.take(s, 0);
    c.on_rx(0x10F, 8);
    c.take(s, 1000);
    TEST_ASSERT_EQUAL_UINT32(1, s.rx[CLASS_HS]);
    uint32_t sum = 0;
    for (uint8_t a = 0; a < kMaxAxes; a++) sum += s.hs_per_axis[a];
    TEST_ASSERT_EQUAL_UINT32(0, sum);
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_frame_bits_match_plan);
    RUN_TEST(test_classify);
    RUN_TEST(test_load_permille_against_plan_table);
    RUN_TEST(test_counter_delta);
    RUN_TEST(test_counts_and_bits);
    RUN_TEST(test_take_resets);
    RUN_TEST(test_maxima_and_micros_wrap);
    RUN_TEST(test_hs_axis_index_out_of_range);
    return UNITY_END();
}
