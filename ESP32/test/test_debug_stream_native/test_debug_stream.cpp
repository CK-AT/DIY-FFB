#include <unity.h>

#include "DebugStream.h"

using namespace DebugStream;

void setUp(void) {
}

void tearDown(void) {
}

// --- frame codec --------------------------------------------------------------

void test_int24_round_trip_and_limits(void) {
    uint8_t b[3];
    const int32_t values[] = {0, 1, -1, 12345, -12345, kInt24Max, kInt24Min, 0x400000, -0x400000};
    for (int32_t v : values) {
        put_i24(b, v);
        TEST_ASSERT_EQUAL_INT32(v, get_i24(b));
    }
    // Golden vectors, shared with the plugin's C# decoder (DebugStreamRecorder.DecodeInt24).
    put_i24(b, 1);
    TEST_ASSERT_EQUAL_HEX8(0x01, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, b[1]);
    TEST_ASSERT_EQUAL_HEX8(0x00, b[2]);
    put_i24(b, -1);
    TEST_ASSERT_EQUAL_HEX8(0xFF, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, b[1]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, b[2]);
    put_i24(b, kInt24Max);
    TEST_ASSERT_EQUAL_HEX8(0xFF, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0xFF, b[1]);
    TEST_ASSERT_EQUAL_HEX8(0x7F, b[2]);
    put_i24(b, kInt24Min);  // -0x7FFFFF = 0x800001
    TEST_ASSERT_EQUAL_HEX8(0x01, b[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, b[1]);
    TEST_ASSERT_EQUAL_HEX8(0x80, b[2]);
}

void test_kg_scale_and_saturation(void) {
    TEST_ASSERT_EQUAL_INT32(0, kg_to_i24(0.0f));
    TEST_ASSERT_EQUAL_INT32(10000, kg_to_i24(1.0f));  // 0.1 g per LSB
    TEST_ASSERT_EQUAL_INT32(-25000, kg_to_i24(-2.5f));
    TEST_ASSERT_EQUAL_INT32(1, kg_to_i24(0.00012f));  // rounds to nearest
    TEST_ASSERT_EQUAL_INT32(kInt24Max, kg_to_i24(900.0f));  // > 838.8 kg saturates
    TEST_ASSERT_EQUAL_INT32(kInt24Min, kg_to_i24(-900.0f));
    TEST_ASSERT_TRUE(i24_saturated(kg_to_i24(900.0f)));
    TEST_ASSERT_TRUE(i24_saturated(kg_to_i24(-900.0f)));
    TEST_ASSERT_FALSE(i24_saturated(kg_to_i24(838.0f)));
    volatile float zero = 0.0f;
    float nan = zero / zero;
    TEST_ASSERT_EQUAL_INT32(0, kg_to_i24(nan));
    TEST_ASSERT_FLOAT_WITHIN(0.00006f, 12.3456f, i24_to_kg(kg_to_i24(12.3456f)));
}

void test_loop_us_byte(void) {
    TEST_ASSERT_EQUAL_UINT8(0, loop_us_byte(0));
    TEST_ASSERT_EQUAL_UINT8(117, loop_us_byte(470));
    TEST_ASSERT_EQUAL_UINT8(240, loop_us_byte(960));  // one 1041 SPS period
    TEST_ASSERT_EQUAL_UINT8(254, loop_us_byte(1019));
    TEST_ASSERT_EQUAL_UINT8(255, loop_us_byte(1020));
    TEST_ASSERT_EQUAL_UINT8(255, loop_us_byte(50000));
}

void test_raw_frame_layout(void) {
    uint8_t f[kRawFrameLen];
    pack_raw_frame(f, 0xAB, 1.0f, -1.0f, 480);
    TEST_ASSERT_EQUAL_HEX8(0xAB, f[0]);
    TEST_ASSERT_EQUAL_INT32(10000, get_i24(f + 1));
    TEST_ASSERT_EQUAL_INT32(-10000, get_i24(f + 4));
    TEST_ASSERT_EQUAL_UINT8(120, f[7]);
    // 10000 = 0x002710
    TEST_ASSERT_EQUAL_HEX8(0x10, f[1]);
    TEST_ASSERT_EQUAL_HEX8(0x27, f[2]);
    TEST_ASSERT_EQUAL_HEX8(0x00, f[3]);
}

void test_debug_ids(void) {
    TEST_ASSERT_EQUAL_HEX32(0x780, raw_frame_id(0));
    TEST_ASSERT_EQUAL_HEX32(0x785, raw_frame_id(5));
    TEST_ASSERT_TRUE(is_debug_id(0x780));
    TEST_ASSERT_TRUE(is_debug_id(0x7BF));
    TEST_ASSERT_FALSE(is_debug_id(0x77F));
    TEST_ASSERT_FALSE(is_debug_id(0x7C0));
    TEST_ASSERT_FALSE(is_debug_id(0x7FE));  // ping
    TEST_ASSERT_FALSE(is_debug_id(0x730));  // ISO-TP log link
    TEST_ASSERT_FALSE(is_debug_id(0x100));
}

// --- axis lease -----------------------------------------------------------------

void test_lease_clamp(void) {
    TEST_ASSERT_EQUAL_UINT32(5000, DebugLease::clamp_ms(0));
    TEST_ASSERT_EQUAL_UINT32(1000, DebugLease::clamp_ms(1));
    TEST_ASSERT_EQUAL_UINT32(1000, DebugLease::clamp_ms(999));
    TEST_ASSERT_EQUAL_UINT32(2500, DebugLease::clamp_ms(2500));
    TEST_ASSERT_EQUAL_UINT32(10000, DebugLease::clamp_ms(10001));
}

void test_lease_grant_renew_expire(void) {
    DebugLease l;
    TEST_ASSERT_FALSE(l.active());
    TEST_ASSERT_TRUE(l.request(true, true, 0, 1000));
    TEST_ASSERT_TRUE(l.full_rate());
    TEST_ASSERT_TRUE(l.raw());
    TEST_ASSERT_FALSE(l.check_expired(5999));
    // renewal at 3000 moves the deadline to 8000
    TEST_ASSERT_TRUE(l.request(true, true, 0, 3000));
    TEST_ASSERT_FALSE(l.check_expired(6000));
    TEST_ASSERT_FALSE(l.check_expired(7999));
    TEST_ASSERT_TRUE(l.check_expired(8000));  // exactly at lease_ms
    TEST_ASSERT_FALSE(l.active());
    TEST_ASSERT_FALSE(l.full_rate());
    TEST_ASSERT_FALSE(l.raw());
    TEST_ASSERT_FALSE(l.check_expired(9000));  // reported once
}

void test_lease_stop_and_wrap(void) {
    DebugLease l;
    l.request(false, true, 2000, 0xFFFFFC00u);  // deadline wraps past 0 to 0x3D0
    TEST_ASSERT_FALSE(l.full_rate());
    TEST_ASSERT_TRUE(l.raw());
    TEST_ASSERT_FALSE(l.check_expired(0xFFFFFF00u));
    TEST_ASSERT_FALSE(l.check_expired(0x000003CFu));
    TEST_ASSERT_TRUE(l.check_expired(0x000003D0u));
    l.request(true, false, 0, 0);
    TEST_ASSERT_TRUE(l.active());
    TEST_ASSERT_FALSE(l.request(false, false, 0, 10));  // both false = stop
    TEST_ASSERT_FALSE(l.active());
}

void test_lease_drop_raw(void) {
    DebugLease l;
    l.request(true, true, 0, 0);
    l.drop_raw();
    TEST_ASSERT_TRUE(l.active());
    TEST_ASSERT_TRUE(l.full_rate());
    TEST_ASSERT_FALSE(l.raw());
    l.request(false, true, 0, 0);
    l.drop_raw();
    TEST_ASSERT_FALSE(l.active());
}

void test_skip_guard(void) {
    TEST_ASSERT_FALSE(skip_rate_too_high(50, 49));   // too few samples
    TEST_ASSERT_FALSE(skip_rate_too_high(990, 50));  // 4.8 %
    TEST_ASSERT_FALSE(skip_rate_too_high(950, 50));  // exactly 5 %
    TEST_ASSERT_TRUE(skip_rate_too_high(940, 60));   // 6 %
}

// --- relay ----------------------------------------------------------------------

static void make_fp(uint8_t *f, float force, float pos) {
    memcpy(f, &force, 4);
    memcpy(f + 4, &pos, 4);
}

// One loop of a full-rate + raw stream: F&P then raw.
static bool feed_loop(DebugRelay &r, uint8_t axis, uint8_t seq, uint32_t now_us, float force = 10.0f) {
    uint8_t fp[8], raw[8];
    make_fp(fp, force, 50.0f);
    pack_raw_frame(raw, seq, 1.0f, 0.5f, 400);
    bool a = r.on_fp(axis, fp, 8, now_us);
    bool b = r.on_raw(axis, raw, 8, now_us + 50);
    return a || b;
}

void test_relay_pairing_and_full_batch(void) {
    DebugRelay r;
    r.start(2, true, true, 0, 0, 0);
    uint32_t t = 1000;
    for (int i = 0; i < kBatchRecords - 1; i++) {
        TEST_ASSERT_FALSE(feed_loop(r, 2, uint8_t(i), t));
        t += kSamplePeriodUs;
    }
    TEST_ASSERT_TRUE(feed_loop(r, 2, uint8_t(kBatchRecords - 1), t));  // 20th record publishes
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_FALSE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT8(2, b.axis_idx);
    TEST_ASSERT_EQUAL_UINT8(kBatchRecords, b.count);
    TEST_ASSERT_EQUAL_UINT32(0, b.first_seq);
    TEST_ASSERT_EQUAL_UINT32(1050, b.gateway_time_us);
    const uint8_t *rec = b.records;
    TEST_ASSERT_EQUAL_INT32(10000, get_i24(rec));
    TEST_ASSERT_EQUAL_INT32(5000, get_i24(rec + 3));
    TEST_ASSERT_EQUAL_UINT8(100, rec[6]);
    TEST_ASSERT_EQUAL_HEX8(FLAG_RAW_VALID | FLAG_FP_FRESH, rec[7]);
    float force, pos;
    memcpy(&force, rec + 8, 4);
    memcpy(&pos, rec + 12, 4);
    TEST_ASSERT_EQUAL_FLOAT(10.0f, force);
    TEST_ASSERT_EQUAL_FLOAT(50.0f, pos);
    TEST_ASSERT_EQUAL_UINT32(0, r.lost_samples());
}

void test_relay_ignores_other_axes(void) {
    DebugRelay r;
    r.start(1, true, true, 0, 0, 0);
    uint8_t fp[8], raw[8];
    make_fp(fp, 99.0f, 1.0f);
    pack_raw_frame(raw, 0, 1.0f, 1.0f, 0);
    TEST_ASSERT_FALSE(r.on_fp(3, fp, 8, 0));
    TEST_ASSERT_FALSE(r.on_raw(3, raw, 8, 0));
    bool expired;
    r.tick(0, 100000, expired);
    Batch b;
    TEST_ASSERT_FALSE(r.pop(b));
}

void test_relay_fp_fresh_flag_raw_only(void) {
    // Raw on an unlinked axis without full rate: F&P every 10th loop.
    DebugRelay r;
    r.start(0, false, true, 0, 0, 0);
    uint8_t fp[8], raw[8];
    make_fp(fp, 5.0f, 7.0f);
    uint32_t t = 0;
    for (int i = 0; i < 20; i++) {
        if (i % 10 == 0) r.on_fp(0, fp, 8, t);
        pack_raw_frame(raw, uint8_t(i), 0.1f * i, 0.0f, 0);
        r.on_raw(0, raw, 8, t + 10);
        t += kSamplePeriodUs;
    }
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT8(20, b.count);
    TEST_ASSERT_EQUAL_HEX8(FLAG_RAW_VALID | FLAG_FP_FRESH, b.records[0 * kRecordSize + 7]);
    TEST_ASSERT_EQUAL_HEX8(FLAG_RAW_VALID, b.records[1 * kRecordSize + 7]);
    TEST_ASSERT_EQUAL_HEX8(FLAG_RAW_VALID | FLAG_FP_FRESH, b.records[10 * kRecordSize + 7]);
    float force;
    memcpy(&force, b.records + 5 * kRecordSize + 8, 4);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, force);  // latest F&P repeated
}

void test_relay_saturation_flag(void) {
    DebugRelay r;
    r.start(0, false, true, 0, 0, 0);
    uint8_t raw[8];
    pack_raw_frame(raw, 0, 900.0f, 1.0f, 0);
    r.on_raw(0, raw, 8, 0);
    bool expired;
    r.tick(0, 100000, expired);
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_HEX8(FLAG_RAW_VALID | FLAG_RAW_SATURATED, b.records[7]);  // no F&P seen yet
}

void test_relay_full_rate_only_synthetic_seq(void) {
    DebugRelay r;
    r.start(4, true, false, 0, 0, 0);
    uint8_t fp[8], raw[8];
    pack_raw_frame(raw, 0, 1.0f, 1.0f, 0);
    TEST_ASSERT_FALSE(r.on_raw(4, raw, 8, 0));  // raw ignored when not requested
    bool published = false;
    for (int i = 0; i < kBatchRecords; i++) {
        make_fp(fp, float(i), 0.0f);
        published = r.on_fp(4, fp, 8, uint32_t(i) * kSamplePeriodUs);
    }
    TEST_ASSERT_TRUE(published);
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT8(kBatchRecords, b.count);
    TEST_ASSERT_EQUAL_UINT32(0, b.first_seq);
    TEST_ASSERT_EQUAL_HEX8(FLAG_FP_FRESH | FLAG_SEQ_SYNTHETIC, b.records[7]);
    float force;
    memcpy(&force, b.records + 19 * kRecordSize + 8, 4);
    TEST_ASSERT_EQUAL_FLOAT(19.0f, force);
}

void test_relay_seq_unwrap_across_255(void) {
    DebugRelay r;
    r.start(0, true, true, 0, 0, 0);
    uint32_t t = 0;
    // seq 250..255, 0..13 = 20 consecutive records
    for (int i = 0; i < 20; i++) {
        feed_loop(r, 0, uint8_t(250 + i), t);
        t += kSamplePeriodUs;
    }
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT32(250, b.first_seq);
    TEST_ASSERT_EQUAL_UINT8(20, b.count);
    TEST_ASSERT_EQUAL_UINT32(0, r.lost_samples());
    // the next batch starts at the unwrapped 270
    for (int i = 0; i < 20; i++) {
        feed_loop(r, 0, uint8_t(250 + 20 + i), t);
        t += kSamplePeriodUs;
    }
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT32(270, b.first_seq);
}

void test_relay_gap_closes_batch(void) {
    DebugRelay r;
    r.start(0, true, true, 0, 0, 0);
    uint32_t t = 0;
    for (int i = 0; i < 5; i++) {
        feed_loop(r, 0, uint8_t(i), t);
        t += kSamplePeriodUs;
    }
    // seq 5 and 6 lost
    t += 2 * kSamplePeriodUs;
    TEST_ASSERT_TRUE(feed_loop(r, 0, 7, t));  // the gap publishes the 5-record batch
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT8(5, b.count);
    TEST_ASSERT_EQUAL_UINT32(0, b.first_seq);
    TEST_ASSERT_EQUAL_UINT32(2, r.lost_samples());
    // a second single loss (seq 8)
    t += 2 * kSamplePeriodUs;
    feed_loop(r, 0, 9, t);
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
    TEST_ASSERT_EQUAL_UINT32(7, b.first_seq);
    TEST_ASSERT_EQUAL_UINT32(3, r.lost_samples());
    // a duplicate seq is ignored
    uint8_t raw[8];
    pack_raw_frame(raw, 9, 0.0f, 0.0f, 0);
    TEST_ASSERT_FALSE(r.on_raw(0, raw, 8, t + 100));
    bool expired;
    TEST_ASSERT_TRUE(r.tick(0, t + 100000, expired));  // flush the partial {9}
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT32(9, b.first_seq);
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
}

void test_relay_long_gap_estimated_from_time(void) {
    DebugRelay r;
    r.start(0, true, true, 0, 0, 0);
    feed_loop(r, 0, 10, 0);
    // 1000 periods of silence; the 8-bit seq moved by 1000 % 256 = 232
    uint32_t t = 1000 * kSamplePeriodUs;
    feed_loop(r, 0, uint8_t(10 + 1000), t);
    TEST_ASSERT_EQUAL_UINT32(999, r.lost_samples());
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));  // {10} closed by the gap
    TEST_ASSERT_EQUAL_UINT32(10, b.first_seq);
    bool expired;
    r.tick(0, t + 100000, expired);
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT32(1010, b.first_seq);
}

void test_relay_partial_flush_after_40ms(void) {
    DebugRelay r;
    r.start(0, true, true, 0, 0, 0);
    feed_loop(r, 0, 0, 1000);  // first record arrives at 1050
    feed_loop(r, 0, 1, 1000 + kSamplePeriodUs);
    bool expired;
    TEST_ASSERT_FALSE(r.tick(0, 1050 + kPartialFlushUs - 1, expired));
    Batch b;
    TEST_ASSERT_FALSE(r.pop(b));
    TEST_ASSERT_TRUE(r.tick(0, 1050 + kPartialFlushUs, expired));
    TEST_ASSERT_FALSE(expired);
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT8(2, b.count);
}

void test_relay_ring_drops_oldest(void) {
    DebugRelay r;
    r.start(0, true, true, 0, 0, 0);
    uint32_t t = 0;
    uint32_t seq = 0;
    for (int batch = 0; batch < kRingBatches + 2; batch++) {
        for (int i = 0; i < kBatchRecords; i++) {
            feed_loop(r, 0, uint8_t(seq++), t);
            t += kSamplePeriodUs;
        }
    }
    TEST_ASSERT_EQUAL_UINT8(kRingBatches, r.pending());
    TEST_ASSERT_EQUAL_UINT32(2, r.dropped_batches());
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT32(2 * kBatchRecords, b.first_seq);  // the two oldest are gone
    int n = 1;
    while (r.pop(b)) n++;
    TEST_ASSERT_EQUAL_INT(kRingBatches, n);
    TEST_ASSERT_EQUAL_UINT32((kRingBatches + 1) * kBatchRecords, b.first_seq);
}

void test_relay_lease_renew_and_expiry(void) {
    DebugRelay r;
    r.start(3, false, true, 2000, 0, 0);  // gateway deadline 2000 + 1000 margin
    bool expired;
    r.tick(2999, 0, expired);
    TEST_ASSERT_FALSE(expired);
    r.start(3, false, true, 2000, 2000, 0);  // renewal: same axis
    r.tick(4999, 0, expired);
    TEST_ASSERT_FALSE(expired);
    TEST_ASSERT_TRUE(r.active());
    feed_loop(r, 3, 0, 0);
    TEST_ASSERT_TRUE(r.tick(5000, 10, expired));  // expiry publishes the partial batch
    TEST_ASSERT_TRUE(expired);
    TEST_ASSERT_FALSE(r.active());
    TEST_ASSERT_EQUAL_UINT8(DebugRelay::kNoAxis, r.axis_idx());
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT8(1, b.count);
}

void test_relay_stop_flushes_and_new_stream_resets(void) {
    DebugRelay r;
    r.start(0, true, true, 0, 0, 0);
    feed_loop(r, 0, 0, 0);
    feed_loop(r, 0, 5, 5 * kSamplePeriodUs);  // 4 lost
    TEST_ASSERT_EQUAL_UINT32(4, r.lost_samples());
    r.stop();
    TEST_ASSERT_FALSE(r.active());
    Batch b;
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_TRUE(r.pop(b));  // {5} flushed by stop
    TEST_ASSERT_EQUAL_UINT32(5, b.first_seq);
    r.start(0, true, true, 0, 0, 0);
    TEST_ASSERT_EQUAL_UINT32(0, r.lost_samples());
    feed_loop(r, 0, 200, 0);  // fresh seq base
    bool expired;
    r.tick(0, 100000, expired);
    TEST_ASSERT_TRUE(r.pop(b));
    TEST_ASSERT_EQUAL_UINT32(200, b.first_seq);
}

// --- admission ------------------------------------------------------------------

void test_admission_one_stream_at_a_time(void) {
    TEST_ASSERT_NULL(admission_refusal(DebugRelay::kNoAxis, 2, true, true, 318, 104));
    TEST_ASSERT_EQUAL_PTR(k_refused_busy, admission_refusal(2, 3, false, true, 318, 104));
    TEST_ASSERT_NULL(admission_refusal(2, 2, true, true, 600, 1041));  // renewal of the running stream
}

void test_admission_load_cap(void) {
    // raw on a linked axis (already full rate): +1042 frames * 135 bit = 14.1 %
    TEST_ASSERT_EQUAL_UINT32(141, request_increment_permille(true, true, 1042));
    TEST_ASSERT_EQUAL_UINT32(141, request_increment_permille(false, true, 104));
    // full rate + raw on an unlinked axis (104 F&P/s): +938 +1042 frames = 26.7 %
    TEST_ASSERT_EQUAL_UINT32(267, request_increment_permille(true, true, 104));
    TEST_ASSERT_EQUAL_UINT32(0, request_increment_permille(false, false, 104));
    // measured flight baseline 31.8 % (Plan 32 §5.1): granted
    TEST_ASSERT_NULL(admission_refusal(DebugRelay::kNoAxis, 0, true, true, 318, 104));
    // 43.4 % + 26.7 % = 70.1 % > 70 %: refused
    TEST_ASSERT_EQUAL_PTR(k_refused_load, admission_refusal(DebugRelay::kNoAxis, 0, true, true, 434, 104));
    TEST_ASSERT_NULL(admission_refusal(DebugRelay::kNoAxis, 0, true, true, 433, 104));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_int24_round_trip_and_limits);
    RUN_TEST(test_kg_scale_and_saturation);
    RUN_TEST(test_loop_us_byte);
    RUN_TEST(test_raw_frame_layout);
    RUN_TEST(test_debug_ids);
    RUN_TEST(test_lease_clamp);
    RUN_TEST(test_lease_grant_renew_expire);
    RUN_TEST(test_lease_stop_and_wrap);
    RUN_TEST(test_lease_drop_raw);
    RUN_TEST(test_skip_guard);
    RUN_TEST(test_relay_pairing_and_full_batch);
    RUN_TEST(test_relay_ignores_other_axes);
    RUN_TEST(test_relay_fp_fresh_flag_raw_only);
    RUN_TEST(test_relay_saturation_flag);
    RUN_TEST(test_relay_full_rate_only_synthetic_seq);
    RUN_TEST(test_relay_seq_unwrap_across_255);
    RUN_TEST(test_relay_gap_closes_batch);
    RUN_TEST(test_relay_long_gap_estimated_from_time);
    RUN_TEST(test_relay_partial_flush_after_40ms);
    RUN_TEST(test_relay_ring_drops_oldest);
    RUN_TEST(test_relay_lease_renew_and_expiry);
    RUN_TEST(test_relay_stop_flushes_and_new_stream_resets);
    RUN_TEST(test_admission_one_stream_at_a_time);
    RUN_TEST(test_admission_load_cap);
    return UNITY_END();
}
