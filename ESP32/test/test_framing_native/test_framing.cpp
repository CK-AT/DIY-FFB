#include <unity.h>

#include <stdint.h>
#include <string.h>

#include <vector>

#include "DiyFraming.h"

using namespace DiyFraming;

namespace {

struct Captured {
    std::vector<std::vector<uint8_t>> frames;
};

void capture(void *ctx, const uint8_t *frame, size_t len) {
    static_cast<Captured *>(ctx)->frames.emplace_back(frame, frame + len);
}

std::vector<uint8_t> encode(const std::vector<uint8_t> &src) {
    std::vector<uint8_t> out(cobs_max_encoded_size(src.size()));
    size_t n = cobs_encode(src.data(), src.size(), out.data());
    out.resize(n);
    return out;
}

void push_all(CobsDecoder &dec, const std::vector<uint8_t> &bytes) {
    for (uint8_t b : bytes) dec.push(b);
}

std::vector<uint8_t> pattern(size_t len, int kind, uint32_t seed) {
    std::vector<uint8_t> v(len);
    uint32_t x = seed * 2654435761u + 1;
    for (size_t i = 0; i < len; i++) {
        switch (kind) {
            case 0: v[i] = 0; break;                                   // all zeros
            case 1: v[i] = (uint8_t)(1 + i % 255); break;              // no zeros
            case 2: v[i] = 0xFF; break;                                // all 0xFF
            default:                                                   // pseudo-random
                x ^= x << 13; x ^= x >> 17; x ^= x << 5;
                v[i] = (uint8_t)x;
                break;
        }
    }
    return v;
}

}  // namespace

void setUp(void) {}
void tearDown(void) {}

void test_crc_check_value(void) {
    const uint8_t s[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    TEST_ASSERT_EQUAL_HEX16(0x4B37, crc16_modbus(s, sizeof(s)));
}

void test_crc_append_and_check(void) {
    uint8_t buf[8] = {0x10, 0x00, 0x22, 0x33};
    size_t n = append_crc(buf, 4);
    TEST_ASSERT_EQUAL(6, n);
    size_t payload = 0;
    TEST_ASSERT_TRUE(check_crc(buf, n, payload));
    TEST_ASSERT_EQUAL(4, payload);
    buf[2] ^= 0x01;
    TEST_ASSERT_FALSE(check_crc(buf, n, payload));
}

void test_crc_rejects_short_frames(void) {
    uint8_t buf[2] = {0xFF, 0xFF};
    size_t payload = 0;
    TEST_ASSERT_FALSE(check_crc(buf, 0, payload));
    TEST_ASSERT_FALSE(check_crc(buf, 2, payload));
    TEST_ASSERT_FALSE(check_crc(nullptr, 5, payload));
}

// Reference vectors from the COBS paper / Wikipedia.
void test_cobs_known_vectors(void) {
    struct V {
        std::vector<uint8_t> in, out;
    } vs[] = {
        {{0x00}, {0x01, 0x01}},
        {{0x00, 0x00}, {0x01, 0x01, 0x01}},
        {{0x11, 0x22, 0x00, 0x33}, {0x03, 0x11, 0x22, 0x02, 0x33}},
        {{0x11, 0x22, 0x33, 0x44}, {0x05, 0x11, 0x22, 0x33, 0x44}},
        {{0x11, 0x00, 0x00, 0x00}, {0x02, 0x11, 0x01, 0x01, 0x01}},
    };
    for (auto &v : vs) {
        auto enc = encode(v.in);
        TEST_ASSERT_EQUAL(v.out.size(), enc.size());
        TEST_ASSERT_EQUAL_HEX8_ARRAY(v.out.data(), enc.data(), enc.size());
    }
}

// The size range that broke the .NET COBS library (>= 255 bytes), every pattern.
void test_cobs_round_trip_1_to_1600(void) {
    static uint8_t buf[2048];
    CobsDecoder dec(buf, sizeof(buf));
    Captured cap;
    dec.set_handler(capture, &cap);

    for (int kind = 0; kind < 4; kind++) {
        for (size_t len = 1; len <= 1600; len++) {
            auto src = pattern(len, kind, (uint32_t)len);
            auto enc = encode(src);
            TEST_ASSERT_TRUE(enc.size() <= cobs_max_encoded_size(len));
            TEST_ASSERT_NULL(memchr(enc.data(), 0, enc.size()));

            cap.frames.clear();
            push_all(dec, enc);
            dec.push(kDelimiter);
            TEST_ASSERT_EQUAL_MESSAGE(1, cap.frames.size(), "frame not delivered");
            TEST_ASSERT_EQUAL(len, cap.frames[0].size());
            TEST_ASSERT_EQUAL_HEX8_ARRAY(src.data(), cap.frames[0].data(), len);
        }
    }
    TEST_ASSERT_EQUAL(0, dec.overflow_count());
    TEST_ASSERT_EQUAL(0, dec.malformed_count());
}

// The shorter encoding of a 254-byte run (no trailing 0x01 block) decodes too.
void test_cobs_decodes_minimal_254_run(void) {
    static uint8_t buf[512];
    CobsDecoder dec(buf, sizeof(buf));
    Captured cap;
    dec.set_handler(capture, &cap);

    std::vector<uint8_t> enc{0xFF};
    for (int i = 1; i <= 254; i++) enc.push_back((uint8_t)i);
    push_all(dec, enc);
    dec.push(kDelimiter);
    TEST_ASSERT_EQUAL(1, cap.frames.size());
    TEST_ASSERT_EQUAL(254, cap.frames[0].size());
    TEST_ASSERT_EQUAL_HEX8(0xFE, cap.frames[0][253]);
}

void test_idle_delimiters_and_back_to_back_frames(void) {
    static uint8_t buf[64];
    CobsDecoder dec(buf, sizeof(buf));
    Captured cap;
    dec.set_handler(capture, &cap);

    std::vector<uint8_t> a{1, 2, 3}, b{0, 9};
    dec.push(0);
    dec.push(0);
    push_all(dec, encode(a));
    dec.push(0);
    dec.push(0);
    push_all(dec, encode(b));
    dec.push(0);
    // A frame that encodes an empty payload is not delivered either.
    dec.push(0x01);
    dec.push(0);

    TEST_ASSERT_EQUAL(2, cap.frames.size());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(a.data(), cap.frames[0].data(), a.size());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(b.data(), cap.frames[1].data(), b.size());
    TEST_ASSERT_EQUAL(0, dec.malformed_count());
}

void test_overflow_drops_frame_and_recovers(void) {
    static uint8_t buf[16];
    CobsDecoder dec(buf, sizeof(buf));
    Captured cap;
    dec.set_handler(capture, &cap);

    push_all(dec, encode(pattern(40, 3, 7)));
    dec.push(0);
    TEST_ASSERT_EQUAL(0, cap.frames.size());
    TEST_ASSERT_EQUAL(1, dec.overflow_count());

    std::vector<uint8_t> ok{4, 5, 6};
    push_all(dec, encode(ok));
    dec.push(0);
    TEST_ASSERT_EQUAL(1, cap.frames.size());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(ok.data(), cap.frames[0].data(), ok.size());
}

void test_truncated_block_is_dropped(void) {
    static uint8_t buf[16];
    CobsDecoder dec(buf, sizeof(buf));
    Captured cap;
    dec.set_handler(capture, &cap);

    // Code 0x05 promises 4 data bytes, only 2 arrive before the delimiter.
    const uint8_t bad[] = {0x05, 0x11, 0x22, 0x00};
    for (uint8_t x : bad) dec.push(x);
    TEST_ASSERT_EQUAL(0, cap.frames.size());
    TEST_ASSERT_EQUAL(1, dec.malformed_count());
}

void test_full_frame_with_crc(void) {
    static uint8_t buf[64];
    CobsDecoder dec(buf, sizeof(buf));
    Captured cap;
    dec.set_handler(capture, &cap);

    uint8_t frame[16] = {0x08, 0x00, 0x12, 0x03, 0x00, 0x01};
    size_t n = append_crc(frame, 6);
    push_all(dec, encode(std::vector<uint8_t>(frame, frame + n)));
    dec.push(0);
    TEST_ASSERT_EQUAL(1, cap.frames.size());
    size_t payload = 0;
    TEST_ASSERT_TRUE(check_crc(cap.frames[0].data(), cap.frames[0].size(), payload));
    TEST_ASSERT_EQUAL(6, payload);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_crc_check_value);
    RUN_TEST(test_crc_append_and_check);
    RUN_TEST(test_crc_rejects_short_frames);
    RUN_TEST(test_cobs_known_vectors);
    RUN_TEST(test_cobs_round_trip_1_to_1600);
    RUN_TEST(test_cobs_decodes_minimal_254_run);
    RUN_TEST(test_idle_delimiters_and_back_to_back_frames);
    RUN_TEST(test_overflow_drops_frame_and_recovers);
    RUN_TEST(test_truncated_block_is_dropped);
    RUN_TEST(test_full_frame_with_crc);
    return UNITY_END();
}
