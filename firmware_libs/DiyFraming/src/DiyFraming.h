#pragma once

// Byte-level framing shared by every DIY-FFB firmware (FFB boards, InputController)
// and mirrored by the SimHub plugin (SimHubPlugin/FrameSerial.cs):
//
//   wire frame = COBS( payload || CRC16-Modbus(payload), little-endian ) || 0x00
//
// No protobuf types here: callers encode/decode their own message on top.
// Platform-independent (native-tested); the Arduino Stream wrapper lives in
// DiyFrameStream.h.

#include <stddef.h>
#include <stdint.h>

namespace DiyFraming {

static constexpr uint8_t kDelimiter = 0x00;
static constexpr size_t kCrcSize = 2;

// CRC-16/MODBUS (poly 0xA001 reflected, init 0xFFFF). Check value: "123456789" -> 0x4B37.
uint16_t crc16_modbus(const uint8_t *data, size_t len);

// Appends the CRC of buf[0..len) at buf[len], little-endian. buf needs len + 2
// bytes of room. Returns len + 2.
size_t append_crc(uint8_t *buf, size_t len);

// Checks the trailing CRC of a decoded frame. On success payload_len is the
// length without CRC. Frames too short to hold any payload (< 3 bytes) fail.
bool check_crc(const uint8_t *frame, size_t len, size_t &payload_len);

// Worst-case COBS size of len bytes, excluding the delimiter.
constexpr size_t cobs_max_encoded_size(size_t len) {
    return len + len / 254 + 1;
}

// COBS-encodes src[0..len) into dst (room: cobs_max_encoded_size(len)). Does
// NOT write the delimiter. Returns the encoded length.
size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst);

// Streaming COBS decoder: push received bytes one at a time; a complete, valid
// frame is decoded in place into the caller's buffer and handed to the handler
// at the delimiter. Unlike PacketSerial it never delivers empty, truncated
// (overflowed) or malformed frames -- those are dropped and counted.
class CobsDecoder {
  public:
    using Handler = void (*)(void *ctx, const uint8_t *frame, size_t len);

    CobsDecoder(uint8_t *buf, size_t capacity) : _buf(buf), _capacity(capacity) {}

    void set_handler(Handler handler, void *ctx) {
        _handler = handler;
        _ctx = ctx;
    }

    void push(uint8_t byte);
    void reset();

    uint32_t overflow_count() const { return _overflows; }
    uint32_t malformed_count() const { return _malformed; }

  private:
    void append(uint8_t byte);
    void finish();

    uint8_t *_buf;
    size_t _capacity;
    Handler _handler = nullptr;
    void *_ctx = nullptr;

    size_t _len = 0;
    uint8_t _remaining = 0;  // data bytes left in the current COBS block
    uint8_t _last_code = 0;  // 0 = no block started yet
    bool _overflow = false;

    uint32_t _overflows = 0;
    uint32_t _malformed = 0;
};

}  // namespace DiyFraming
