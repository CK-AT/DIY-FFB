#pragma once

// DiyFraming over an Arduino Stream (USB CDC, UART): COBS frames in, COBS
// frames out, writes serialised by a FreeRTOS mutex. ESP32/Arduino only; the
// platform-independent pieces are in DiyFraming.h.

#if defined(ARDUINO) && defined(ESP_PLATFORM)

#include <Arduino.h>

#include "DiyFraming.h"

namespace DiyFraming {

class FrameStream {
  public:
    // Called from poll() with a COBS-decoded frame (payload + CRC, CRC not yet
    // checked -- use check_crc()).
    using Handler = CobsDecoder::Handler;

    FrameStream(uint8_t *rx_buf, size_t rx_capacity, uint8_t *tx_buf, size_t tx_capacity)
        : _decoder(rx_buf, rx_capacity), _tx_buf(tx_buf), _tx_capacity(tx_capacity) {}

    // Binds the stream and handler, creates the write mutex and sends one
    // delimiter so the host's decoder starts on a frame boundary.
    bool begin(Stream *stream, Handler handler, void *ctx);

    // Reads everything available and dispatches complete frames. Call from one
    // task only.
    void poll();

    // COBS-encodes frame[0..len) (payload + CRC, see append_crc) and writes it
    // with its delimiter, waiting while the host drains the port (bounded, see
    // write_all). Thread-safe. True only if the whole frame went out; false if
    // the mutex wasn't obtained within `wait`, the frame doesn't fit the TX
    // buffer, or the host stopped reading.
    bool send(const uint8_t *frame, size_t len, TickType_t wait);

    // Max time one send waits for the host without any progress.
    static constexpr uint32_t kStallTimeoutMs = 20;

    uint32_t overflow_count() const { return _decoder.overflow_count(); }
    uint32_t malformed_count() const { return _decoder.malformed_count(); }
    uint32_t cut_frames() const { return _cut_frames; }          // partly sent
    uint32_t dropped_frames() const { return _dropped_frames; }  // nothing sent

  private:
    Stream *_stream = nullptr;
    CobsDecoder _decoder;
    uint8_t *_tx_buf;
    size_t _tx_capacity;
    SemaphoreHandle_t _sem_write = nullptr;

    size_t write_all(const uint8_t *buf, size_t len);
    bool _stalled = false;  // last send hit the stall timeout; single attempts until progress
    bool _resync = false;   // last frame was cut; prefix the next with a delimiter
    uint32_t _cut_frames = 0;
    uint32_t _dropped_frames = 0;
};

// FrameStream that owns its buffers. MaxFrame = largest payload + CRC in either
// direction.
template <size_t MaxFrame>
class FrameStreamWithBuffers : public FrameStream {
  public:
    FrameStreamWithBuffers() : FrameStream(_rx, sizeof(_rx), _tx, sizeof(_tx)) {}

  private:
    uint8_t _rx[MaxFrame];
    uint8_t _tx[cobs_max_encoded_size(MaxFrame) + 2];  // + resync byte + delimiter
};

}  // namespace DiyFraming

#endif
