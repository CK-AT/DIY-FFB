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
    // with its delimiter in a single write. Thread-safe. False if the mutex
    // wasn't obtained within `wait`, or the frame doesn't fit the TX buffer.
    bool send(const uint8_t *frame, size_t len, TickType_t wait);

    uint32_t overflow_count() const { return _decoder.overflow_count(); }
    uint32_t malformed_count() const { return _decoder.malformed_count(); }

  private:
    Stream *_stream = nullptr;
    CobsDecoder _decoder;
    uint8_t *_tx_buf;
    size_t _tx_capacity;
    SemaphoreHandle_t _sem_write = nullptr;
};

// FrameStream that owns its buffers. MaxFrame = largest payload + CRC in either
// direction.
template <size_t MaxFrame>
class FrameStreamWithBuffers : public FrameStream {
  public:
    FrameStreamWithBuffers() : FrameStream(_rx, sizeof(_rx), _tx, sizeof(_tx)) {}

  private:
    uint8_t _rx[MaxFrame];
    uint8_t _tx[cobs_max_encoded_size(MaxFrame) + 1];  // + delimiter
};

}  // namespace DiyFraming

#endif
