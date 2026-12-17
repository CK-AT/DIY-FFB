#include "DiyFrameStream.h"

#if defined(ARDUINO) && defined(ESP_PLATFORM)

namespace DiyFraming {

bool FrameStream::begin(Stream *stream, Handler handler, void *ctx) {
    _stream = stream;
    _decoder.set_handler(handler, ctx);
    if (_sem_write == nullptr) _sem_write = xSemaphoreCreateMutex();
    if (_sem_write == nullptr) return false;
    if (_stream != nullptr) _stream->write(kDelimiter);
    return true;
}

void FrameStream::poll() {
    if (_stream == nullptr) return;
    while (_stream->available() > 0) {
        int byte = _stream->read();
        if (byte < 0) break;
        _decoder.push((uint8_t)byte);
    }
}

bool FrameStream::send(const uint8_t *frame, size_t len, TickType_t wait) {
    if (_stream == nullptr || frame == nullptr || len == 0) return false;
    if (cobs_max_encoded_size(len) + 1 > _tx_capacity) return false;
    if (_sem_write == nullptr || xSemaphoreTake(_sem_write, wait) != pdTRUE) return false;
    size_t n = cobs_encode(frame, len, _tx_buf);
    _tx_buf[n++] = kDelimiter;
    _stream->write(_tx_buf, n);
    xSemaphoreGive(_sem_write);
    return true;
}

}  // namespace DiyFraming

#endif
