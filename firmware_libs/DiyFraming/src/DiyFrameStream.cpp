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

// Writes all of buf, waiting for the host to drain the port as long as it makes
// progress. Why: the CDC port runs with a 0 ms TX timeout (DiyUsb), so one
// USBCDC::write() only delivers what fits TinyUSB's 64-byte FIFO right now --
// roughly 128 bytes -- and a longer frame was silently cut mid-frame.
//
// Waiting is bounded two ways, because the callers include timing-sensitive
// tasks: a single wait never exceeds kStallTimeoutMs without progress, and once
// a send has stalled (port open but not read, or no host at all) the link is
// marked stalled and later sends make one attempt only, until a write moves
// bytes again. So an absent host costs one 20 ms wait, not 20 ms per frame.
size_t FrameStream::write_all(const uint8_t *buf, size_t len) {
    size_t done = 0;
    uint32_t last_progress = millis();
    while (done < len) {
        size_t n = _stream->write(buf + done, len - done);
        if (n > 0) {
            done += n;
            last_progress = millis();
            _stalled = false;
            continue;
        }
        if (_stalled || (millis() - last_progress) >= kStallTimeoutMs) {
            _stalled = true;
            break;
        }
        // Yield (1 tick = 1 ms) rather than spin, so lower-priority tasks on
        // this core keep running while the USB side drains the FIFO.
        vTaskDelay(1);
    }
    return done;
}

bool FrameStream::send(const uint8_t *frame, size_t len, TickType_t wait) {
    if (_stream == nullptr || frame == nullptr || len == 0) return false;
    if (cobs_max_encoded_size(len) + 2 > _tx_capacity) return false;
    if (_sem_write == nullptr || xSemaphoreTake(_sem_write, wait) != pdTRUE) return false;
    size_t n = 0;
    // After a cut frame the host's decoder is mid-frame; a leading delimiter
    // ends that fragment (dropped by CRC) so THIS frame isn't merged into it.
    if (_resync) _tx_buf[n++] = kDelimiter;
    n += cobs_encode(frame, len, _tx_buf + n);
    _tx_buf[n++] = kDelimiter;
    size_t written = write_all(_tx_buf, n);
    bool complete = (written == n);
    if (complete) {
        _resync = false;
    } else if (written > 0) {
        _resync = true;  // something left the device: the host saw a fragment
        _cut_frames++;
    } else {
        _dropped_frames++;  // nothing sent: host decoder still at a boundary
    }
    xSemaphoreGive(_sem_write);
    return complete;
}

}  // namespace DiyFraming

#endif
