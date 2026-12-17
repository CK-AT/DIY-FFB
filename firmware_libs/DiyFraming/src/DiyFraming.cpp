#include "DiyFraming.h"

namespace DiyFraming {

uint16_t crc16_modbus(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

size_t append_crc(uint8_t *buf, size_t len) {
    uint16_t crc = crc16_modbus(buf, len);
    buf[len] = (uint8_t)(crc & 0xFF);
    buf[len + 1] = (uint8_t)(crc >> 8);
    return len + kCrcSize;
}

bool check_crc(const uint8_t *frame, size_t len, size_t &payload_len) {
    if (frame == nullptr || len <= kCrcSize) return false;
    size_t n = len - kCrcSize;
    uint16_t expected = (uint16_t)(frame[n] | (frame[n + 1] << 8));
    if (crc16_modbus(frame, n) != expected) return false;
    payload_len = n;
    return true;
}

size_t cobs_encode(const uint8_t *src, size_t len, uint8_t *dst) {
    size_t code_idx = 0;
    size_t w = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < len; i++) {
        if (src[i] == 0) {
            dst[code_idx] = code;
            code = 1;
            code_idx = w++;
        } else {
            dst[w++] = src[i];
            code++;
            if (code == 0xFF) {
                dst[code_idx] = code;
                code = 1;
                code_idx = w++;
            }
        }
    }
    dst[code_idx] = code;
    return w;
}

void CobsDecoder::reset() {
    _len = 0;
    _remaining = 0;
    _last_code = 0;
    _overflow = false;
}

void CobsDecoder::append(uint8_t byte) {
    if (_len < _capacity) {
        _buf[_len++] = byte;
    } else {
        _overflow = true;
    }
}

void CobsDecoder::push(uint8_t byte) {
    if (byte == kDelimiter) {
        finish();
        return;
    }
    if (_remaining == 0) {
        // Code byte. Every block except the first is preceded by the zero the
        // previous block stood for -- unless that block was a full 0xFF run.
        if (_last_code != 0 && _last_code != 0xFF) append(0);
        _last_code = byte;
        _remaining = (uint8_t)(byte - 1);
    } else {
        append(byte);
        _remaining--;
    }
}

void CobsDecoder::finish() {
    if (_last_code == 0) {
        // Back-to-back delimiters (idle/sync bytes): not a frame.
        reset();
        return;
    }
    if (_overflow) {
        _overflows++;
    } else if (_remaining != 0) {
        _malformed++;  // block cut short by the delimiter
    } else if (_len > 0 && _handler != nullptr) {
        _handler(_ctx, _buf, _len);
    }
    reset();
}

}  // namespace DiyFraming
