#pragma once

// Reference model: the FFB firmware's GripReader (ESP32/src/GripReader.cpp +
// ESP32/include/GripReader.h at commit ee0ef301), the Warthog grip reader on
// PCB 13, copied as literally as possible. Only the SPI transaction is
// replaced: the bytes it would clock in are passed to poll(). A ShiftRegChain
// with the GripReader settings must produce exactly what this produces.
// Do NOT "fix" anything here: it is the spec of the old behaviour.

#include <stdint.h>
#include <string.h>

namespace grip_reader_ref {

class GripReader {
public:
    static constexpr uint8_t MAX_BYTES = 4;   // max supported chain length
    static constexpr uint8_t MAX_BITS = MAX_BYTES * 8;
    static constexpr uint8_t DEBOUNCE_COUNT = 3;  // consecutive matching polls before state changes

    // setup() minus the SPI/CS hardware.
    void setup(uint8_t numBytes) {
        if (numBytes == 0 || numBytes > MAX_BYTES) return;
        _numBytes = numBytes;
        _ready = true;
    }

    // poll() with `wire[i]` standing in for `_spi->transfer(0x00)`.
    void poll(const uint8_t *wire) {
        if (!_ready) return;

        bool allZeros = true;
        for (uint8_t i = 0; i < _numBytes; i++) {
            uint8_t raw = wire[i];
            if (raw != 0x00) allZeros = false;
            _raw[i] = ~raw;
        }

        // All 0x00 raw = floating MISO (grip disconnected) → zero all buttons
        if (allZeros) {
            memset(_raw, 0, sizeof(_raw));
        }

        // Per-bit debounce: only update _data when a bit reads the same
        // value for DEBOUNCE_COUNT consecutive polls.
        uint8_t totalBits = _numBytes * 8;
        for (uint8_t bit = 0; bit < totalBits; bit++) {
            uint8_t byteIdx = bit / 8;
            uint8_t bitMask = 1 << (7 - (bit % 8));
            bool rawBit = (_raw[byteIdx] & bitMask) != 0;
            bool curBit = (_data[byteIdx] & bitMask) != 0;

            if (rawBit == curBit) {
                _counters[bit] = 0;
            } else {
                _counters[bit]++;
                if (_counters[bit] >= DEBOUNCE_COUNT) {
                    _data[byteIdx] ^= bitMask;  // flip the output bit
                    _counters[bit] = 0;
                }
            }
        }
    }

    bool isPressed(uint8_t bitIndex) const {
        uint8_t byteIdx = bitIndex / 8;
        uint8_t bitIdx = 7 - (bitIndex % 8);  // MSB first
        if (byteIdx >= _numBytes) return false;
        return (_data[byteIdx] >> bitIdx) & 1;
    }

    uint8_t getRawByte(uint8_t byteIndex) const {
        if (byteIndex >= _numBytes) return 0;
        return _data[byteIndex];
    }

    uint8_t getNumBits() const { return _numBytes * 8; }

private:
    uint8_t _numBytes = 0;
    uint8_t _data[MAX_BYTES] = {};       // debounced output
    uint8_t _raw[MAX_BYTES] = {};        // latest SPI read (inverted)
    uint8_t _counters[MAX_BITS] = {};    // per-bit debounce counters
    bool _ready = false;
};

}  // namespace grip_reader_ref
