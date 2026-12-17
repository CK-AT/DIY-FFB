#pragma once

// In-memory ie::Hal for native tests: pin levels and AS5600 registers are set
// by the test, every hardware call is recorded.

#include <stdint.h>
#include <string.h>

#include "InputElementsHal.h"

class FakeHal : public ie::Hal {
  public:
    uint32_t now_ms = 0;
    bool level[64];              // electrical level per GPIO (true = HIGH)
    uint32_t pull[64];           // last pull configured
    bool configured[64] = {};    // pin_input called and not released since
    int releases = 0;

    bool bus_up[2] = {};
    uint32_t bus_freq[2] = {};
    uint16_t angle[2] = {};      // AS5600 RAW ANGLE per bus
    bool fail_next_read[2] = {}; // one failed transaction
    bool fail_reads[2] = {};     // every transaction fails
    uint8_t agc[2] = {};
    uint8_t status[2] = {};
    int reads = 0;

    FakeHal() {
        for (int i = 0; i < 64; i++) level[i] = true;  // pulled up, released
        memset(pull, 0, sizeof(pull));
    }

    uint32_t millis() override { return now_ms; }
    void pin_input(uint8_t pin, uint32_t p) override {
        configured[pin] = true;
        pull[pin] = p;
    }
    void pin_release(uint8_t pin) override {
        configured[pin] = false;
        releases++;
    }
    bool pin_read(uint8_t pin) override { return level[pin]; }
    bool i2c_begin(uint8_t bus, uint8_t, uint8_t, uint32_t freq_hz, bool) override {
        bus_up[bus] = true;
        bus_freq[bus] = freq_hz;
        return true;
    }
    void i2c_end(uint8_t bus) override { bus_up[bus] = false; }
    bool i2c_read(uint8_t bus, uint8_t addr, uint8_t reg, uint8_t *out, size_t len) override {
        reads++;
        if (!bus_up[bus] || addr != 0x36 || fail_reads[bus]) return false;
        if (fail_next_read[bus]) {
            fail_next_read[bus] = false;
            return false;
        }
        if (reg == 0x0C && len == 2) {
            out[0] = (uint8_t)(angle[bus] >> 8);
            out[1] = (uint8_t)(angle[bus] & 0xFF);
            return true;
        }
        if (reg == 0x0B && len == 1) {
            out[0] = status[bus];
            return true;
        }
        if (reg == 0x1A && len == 1) {
            out[0] = agc[bus];
            return true;
        }
        return false;
    }
};

// Small deterministic PRNG (tests must not depend on the platform's rand()).
struct Lcg {
    uint32_t s;
    explicit Lcg(uint32_t seed) : s(seed) {}
    uint32_t next() {
        s = s * 1664525u + 1013904223u;
        return s >> 8;
    }
    int32_t range(int32_t lo, int32_t hi) { return lo + (int32_t)(next() % (uint32_t)(hi - lo + 1)); }
};
