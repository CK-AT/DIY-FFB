#pragma once

// Thin hardware wrapper for the element engine. Everything that touches a pin
// or a bus (GPIO, I2C, SPI) goes through here, so the processing logic runs
// unchanged in native tests against a fake. Arduino implementation: InputElementsArduinoHal.h.
//
// Calls happen from one task only (the app's tick), so implementations need no
// locking.

#include <stddef.h>
#include <stdint.h>

namespace ie {

class Hal {
  public:
    virtual ~Hal() = default;

    virtual uint32_t millis() = 0;

    // Configure a pin as an input with the given pull (Pull enum value).
    virtual void pin_input(uint8_t pin, uint32_t pull) = 0;
    // Hand a pin back: plain input, no pull. Used when a config is torn down,
    // so a pin the next config doesn't use is left inert.
    virtual void pin_release(uint8_t pin) = 0;
    // Electrical level: true = HIGH.
    virtual bool pin_read(uint8_t pin) = 0;

    virtual bool i2c_begin(uint8_t bus, uint8_t sda, uint8_t scl, uint32_t freq_hz, bool internal_pullups) = 0;
    virtual void i2c_end(uint8_t bus) = 0;
    // Register read: write `reg`, repeated start, read `len` bytes. False on
    // NACK, timeout or short read; `out` is then undefined.
    virtual bool i2c_read(uint8_t bus, uint8_t addr, uint8_t reg, uint8_t *out, size_t len) = 0;

    // Read-only SPI for shift-register chains. `host` is 0 or 1, one per chain
    // (kMaxShiftChains). spi_begin: `cs` becomes an output driven HIGH (idle),
    // then the controller takes sck + miso; no MOSI, no hardware CS.
    virtual bool spi_begin(uint8_t host, uint8_t sck, uint8_t miso, uint8_t cs) = 0;
    // Stops the controller and hands sck, miso and cs back as plain inputs.
    virtual void spi_end(uint8_t host) = 0;
    // One chain read, the GripReader sequence: CS LOW, wait `settle_us`, clock
    // in `len` bytes MSB first (sending 0x00) at `freq_hz` in `mode` (0..3),
    // CS HIGH. `out` gets the bytes exactly as clocked in (no inversion).
    virtual void spi_read(uint8_t host, uint8_t cs, uint32_t freq_hz, uint8_t mode, uint32_t settle_us,
                          uint8_t *out, size_t len) = 0;
};

}  // namespace ie
