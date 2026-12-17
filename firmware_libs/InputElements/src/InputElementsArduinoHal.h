#pragma once

// ie::Hal on arduino-esp32 (3.3.x): GPIO via pinMode/digitalRead, I2C bus 0/1
// via Wire/Wire1. ESP32 only; native tests use a fake Hal.

#if defined(ARDUINO) && defined(ESP_PLATFORM)

#include "InputElementsHal.h"

namespace ie {

class ArduinoHal : public Hal {
  public:
    uint32_t millis() override;
    void pin_input(uint8_t pin, uint32_t pull) override;
    void pin_release(uint8_t pin) override;
    bool pin_read(uint8_t pin) override;
    bool i2c_begin(uint8_t bus, uint8_t sda, uint8_t scl, uint32_t freq_hz, bool internal_pullups) override;
    void i2c_end(uint8_t bus) override;
    bool i2c_read(uint8_t bus, uint8_t addr, uint8_t reg, uint8_t *out, size_t len) override;
};

}  // namespace ie

#endif
