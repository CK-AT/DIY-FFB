#include "InputElementsArduinoHal.h"

#if defined(ARDUINO) && defined(ESP_PLATFORM)

#include <Arduino.h>
#include <Wire.h>

#include "driver/gpio.h"

namespace ie {

namespace {

// Per-transaction I2C timeout. The core default is 50 ms; a stuck bus would
// then cost several ticks per read. A healthy AS5600 read at 100 kHz takes
// ~0.3 ms, so 10 ms is generous and bounds the damage of a hung sensor.
constexpr uint16_t kI2cTimeoutMs = 10;

TwoWire *wire_for(uint8_t bus) {
#if SOC_I2C_NUM > 1
    if (bus == 1) return &Wire1;
#endif
    return bus == 0 ? &Wire : nullptr;
}

}  // namespace

uint32_t ArduinoHal::millis() { return ::millis(); }

void ArduinoHal::pin_input(uint8_t pin, uint32_t pull) {
    pinMode(pin, pull == 1 ? INPUT_PULLUP : (pull == 2 ? INPUT_PULLDOWN : INPUT));
}

void ArduinoHal::pin_release(uint8_t pin) { pinMode(pin, INPUT); }

bool ArduinoHal::pin_read(uint8_t pin) { return digitalRead(pin) == HIGH; }

bool ArduinoHal::i2c_begin(uint8_t bus, uint8_t sda, uint8_t scl, uint32_t freq_hz, bool internal_pullups) {
    TwoWire *w = wire_for(bus);
    if (w == nullptr) return false;
    bool ok = w->begin(sda, scl, freq_hz);
    w->setTimeOut(kI2cTimeoutMs);
    // The core's I2C driver always enables the weak internal pull-ups (the
    // grip runs on exactly those at 100 kHz). With external pull-ups fitted
    // they are only extra load, so drop them when asked.
    if (ok && !internal_pullups) {
        gpio_pullup_dis((gpio_num_t)sda);
        gpio_pullup_dis((gpio_num_t)scl);
    }
    return ok;
}

void ArduinoHal::i2c_end(uint8_t bus) {
    TwoWire *w = wire_for(bus);
    if (w != nullptr) w->end();
}

bool ArduinoHal::i2c_read(uint8_t bus, uint8_t addr, uint8_t reg, uint8_t *out, size_t len) {
    TwoWire *w = wire_for(bus);
    if (w == nullptr || len == 0 || len > 32) return false;
    // Same transaction shape as the grip firmware: register pointer write,
    // repeated start (endTransmission(false)), then the read.
    w->beginTransmission(addr);
    w->write(reg);
    if (w->endTransmission(false) != 0) return false;
    if (w->requestFrom(addr, (uint8_t)len) != len) return false;
    for (size_t i = 0; i < len; i++) out[i] = (uint8_t)w->read();
    return true;
}

}  // namespace ie

#endif
