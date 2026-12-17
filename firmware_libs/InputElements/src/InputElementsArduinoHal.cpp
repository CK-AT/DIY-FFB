#include "InputElementsArduinoHal.h"

#if defined(ARDUINO) && defined(ESP_PLATFORM)

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <string.h>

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

// Shift-register chains get the two general-purpose SPI controllers. Host 0 is
// HSPI (SPI3), the controller GripReader uses on PCB 13, so a one-chain config
// (the Warthog grip) runs on exactly the same peripheral; host 1 is FSPI (SPI2).
// Nothing else in the InputController uses SPI (flash/PSRAM sit on SPI0/1).
// Static objects, not GripReader's `new SPIClass`: no heap on config apply.
// SPIClass's constructor only creates its mutex; the bus starts in begin().
SPIClass *spi_for(uint8_t host) {
    static SPIClass hspi(HSPI);
    static SPIClass fspi(FSPI);
    if (host == 0) return &hspi;
    if (host == 1) return &fspi;
    return nullptr;
}

uint8_t spi_mode_const(uint8_t mode) {
    switch (mode) {
        case 1:
            return SPI_MODE1;
        case 2:
            return SPI_MODE2;
        case 3:
            return SPI_MODE3;
        default:
            return SPI_MODE0;
    }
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

bool ArduinoHal::spi_begin(uint8_t host, uint8_t sck, uint8_t miso, uint8_t cs) {
    SPIClass *spi = spi_for(host);
    if (spi == nullptr) return false;
    // GripReader::setup() order: CS is a plain GPIO output, deasserted (HIGH,
    // clock disabled) before the controller takes SCK/MISO. CS must stay a
    // GPIO: on the Warthog it gates the 74HC165 clock (CE) and has to stay low
    // from before the settle delay across all bytes; a hardware CS would be
    // toggled per transfer() byte and give no settle time.
    pinMode(cs, OUTPUT);
    digitalWrite(cs, HIGH);
    // MOSI and hardware SS unused (-1): the chain is read-only.
    bool ok = spi->begin(sck, miso, -1, -1);
    _spi[host] = {true, ok, sck, miso, cs};
    return ok;
}

void ArduinoHal::spi_end(uint8_t host) {
    SPIClass *spi = spi_for(host);
    if (spi == nullptr) return;
    const SpiPins p = _spi[host];
    if (!p.claimed) return;
    spi->end();  // detaches SCK/MISO from the controller (no-op if it never started)
    pinMode(p.sck, INPUT);
    pinMode(p.miso, INPUT);
    pinMode(p.cs, INPUT);  // plain input, like every pin a torn-down config leaves
    _spi[host] = {};
}

void ArduinoHal::spi_read(uint8_t host, uint8_t cs, uint32_t freq_hz, uint8_t mode, uint32_t settle_us, uint8_t *out,
                          size_t len) {
    SPIClass *spi = spi_for(host);
    // A controller that failed to start reads as all zeros, i.e. "grip
    // unplugged" with disconnect_on_all_zero: inputs released, never a crash.
    if (spi == nullptr || !_spi[host].up) {
        memset(out, 0, len);
        return;
    }
    // Verbatim GripReader::poll() bus sequence.
    spi->beginTransaction(SPISettings(freq_hz, MSBFIRST, spi_mode_const(mode)));
    digitalWrite(cs, LOW);
    delayMicroseconds(settle_us);
    for (size_t i = 0; i < len; i++) out[i] = spi->transfer(0x00);
    digitalWrite(cs, HIGH);
    spi->endTransaction();
}

}  // namespace ie

#endif
