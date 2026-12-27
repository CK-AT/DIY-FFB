#include "LoadCell.h"

#include <ADS1256.h>
#include <SPI.h>
#include <hal/gpio_ll.h>
#include <math.h>
#include <soc/gpio_struct.h>

#include "LogOutput.h"
#include "Main.h"

namespace {
constexpr float k_adc_clock_mhz = 8.0f;      // ADS1256 clock: 8 MHz on this board (1041 SPS measured at DRATE 1000)
constexpr float k_adc_vref = 2.5f;          // voltage reference
constexpr float k_default_variance = 0.2f * 0.2f;
constexpr float k_variance_min = 0.0001f;
constexpr uint32_t k_adc_drdy_timeout_us = 500000;
constexpr uint32_t k_adc_reset_delay_ms = 5;

float calc_conversion_factor(const LoadCellConfig &cfg) {
    if ((cfg.excitation_v <= 0.0f) || (cfg.sensitivity_mV_V <= 0.0f)) return 1.0f;
    return cfg.loadcell_rating_kg / (cfg.excitation_v * (cfg.sensitivity_mV_V / 1000.0f));
}

bool wait_drdy_timeout(uint32_t timeout_us) {
    uint32_t start = micros();
    while (digitalRead(PIN_DRDY)) {
        if (timeout_us && (micros() - start) > timeout_us) {
            return false;
        }
        delay(1);
    }
    return true;
}

void send_command_no_wait(uint8_t cmd) {
    digitalWrite(PIN_CS, LOW);
    SPI.transfer(cmd);
    delayMicroseconds(2);
    digitalWrite(PIN_CS, HIGH);
}

// Thin wrapper to centralize ADS1256 lifetime and one-time init.
class LoadCellADC {
    public:
        LoadCellADC() : adc(k_adc_clock_mhz, k_adc_vref, /*useresetpin=*/false, PIN_DRDY, PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS) {}

        bool ensure_initialized(const LoadCellConfig &cfg) {
            if (initialized) return true;
            LogOutput::printf("ADS1256: Starting ADC");
            adc.initSpi(k_adc_clock_mhz);
            delay(1000);
            bool drdy_ready = wait_drdy_timeout(k_adc_drdy_timeout_us);
            if (!drdy_ready) {
                LogOutput::printf("ADS1256: DRDY timeout, issuing reset");
                send_command_no_wait(ADS1256_CMD_RESET);
                delay(k_adc_reset_delay_ms);
                drdy_ready = wait_drdy_timeout(k_adc_drdy_timeout_us);
            }
            if (!drdy_ready) {
                LogOutput::printf("ADS1256: DRDY still high, skipping init");
                return false;
            }

            // Start with configured sample rate and gain
            adc.begin(ADC_SAMPLE_RATE, ADS1256_GAIN_64, false);
            LogOutput::printf(" -> started");

            if (!wait_drdy_timeout(k_adc_drdy_timeout_us)) {
                LogOutput::printf("ADS1256: DRDY timeout after start");
                return false;
            }
            float conv = calc_conversion_factor(cfg);
            set_conversion(fabs(conv) > 0.01f ? conv : 1.0f);

            // Select the input pair ONCE. setChannel() writes MUX and then sends
            // SYNC + WAKEUP, which restarts the conversion and the digital filter.
            // It used to run on EVERY read (from LoadCellAds1256::begin()), so each
            // sample waited the full post-SYNC settling time instead of one data
            // period, plus busy-waits on DRDY inside sendCommand(): the axes ran at
            // ~819-874 samples/s instead of the configured rate, with the "ADC read"
            // taking 130-700 us (loop diagnostics, 2026-12-27).
            adc.setChannel(cfg.channel_p, cfg.channel_n);
            if (!wait_drdy_timeout(k_adc_drdy_timeout_us)) {
                LogOutput::printf("ADS1256: DRDY timeout after channel select");
                return false;
            }
            initialized = true;
            return true;
        }

        ADS1256 &ref() {
            return adc;
        }

        // Keeps the library's conversion factor and our own pre-multiplied scale
        // (read_kg_fast) in step.
        void set_conversion(float conv) {
            adc.setConversionFactor(conv);
            // = ADS1256::readCurrentChannel(): (code / 0x7FFFFF) * (2 VREF / PGA) * conv, PGA 64
            _kg_per_count = (2.0f * k_adc_vref / 64.0f) / 8388607.0f * conv;
        }

        // RDATA read of the current conversion. Same bus sequence as
        // ADS1256::readCurrentChannel() (CS low, RDATA, t6 = 50 tCLKIN = 6.25 us at
        // 8 MHz, 3 data bytes, CS high), but the data bytes as one SPI transfer, CS
        // via the GPIO register and the scale pre-multiplied: the library's 4 single
        // byte transfers, digitalWrite and float division made the "adc" section of
        // the axis loop ~80-90 us for ~23 us of bus time. The SPI transaction stays
        // open from initSpi() (only this device on the bus).
        float read_kg_fast() {
            static const uint8_t k_zero[3] = {0, 0, 0};
            uint8_t rx[3];
            gpio_ll_set_level(&GPIO, (gpio_num_t)PIN_CS, 0);
            SPI.transfer(ADS1256_CMD_RDATA);
            delayMicroseconds(7);
            SPI.transferBytes(k_zero, rx, 3);
            gpio_ll_set_level(&GPIO, (gpio_num_t)PIN_CS, 1);
            int32_t code = ((int32_t)rx[0] << 16) | ((int32_t)rx[1] << 8) | (int32_t)rx[2];
            if (code & 0x00800000) code |= (int32_t)0xFF000000;  // sign-extend 24 bit
            return (float)code * _kg_per_count;
        }

    private:
        ADS1256 adc;
        bool initialized = false;
        float _kg_per_count = 0.0f;
};

LoadCellADC &adc_instance() {
    static LoadCellADC instance;
    return instance;
}
}  // namespace

bool LoadCellAds1256::begin() const {
    // Init only: the channel is selected once in ensure_initialized() (re-selecting
    // it per read restarted every conversion, see there).
    return adc_instance().ensure_initialized(_cfg);
}

void LoadCellAds1256::set_loadcell_rating(uint8_t load_cell_rating_u8) {
    if (!begin()) return;
    float original_conversion_factor = calc_conversion_factor(_cfg);

    float updated_conversion_factor = 1.0f;
    if (_cfg.loadcell_rating_kg > 0.0f) {
        updated_conversion_factor = (static_cast<float>(load_cell_rating_u8) * (original_conversion_factor / _cfg.loadcell_rating_kg));
    }
    LogOutput::printf("ADS1256: Updating conversion factor (%.3f -> %.3f)", original_conversion_factor, updated_conversion_factor);

    adc_instance().set_conversion(updated_conversion_factor);
    _cfg.loadcell_rating_kg = load_cell_rating_u8;
}

LoadCellAds1256::LoadCellAds1256(const LoadCellConfig &cfg)
    : _cfg(cfg), _zero_point(0.0f), _variance_estimate(k_default_variance), _standard_deviation_estimate(sqrtf(k_default_variance)) {
    begin();
}

bool LoadCellAds1256::try_get_reading_kg(float &reading_kg) const {
    if (!begin()) return false;
    float raw = adc_instance().read_kg_fast() - _zero_point;
    _last_unfiltered = raw;  // Plan 32: the debug stream's "raw" value
    reading_kg = filter_reading(raw);
    return true;
}

float LoadCellAds1256::get_reading_kg() const {
    float reading = 0.0f;
    if (!try_get_reading_kg(reading)) {
        return _zero_point;  // best effort fallback
    }
    return reading;
}

bool LoadCellAds1256::set_zero_point(uint32_t sample_count) {
    if (!begin()) return false;
    const uint32_t samples = sample_count ? sample_count : _cfg.offset_samples;
    if (samples == 0) return false;

    LogOutput::printf("ADS1256: Identifying loadcell offset (%lu samples)...", static_cast<unsigned long>(samples));

    float loadcell_offset = 0.0f;
    for (uint32_t i = 0; i < samples; i++) {
        loadcell_offset += get_reading_kg();
    }
    loadcell_offset /= static_cast<float>(samples);

    LogOutput::printf(" -> offset = %.3f", loadcell_offset);

    _zero_point = loadcell_offset;
    // The readings jump by the offset now; restart the plausibility gate so it does
    // not hold the pre-zero value. With an offset > k_max_jump_kg (axis 2: -9.4 kg)
    // it held 3 samples, which then landed in estimate_variance() and inflated the
    // noise estimate (0.27 instead of ~0.1 kg^2) and with it the Kalman R (0.4.29-0.4.32).
    _have_accepted = false;
    _held = 0;
    return true;
}

bool LoadCellAds1256::estimate_variance(uint32_t sample_count) {
    if (!begin()) return false;
    const uint32_t samples = sample_count ? sample_count : _cfg.variance_samples;
    if (samples < 2) return false;

    LogOutput::printf("ADS1256: Identifying loadcell variance (%lu samples)...", static_cast<unsigned long>(samples));
    const float var_normalizer = 1.0f / static_cast<float>(samples - 1);
    float variance = 0.0f;
    for (uint32_t i = 0; i < samples; i++) {
        float loadcell_reading = get_reading_kg();
        variance += sq(loadcell_reading) * var_normalizer;
    }

    if (variance < k_variance_min) {
        variance = k_variance_min;
    }

    _standard_deviation_estimate = sqrtf(variance);

    const float sigma3 = _standard_deviation_estimate * 3.0f;
    const float variance3 = variance * 9.0f;

    LogOutput::printf(" -> variance est. = %.5f", variance);
    LogOutput::printf(" -> stddev est.   = %.5f", _standard_deviation_estimate);
    LogOutput::printf(" -> 3-sigma est.  = %.5f (variance eq.: %.5f)", sigma3, variance3);

    _variance_estimate = variance3;  // keep backward-compatible “3*sigma squared” storage
    return true;
}

// Plausibility gate (0.4.29), replacing spike rejection + median-of-3. Debug
// streaming (2026-12-27, ~80k samples on 2 axes, rest and fast pushes) showed no
// outliers at all (largest 5.6 sigma, Gaussian tails), so the median only cost a
// sample of delay; and the spike rejection was dead code (its result was always
// overwritten by the median). What is left is a guard against physically
// impossible readings (a corrupt SPI read, full scale): the fastest real change
// seen was 0.62 kg per sample (646 kg/s), so a jump of more than k_max_jump_kg is
// replaced by the last accepted value. At most k_max_hold samples in a row: a jump
// that persists is real (e.g. after re-zeroing) and is accepted. No delay otherwise.
static constexpr float k_max_jump_kg = 8.0f;
static constexpr uint8_t k_max_hold = 3;

float LoadCellAds1256::filter_reading(float raw) const {
    if (_have_accepted && fabsf(raw - _last_accepted) > k_max_jump_kg && _held < k_max_hold) {
        _held++;
        _rejected++;
        return _last_accepted;
    }
    _held = 0;
    _have_accepted = true;
    _last_accepted = raw;
    return raw;
}
