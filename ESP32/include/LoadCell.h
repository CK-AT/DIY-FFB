#pragma once

#include <stdint.h>

#include "Main.h"

struct LoadCellConfig {
    uint8_t channel_p = 0;
    uint8_t channel_n = 1;
    float loadcell_rating_kg = LOADCELL_WEIGHT_RATING_KG;
    float excitation_v = LOADCELL_EXCITATION_V;
    float sensitivity_mV_V = LOADCELL_SENSITIVITY_MV_V;
    uint32_t offset_samples = 1000;
    uint32_t variance_samples = 1000;
};

class LoadCellAds1256 {
    private:
        LoadCellConfig _cfg;
        float _zero_point = 0.0;
        float _variance_estimate = 0.0;
        float _standard_deviation_estimate = 0.0;
        bool begin() const;
        float filter_reading(float raw) const;
        mutable float _last_accepted = 0.0f;
        mutable bool _have_accepted = false;
        mutable uint8_t _held = 0;
        mutable uint32_t _rejected = 0;
        mutable float _last_unfiltered = 0.0f;

    public:
        explicit LoadCellAds1256(const LoadCellConfig &cfg = LoadCellConfig());
        float get_reading_kg() const;
        bool try_get_reading_kg(float &reading_kg) const;
        void set_loadcell_rating(uint8_t load_cell_rating_u8);

    public:
        bool set_zero_point(uint32_t sample_count = 0);
        bool estimate_variance(uint32_t sample_count = 0);

    public:
        float get_variance_estimate() const {
            return _variance_estimate;
        }
        float get_standard_deviation_estimate() const {
            return _standard_deviation_estimate;
        }
        // Samples replaced by the plausibility gate since boot (see filter_reading).
        uint32_t rejected_count() const {
            return _rejected;
        }
        // Last reading before the plausibility gate, zero point subtracted, not
        // sign-corrected (Plan 32 debug stream "raw").
        float last_unfiltered_kg() const {
            return _last_unfiltered;
        }
};
