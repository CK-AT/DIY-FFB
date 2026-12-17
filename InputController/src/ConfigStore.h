#pragma once

// NVS storage of the controller config (Plan 30 §5.2).
//
//   namespace `ctrl`:  `cfg` = encoded InputControllerConfig
//                      `ver` = InputControllerSchema it was written with
//   namespace `grip`:  the pre-Plan-30 grip firmware's AS5600 calibration
//                      (`min`, `span`); read once for migration, erased by
//                      clear_config.
//
// Callers validate before save(): a config that fails validation never
// touches NVS.

#include <stdint.h>

#include "diy_input_controller.pb.h"

namespace config_store {

enum class LoadStatus {
    NONE,             // nothing stored
    OK,
    DECODE_FAILED,    // bytes present but not a decodable config
    SCHEMA_MISMATCH,  // written by a firmware with another schema version
};

LoadStatus load(InputControllerConfig &out);
bool save(const InputControllerConfig &cfg);
// Erases `ctrl` and the old `grip` calibration, so a factory reset doesn't
// bring the old calibration back through the migration path.
bool erase();

// The grip firmware's stored calibration, if any.
bool load_grip_calibration(int32_t &min_abs, int32_t &span);

}  // namespace config_store
