#pragma once

// InputElements: the InputController's element engine (Plan 30 §3, §9, §10.2).
//   InputElementsConfig.h    config structs, limits, Outputs
//   InputElementsValidate.h  validate() (Plan 30 §6.1)
//   InputElementsEngine.h    Engine: sources -> processors -> outputs
//   InputElementsHal.h       hardware wrapper interface
//   InputElementsArduinoHal.h  its arduino-esp32 implementation

#include "InputElementsConfig.h"
#include "InputElementsEngine.h"
#include "InputElementsHal.h"
#include "InputElementsValidate.h"

#if defined(ARDUINO) && defined(ESP_PLATFORM)
#include "InputElementsArduinoHal.h"
#endif
