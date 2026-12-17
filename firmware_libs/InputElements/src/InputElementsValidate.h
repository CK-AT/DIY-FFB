#pragma once

// Config validation (Plan 30 §6.1). USB is the only way into a controller that
// sits inside a grip, so a config must never be able to take it away: a config
// that fails here is rejected as a whole and the running one is kept. The
// engine trusts a validated config (ids resolve, pins are legal) and does not
// re-check at runtime.
//
// Platform-independent: native-tested in InputController/test.

#include <stddef.h>
#include <stdint.h>

#include "InputElementsConfig.h"

namespace ie {

// Numeric values match InputControllerApplyError in
// proto/diy_input_controller.proto (static_asserts in the app's codec).
enum class Error : uint32_t {
    OK = 0,
    DECODE_FAILED = 1,
    TOO_MANY = 2,
    PIN_NOT_ALLOWED = 3,
    PIN_IN_USE = 4,
    DUPLICATE_ID = 5,
    BAD_REFERENCE = 6,
    OUT_OF_RANGE = 7,
    CONFLICT = 8,
    IDENTITY_INVALID = 9,
    NOT_SUPPORTED = 10,
    STORAGE_FAILED = 11,
    NOTHING_TO_DO = 12,
};

struct ValidationResult {
    Error error = Error::OK;
    char field[48] = {};   // proto field path, e.g. "digital_pins[2].pin"
    char reason[96] = {};  // human-readable

    bool ok() const { return error == Error::OK; }
    void clear() {
        error = Error::OK;
        field[0] = '\0';
        reason[0] = '\0';
    }
};

// Which GPIOs a config may use on this board. Bit n = GPIO n allowed. The board
// file decides (USB, strapping, flash/PSRAM and LED pins are left out there),
// the validator only enforces it.
struct BoardPolicy {
    uint64_t allowed_pins;

    bool pin_allowed(uint32_t pin) const { return pin < 64 && ((allowed_pins >> pin) & 1u); }
};

// What an element id refers to. Ids share one namespace across all element
// types that can be referenced (sources and AxisProcs), so a reference is
// unambiguous without a type tag on the wire.
enum class ElementKind : uint8_t { NONE, DIGITAL_PIN, SHIFT_CHAIN, AS5600, AXIS_PROC };

struct ElementLookup {
    ElementKind kind = ElementKind::NONE;
    size_t index = 0;
};

// Linear search (lists are tiny). Used by validate() and once per begin() by the
// engine, never per tick.
ElementLookup find_element(const Config &cfg, uint32_t id);

// Number of digital channels an element provides (0 = not a digital source).
uint32_t digital_channel_count(const Config &cfg, const ElementLookup &el);

bool validate_identity(const Identity &identity, ValidationResult &result);

// Full check. Returns result.ok(); on failure result names the first offending
// field and why.
bool validate(const Config &cfg, const BoardPolicy &board, ValidationResult &result);

}  // namespace ie
