#include "ConfigCodec.h"

#include <string.h>

#include "DiyFraming.h"
#include "pb_decode.h"
#include "pb_encode.h"

// The proto limits (diy_input_controller.options) and the engine limits must
// agree, or nanopb would accept lists the engine has no room for.
#define IC_ARRAY_COUNT(type, field) (sizeof(((type *)nullptr)->field) / sizeof(((type *)nullptr)->field[0]))
static_assert(IC_ARRAY_COUNT(InputControllerConfig, i2c_buses) == ie::kMaxI2cBuses, "max_count mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerConfig, digital_pins) == ie::kMaxDigitalPins, "max_count mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerConfig, as5600) == ie::kMaxAs5600, "max_count mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerConfig, shift_chains) == ie::kMaxShiftChains, "max_count mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerConfig, axis_procs) == ie::kMaxAxisProcs, "max_count mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerConfig, threshold_buttons) == ie::kMaxThresholdButtons, "max_count mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerConfig, button_maps) == ie::kMaxButtonMaps, "max_count mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerConfig, hat_maps) == ie::kMaxHatMaps, "max_count mismatch");
static_assert(sizeof(((InputControllerIdentity *)nullptr)->product_name) == ie::kProductNameMaxLen + 1,
              "product_name max_size mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerState, axes) == ie::kAxisCount, "state axes mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerState, shift_chain_bits) == ie::kMaxShiftChains, "state chains mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerState, shift_chain_raw) == ie::kMaxShiftChains, "state chains mismatch");
static_assert(IC_ARRAY_COUNT(InputControllerState, hats) == ie::kHatCount, "state hats mismatch");
static_assert(sizeof(((InputControllerState *)nullptr)->buttons.bytes) == ie::kButtonBytes, "state buttons mismatch");

// ApplyResult error codes are ie::Error cast straight through.
static_assert((uint32_t)ie::Error::OK == INPUT_CONTROLLER_APPLY_OK, "");
static_assert((uint32_t)ie::Error::DECODE_FAILED == INPUT_CONTROLLER_APPLY_DECODE_FAILED, "");
static_assert((uint32_t)ie::Error::TOO_MANY == INPUT_CONTROLLER_APPLY_TOO_MANY, "");
static_assert((uint32_t)ie::Error::PIN_NOT_ALLOWED == INPUT_CONTROLLER_APPLY_PIN_NOT_ALLOWED, "");
static_assert((uint32_t)ie::Error::PIN_IN_USE == INPUT_CONTROLLER_APPLY_PIN_IN_USE, "");
static_assert((uint32_t)ie::Error::DUPLICATE_ID == INPUT_CONTROLLER_APPLY_DUPLICATE_ID, "");
static_assert((uint32_t)ie::Error::BAD_REFERENCE == INPUT_CONTROLLER_APPLY_BAD_REFERENCE, "");
static_assert((uint32_t)ie::Error::OUT_OF_RANGE == INPUT_CONTROLLER_APPLY_OUT_OF_RANGE, "");
static_assert((uint32_t)ie::Error::CONFLICT == INPUT_CONTROLLER_APPLY_CONFLICT, "");
static_assert((uint32_t)ie::Error::IDENTITY_INVALID == INPUT_CONTROLLER_APPLY_IDENTITY_INVALID, "");
static_assert((uint32_t)ie::Error::NOT_SUPPORTED == INPUT_CONTROLLER_APPLY_NOT_SUPPORTED, "");
static_assert((uint32_t)ie::Error::STORAGE_FAILED == INPUT_CONTROLLER_APPLY_STORAGE_FAILED, "");
static_assert((uint32_t)ie::Error::NOTHING_TO_DO == INPUT_CONTROLLER_APPLY_NOTHING_TO_DO, "");
static_assert((uint32_t)ie::PULL_UP == INPUT_CONTROLLER_PULL_UP && (uint32_t)ie::PULL_DOWN == INPUT_CONTROLLER_PULL_DOWN, "");
static_assert((uint32_t)ie::CAL_STORED == INPUT_CONTROLLER_CALIBRATION_STORED, "");

namespace codec {

namespace {

ie::ChannelRef channel(bool has, const InputControllerChannelRef &ref) {
    ie::ChannelRef out;
    out.present = has;
    out.source = has ? ref.source : 0;
    out.bit = has ? ref.bit : 0;
    return out;
}

}  // namespace

void to_identity(const InputControllerIdentity &in, ie::Identity &out) {
    memset(&out, 0, sizeof(out));
    // nanopb NUL-terminates decoded strings within max_size; copy defensively anyway.
    strncpy(out.product_name, in.product_name, sizeof(out.product_name) - 1);
    out.pid = in.pid;
}

void to_elements(const InputControllerConfig &in, ie::Config &out) {
    memset(&out, 0, sizeof(out));

    out.has_identity = in.has_identity;
    if (in.has_identity) to_identity(in.identity, out.identity);

    out.i2c_bus_count = in.i2c_buses_count;
    for (size_t i = 0; i < in.i2c_buses_count && i < ie::kMaxI2cBuses; i++) {
        const InputControllerI2cBus &s = in.i2c_buses[i];
        out.i2c_buses[i] = {s.bus, s.sda, s.scl, s.freq_hz, s.internal_pullups};
    }

    out.digital_pin_count = in.digital_pins_count;
    for (size_t i = 0; i < in.digital_pins_count && i < ie::kMaxDigitalPins; i++) {
        const InputControllerDigitalPin &s = in.digital_pins[i];
        out.digital_pins[i] = {s.id, s.pin, (uint32_t)s.pull, s.active_low, s.debounce_ms};
    }

    out.as5600_count = in.as5600_count;
    for (size_t i = 0; i < in.as5600_count && i < ie::kMaxAs5600; i++) {
        const InputControllerAs5600 &s = in.as5600[i];
        out.as5600[i] = {s.id, s.bus, s.invert, s.max_step};
    }

    out.shift_chain_count = in.shift_chains_count;
    for (size_t i = 0; i < in.shift_chains_count && i < ie::kMaxShiftChains; i++) {
        const InputControllerShiftRegChain &s = in.shift_chains[i];
        out.shift_chains[i] = {s.id,       s.sck,      s.miso,           s.cs,         s.bytes,
                               s.freq_hz, s.spi_mode, s.debounce_polls, s.active_low, s.disconnect_on_all_zero};
    }

    out.axis_proc_count = in.axis_procs_count;
    for (size_t i = 0; i < in.axis_procs_count && i < ie::kMaxAxisProcs; i++) {
        const InputControllerAxisProc &s = in.axis_procs[i];
        out.axis_procs[i] = {s.id,         s.source,     s.output_axis, (uint32_t)s.calibration, s.stored_min,
                             s.stored_span, s.invert,     s.deadzone_low, s.deadzone_high};
    }

    out.threshold_button_count = in.threshold_buttons_count;
    for (size_t i = 0; i < in.threshold_buttons_count && i < ie::kMaxThresholdButtons; i++) {
        const InputControllerThresholdButton &s = in.threshold_buttons[i];
        out.threshold_buttons[i] = {s.source, s.on, s.off, s.output_button};
    }

    out.button_map_count = in.button_maps_count;
    for (size_t i = 0; i < in.button_maps_count && i < ie::kMaxButtonMaps; i++) {
        const InputControllerButtonMap &s = in.button_maps[i];
        out.button_maps[i] = {channel(s.has_source, s.source), s.output_button, s.invert};
    }

    out.hat_map_count = in.hat_maps_count;
    for (size_t i = 0; i < in.hat_maps_count && i < ie::kMaxHatMaps; i++) {
        const InputControllerHatMap &s = in.hat_maps[i];
        out.hat_maps[i] = {channel(s.has_up, s.up), channel(s.has_right, s.right), channel(s.has_down, s.down),
                           channel(s.has_left, s.left), s.output_hat};
    }
}

bool validate(const InputControllerConfig &in, const ie::BoardPolicy &board, ie::Config &scratch,
              ie::ValidationResult &result) {
    to_elements(in, scratch);
    return ie::validate(scratch, board, result);
}

bool same_identity(const InputControllerIdentity &a, const InputControllerIdentity &b) {
    return a.pid == b.pid && strncmp(a.product_name, b.product_name, sizeof(a.product_name)) == 0;
}

size_t encode_config(const InputControllerConfig &cfg, uint8_t *buf, size_t cap) {
    pb_ostream_t os = pb_ostream_from_buffer(buf, cap);
    if (!pb_encode(&os, InputControllerConfig_fields, &cfg)) return 0;
    return os.bytes_written;
}

bool decode_config(const uint8_t *buf, size_t len, InputControllerConfig &cfg) {
    cfg = InputControllerConfig_init_zero;
    pb_istream_t is = pb_istream_from_buffer(buf, len);
    return pb_decode(&is, InputControllerConfig_fields, &cfg);
}

size_t encode_frame(const InputControllerMessage &msg, uint8_t *buf, size_t cap) {
    if (cap < DiyFraming::kCrcSize) return 0;
    pb_ostream_t os = pb_ostream_from_buffer(buf, cap - DiyFraming::kCrcSize);
    if (!pb_encode(&os, InputControllerMessage_fields, &msg)) return 0;
    return DiyFraming::append_crc(buf, os.bytes_written);
}

bool decode_frame(const uint8_t *frame, size_t len, InputControllerMessage &msg) {
    size_t payload_len = 0;
    if (!DiyFraming::check_crc(frame, len, payload_len)) return false;
    msg = InputControllerMessage_init_zero;
    pb_istream_t is = pb_istream_from_buffer(frame, payload_len);
    return pb_decode(&is, InputControllerMessage_fields, &msg);
}

}  // namespace codec
