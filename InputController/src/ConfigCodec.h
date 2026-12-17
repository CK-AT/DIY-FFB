#pragma once

// Bridge between the wire config (nanopb InputControllerConfig) and the element
// engine's plain structs (ie::Config). firmware_libs carries no protobuf types,
// so this translation lives in the app. Platform-independent: native-tested.

#include <stddef.h>
#include <stdint.h>

#include "InputElementsConfig.h"
#include "InputElementsValidate.h"
#include "diy_input_controller.pb.h"

namespace codec {

// Lossless copy (every wire value keeps its width; validate() judges it).
void to_elements(const InputControllerConfig &in, ie::Config &out);
void to_identity(const InputControllerIdentity &in, ie::Identity &out);

// to_elements + ie::validate. `scratch` (a few KB) holds the translated config
// afterwards, ready for Engine::begin(); callers keep it static, not on a stack.
bool validate(const InputControllerConfig &in, const ie::BoardPolicy &board, ie::Config &scratch,
              ie::ValidationResult &result);

bool same_identity(const InputControllerIdentity &a, const InputControllerIdentity &b);

// Plain InputControllerConfig <-> bytes (what NVS `ctrl/cfg` holds). encode
// returns the length, 0 on failure.
size_t encode_config(const InputControllerConfig &cfg, uint8_t *buf, size_t cap);
bool decode_config(const uint8_t *buf, size_t len, InputControllerConfig &cfg);

// Envelope <-> one frame payload (protobuf + CRC, ready for FrameStream::send).
size_t encode_frame(const InputControllerMessage &msg, uint8_t *buf, size_t cap);
// `frame` is a COBS-decoded frame incl. CRC. False on CRC or decode failure.
bool decode_frame(const uint8_t *frame, size_t len, InputControllerMessage &msg);

// Largest frame in either direction: message + CRC.
static constexpr size_t kMaxFramePayload = InputControllerMessage_size + 2;

}  // namespace codec
