#include "ConfigStore.h"

#include <Preferences.h>

#include "ConfigCodec.h"

namespace config_store {

namespace {

constexpr const char *kNamespace = "ctrl";
constexpr const char *kKeyConfig = "cfg";
constexpr const char *kKeyVersion = "ver";
constexpr const char *kGripNamespace = "grip";

// Encode/decode buffer. Static: the config is a few KB and setup()/loop() run
// on the 8 KB loop task stack.
uint8_t s_buf[InputControllerConfig_size];

}  // namespace

LoadStatus load(InputControllerConfig &out) {
    Preferences prefs;
    // Read-only begin() fails if the namespace was never written: first boot.
    if (!prefs.begin(kNamespace, true)) return LoadStatus::NONE;
    if (!prefs.isKey(kKeyConfig)) {
        prefs.end();
        return LoadStatus::NONE;
    }
    uint32_t ver = prefs.getUInt(kKeyVersion, INPUT_CONTROLLER_SCHEMA_UNSPECIFIED);
    size_t len = prefs.getBytesLength(kKeyConfig);
    size_t got = (len > 0 && len <= sizeof(s_buf)) ? prefs.getBytes(kKeyConfig, s_buf, sizeof(s_buf)) : 0;
    prefs.end();

    if (ver != INPUT_CONTROLLER_SCHEMA_CURRENT) return LoadStatus::SCHEMA_MISMATCH;
    if (got == 0 || got != len) return LoadStatus::DECODE_FAILED;
    if (!codec::decode_config(s_buf, got, out)) return LoadStatus::DECODE_FAILED;
    return LoadStatus::OK;
}

bool save(const InputControllerConfig &cfg) {
    size_t len = codec::encode_config(cfg, s_buf, sizeof(s_buf));
    if (len == 0) return false;
    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) return false;
    // `ver` first: it only changes with a firmware update, so an interrupted
    // save leaves either the old cfg (still matching) or no cfg at all, never
    // a cfg without a version.
    bool ok = true;
    if (prefs.getUInt(kKeyVersion, 0) != INPUT_CONTROLLER_SCHEMA_CURRENT) {
        ok = prefs.putUInt(kKeyVersion, INPUT_CONTROLLER_SCHEMA_CURRENT) == sizeof(uint32_t);
    }
    // Preferences commits each put.
    ok = ok && prefs.putBytes(kKeyConfig, s_buf, len) == len;
    prefs.end();
    return ok;
}

bool erase() {
    Preferences prefs;
    bool ok = true;
    if (prefs.begin(kNamespace, false)) {
        ok = prefs.clear();
        prefs.end();
    }
    if (prefs.begin(kGripNamespace, false)) {
        ok = prefs.clear() && ok;
        prefs.end();
    }
    return ok;
}

bool load_grip_calibration(int32_t &min_abs, int32_t &span) {
    Preferences prefs;
    if (!prefs.begin(kGripNamespace, true)) return false;
    bool have = prefs.isKey("span");
    if (have) {
        span = prefs.getInt("span", 0);
        min_abs = prefs.getInt("min", 0);
    }
    prefs.end();
    return have && span > 0;
}

}  // namespace config_store
