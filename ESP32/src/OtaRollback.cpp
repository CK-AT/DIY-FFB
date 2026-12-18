#include "OtaRollback.h"

#include <string.h>

#include "esp_ota_ops.h"
#include "sdkconfig.h"

// ---------------------------------------------------------------------------
// Real OTA rollback (Plan 31 §5, phase 0)
//
// IDF semantics (bootloader + app_update, IDF 5.5 / arduino-esp32 3.3.12, with
// CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y as in the shipped sdkconfig):
//  1. Update.end() -> esp_ota_set_boot_partition() writes a new otadata entry
//     (seq+1) for the new slot in state NEW.
//  2. Next boot: the bootloader first turns every entry still in PENDING_VERIFY
//     into ABORTED, then picks the valid entry with the highest seq. A NEW entry
//     it selects is rewritten to PENDING_VERIFY and booted.
//  3. The app confirms with esp_ota_mark_app_valid_cancel_rollback() (-> VALID).
//     If it does not, the NEXT reset of any kind (panic, task/int WDT,
//     brown-out, power cycle, ESP.restart()) reaches step 2 with the entry
//     still PENDING_VERIFY: it becomes ABORTED and the previous VALID slot
//     boots. There is no retry and no "ABORTED but tried again".
//  So "rollback" is not triggered by a crash as such but by booting while the
//  entry is unconfirmed; a crash merely causes that boot.
//
// Why the core hook is overridden: arduino-esp32's initArduino()
// (cores/esp32/esp32-hal-misc.c) calls the weak verifyRollbackLater(); with the
// default (false) it marks a PENDING_VERIFY image valid before setup() even
// runs, so steps 2-3 could only ever catch a crash in the first milliseconds.
// Returning true leaves the image PENDING_VERIFY and hands the decision to our
// self-test (OtaSelfTest.h, polled from CommManagerTask).
//
// Images flashed over USB/serial (esptool / Plan 29 flasher, which writes a
// fresh otadata) have no otadata entry for the running slot:
// esp_ota_get_state_partition() returns ESP_ERR_NOT_FOUND -> treated as
// UNDEFINED, never pending, never rolled back. Same for VALID images.
// ---------------------------------------------------------------------------

#ifndef CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    #error "OtaRollback needs CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE (core sdkconfig)"
#endif

// C linkage: the weak default lives in a C file (esp32-hal-misc.c).
extern "C" bool verifyRollbackLater() {
    return true;
}

namespace OtaRollback {
namespace {
esp_ota_img_states_t s_boot_state = ESP_OTA_IMG_UNDEFINED;
bool s_pending = false;
bool s_rolled_back = false;
char s_rejected_label[17] = {};
const char *s_outcome = "n/a";

const char *state_name(esp_ota_img_states_t state) {
    switch (state) {
        case ESP_OTA_IMG_NEW: return "NEW";
        case ESP_OTA_IMG_PENDING_VERIFY: return "PENDING_VERIFY";
        case ESP_OTA_IMG_VALID: return "VALID";
        case ESP_OTA_IMG_INVALID: return "INVALID";
        case ESP_OTA_IMG_ABORTED: return "ABORTED";
        default: return "UNDEFINED";
    }
}
}  // namespace

void init(void) {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    if (!running || esp_ota_get_state_partition(running, &state) != ESP_OK) {
        state = ESP_OTA_IMG_UNDEFINED;  // no otadata entry: USB/serial-flashed
    }
    s_boot_state = state;
    s_pending = (state == ESP_OTA_IMG_PENDING_VERIFY);
    s_outcome = s_pending ? "pending" : "n/a";

    // Rollback detection straight from otadata rather than a flag of our own:
    // the bootloader performs the rollback, so only otadata knows for sure, and
    // it also covers rollbacks caused by a plain power cycle (no RTC memory or
    // NVS write happens on that path). esp_ota_get_last_invalid_partition()
    // returns the slot whose entry is ABORTED (bootloader rollback) or INVALID
    // (esp_ota_mark_app_invalid_*). A new OTA install overwrites exactly that
    // entry (esp_ota_set_boot_partition rewrites the non-active otadata sector),
    // which clears the indication.
    const esp_partition_t *rejected = esp_ota_get_last_invalid_partition();
    s_rolled_back = rejected && running && (rejected->address != running->address) && !s_pending;
    if (s_rolled_back) {
        strncpy(s_rejected_label, rejected->label, sizeof(s_rejected_label) - 1);
    }
}

bool pending_verify(void) {
    return s_pending;
}

bool rolled_back(void) {
    return s_rolled_back;
}

const char *rejected_label(void) {
    return s_rejected_label;
}

const char *boot_state_name(void) {
    return state_name(s_boot_state);
}

const char *self_test_outcome(void) {
    return s_outcome;
}

bool mark_valid(bool fallback) {
    if (!s_pending) return false;
    if (esp_ota_mark_app_valid_cancel_rollback() != ESP_OK) {
        // Leave s_pending set: the caller logs once and stops retrying via
        // the outcome below; the image will roll back at the next reset.
        s_outcome = "mark_failed";
        return false;
    }
    s_pending = false;
    s_outcome = fallback ? "valid_fallback" : "valid";
    return true;
}

}  // namespace OtaRollback
