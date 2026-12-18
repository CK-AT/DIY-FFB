#pragma once
#include <stdint.h>

// Real OTA rollback (Plan 31 phase 0). See OtaRollback.cpp for the IDF
// semantics and why the core's verifyRollbackLater() hook is overridden.
namespace OtaRollback {

// Reads the otadata state once at boot. Call first thing in setup().
void init(void);

// Running image is ESP_OTA_IMG_PENDING_VERIFY and not yet marked valid. Only
// images installed by OTA are ever in this state; USB/serial-flashed ones are
// UNDEFINED (or VALID) and never take part in the self-test.
bool pending_verify(void);

// The most recent OTA install on this device was rejected by the bootloader
// (its slot is ABORTED/INVALID) and the previous image is running. Persistent:
// derived from otadata, so it survives power cycles and stays set until the
// next OTA install overwrites that otadata entry.
bool rolled_back(void);

// Label of the rejected slot ("app0"/"app1"), "" if none.
const char *rejected_label(void);

// State of the running slot at boot ("PENDING_VERIFY", "VALID", ...).
const char *boot_state_name(void);

// Self-test outcome for the boot line / logs:
// "n/a" (not an OTA'd image), "pending", "valid", "valid_fallback", "mark_failed".
const char *self_test_outcome(void);

// Marks the running image valid (esp_ota_mark_app_valid_cancel_rollback).
// fallback: true when confirmed by the 120 s bench fallback. Returns true on success.
bool mark_valid(bool fallback);

}  // namespace OtaRollback
