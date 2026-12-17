#include "BootGuard.h"

#include "esp_attr.h"
#include "esp_system.h"

namespace boot_guard {

namespace {

constexpr uint32_t kMagic = 0x1C0B007Au;

// Not zeroed by the startup code; survives every reset except loss of power.
RTC_NOINIT_ATTR uint32_t s_magic;
RTC_NOINIT_ATTR uint32_t s_count;

}  // namespace

uint32_t begin() {
    // A power-on boot starts a fresh sequence. The magic check covers the same
    // case when the reset reason is ambiguous (RTC memory is random after power
    // loss).
    if (s_magic != kMagic || esp_reset_reason() == ESP_RST_POWERON) {
        s_magic = kMagic;
        s_count = 0;
    }
    if (s_count < UINT32_MAX) s_count++;
    return s_count;
}

void clear() {
    s_magic = kMagic;
    s_count = 0;
}

}  // namespace boot_guard
