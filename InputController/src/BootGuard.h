#pragma once

// Safe-mode boot counter (Plan 30 §6.2).
//
// A config that crashes the firmware (a sensor driver that hangs, a pin that
// browns the board out, ...) must not lock the user out of a controller whose
// BOOT button is sealed inside a grip. The counter lives in RTC_NOINIT memory:
// it survives panics, watchdog and brownout resets, costs no flash wear, and
// is garbage after a real power cycle (caught by a magic word).
//
//   begin()  early in setup(): counts this boot, returns the count.
//   clear()  after kStableMs of running, and right before every deliberate
//            restart (reboot command, identity change, bootloader entry), so
//            only boots that died young add up.

#include <stdint.h>

namespace boot_guard {

// Boots that end before kStableMs, in a row, before the next one is safe mode:
// 3 crashed boots -> the 4th starts without the stored config.
static constexpr uint32_t kMaxCrashedBoots = 3;
static constexpr uint32_t kStableMs = 10000;

uint32_t begin();
void clear();

// begin()'s count says the previous kMaxCrashedBoots boots all died young.
inline bool is_boot_loop(uint32_t count) { return count > kMaxCrashedBoots; }

}  // namespace boot_guard
