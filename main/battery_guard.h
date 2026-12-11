#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// Low-battery shutdown
//
// What: when the charge falls to CONFIG_WAND_BATTERY_SHUTDOWN_PCT (or the cell
// to CONFIG_WAND_BATTERY_SHUTDOWN_MV) on battery, the wand shuts down: the IMU
// sleeps with no wake sensor and only a timer wakes the ESP32-S3, every
// CONFIG_WAND_BATTERY_CHECK_INTERVAL_MIN, to look for USB power. It stays off
// until USB power is connected.
// Why: the wand has no off switch; it is put down anywhere and left in
// wake-on-motion deep sleep, which would otherwise run the cell down until its
// protection circuit cuts out. Wake-on-motion sleep also arms the timer, so a
// wand draining untouched in a drawer is caught too.
// =========================================================================

typedef enum
{
    BATTERY_GUARD_SLEEP_MOTION = 1,   // Wake-on-motion deep sleep (the normal "off")
    BATTERY_GUARD_SLEEP_SHUTDOWN = 2, // Low-battery shutdown: wakes only to check for USB power
} battery_guard_sleep_t;

// Call first in app_main, before any deep-sleep pin hold is released. After a
// battery-check timer wake it decides, without starting anything else, whether
// to go straight back to sleep (it then never returns) or to boot normally.
void battery_guard_early_boot(void);

// True when running on battery and the charge or cell voltage is at or below
// the shutdown level. False on USB power or without a fuel gauge.
bool battery_guard_is_critical(void);

// True when running on battery and the charge is at or below
// CONFIG_WAND_BATTERY_LOW_PCT: time to charge soon (the "not ready" yellow
// light blinks). False on USB power or without a fuel gauge.
bool battery_guard_is_low(void);

// Records which deep sleep is starting and arms the battery-check timer. Call
// immediately before esp_deep_sleep_start().
void battery_guard_arm(battery_guard_sleep_t kind);

#ifdef __cplusplus
}
#endif
