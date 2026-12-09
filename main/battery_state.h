#pragma once

// =========================================================================
// Battery state and time to full for Home Assistant
//
// What: turns the raw readings (USB power, state of charge, the MAX17048's
// charge rate) into a state people can read at a glance (Charging, Full, ...)
// and an estimated time until the battery is full.
// Why separate: pure C, no ESP-IDF, so the rules are unit-tested on a PC
// (test/test_battery_state_host.c). ha_task.cpp publishes the results.
// =========================================================================

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BATTERY_STATE_UNKNOWN,      // on USB, but the fuel gauge couldn't be read
    BATTERY_STATE_ON_BATTERY,   // no USB power
    BATTERY_STATE_CHARGING,     // on USB, battery filling
    BATTERY_STATE_FULL,         // on USB, charger finished
    BATTERY_STATE_NOT_CHARGING, // on USB, battery not full and not filling
} battery_state_t;

// usb: USB power present. percent: state of charge 0..100, or < 0 if unknown.
// rate_pct_per_h: MAX17048 charge rate (+ charging, - draining); NAN if unknown.
// usb_secs: seconds since USB power was connected. The gauge's rate takes a few
// minutes to turn positive after plugging in, so the battery counts as charging
// during that time rather than "not charging".
battery_state_t battery_state_classify(bool usb, int percent, float rate_pct_per_h, uint32_t usb_secs);

// Text for Home Assistant: "Charging", "Full", "Not charging", "On battery", "Unknown".
const char *battery_state_name(battery_state_t state);

// Minutes until full while charging: (100 - percent) at the current rate.
// Returns -1 (unknown) when not charging, when the rate is too small or unknown,
// and from 98% up, where the charger slows down and the estimate means little.
int battery_time_to_full_min(battery_state_t state, int percent, float rate_pct_per_h);

// Tuning, exposed for the tests.
#define BATTERY_FULL_PERCENT        99    // on USB at or above this: full
#define BATTERY_DONE_PERCENT        95    // on USB, at or above this and not filling: full
#define BATTERY_MIN_CHARGE_RATE     1.0f  // %/h: below this the battery isn't filling
#define BATTERY_RATE_SETTLE_SECS    300   // after plugging in, charging is assumed this long
#define BATTERY_TTF_MAX_PERCENT     97    // no time-to-full estimate above this
#define BATTERY_TTF_MAX_MIN         1440  // estimates are capped at one day

#ifdef __cplusplus
}
#endif
