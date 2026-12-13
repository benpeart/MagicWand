#pragma once

// =========================================================================
// Boot profile: how long each step of a boot or wake takes
//
// What: records when each milestone of a boot is reached (app start, IMU up,
// first report, armable, Wi-Fi, MQTT) and sends one JSON record per boot to
// wand/<id>/boot_profile (retained; Home Assistant has no entity for it).
// Why: boot/wake time decides how soon a picked-up wand can take a spell, and
// it can't be read from the USB log: the USB console drops in deep sleep and
// reconnects only about a second after a wake, and printing slows the boot.
//
// With CONFIG_WAND_SLEEP_TEST, the MQTT command "sleep_test <s> [quiet] [motion]"
// puts the wand into its normal wake-on-motion deep sleep with a timer wake
// after <s> seconds, even on USB power, so wake times can be measured over and
// over without anyone moving the wand. "quiet" keeps logging off for the boot
// that follows, as on battery. A test sleep wakes on the timer only, unless
// "motion": then motion can wake it too, so false wakes show up as early ones.
// See docs/build_and_test.md (Measuring Wake Time).
// =========================================================================

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BP_APP_MAIN,       // app_main() entered
    BP_IMU_INIT_START, // bno08x_init() called
    BP_IMU_INIT_DONE,  // bno08x_init() returned: hub reset and answering
    BP_REPORTS_ON,     // sensor reports enabled
    BP_FIRST_REPORT,   // first game rotation vector delivered to gesture_task
    BP_QUAT_VALID,     // first valid quaternion
    BP_ARMABLE,        // every arming condition met except being held (settle time included)
    BP_OFF_TABLE,      // the BNO085 first classed the wand as not on the table (in hand)
    BP_AIMED,          // first reading off the table and pointing forward (ready pitch band)
    BP_ARMED,          // Settled -> IDLE (armed): needs the wand in hand
    BP_WIFI_UP,        // Wi-Fi has an IP address
    BP_MQTT_UP,        // MQTT connected
    BP_COUNT
} bp_mark_t;

// First thing in app_main(): reads why and after how long sleep the chip woke.
void boot_profile_early(void);

// Records the first time a milestone is reached in this boot (later calls are ignored).
void boot_profile_mark(bp_mark_t mark);

// Just before esp_deep_sleep_start(): remembers when the wand went to sleep, and
// for a sleep test the timer (seconds, 0 = none) and whether the next boot is quiet.
void boot_profile_before_sleep(uint32_t test_timer_s, bool quiet);

// This boot is the timer wake of a sleep test (battery_guard must not treat it as
// a battery check). Valid after boot_profile_early().
bool boot_profile_is_test_wake(void);

// This boot should log nothing even on USB power (a "quiet" sleep test).
bool boot_profile_quiet(void);

// Why this boot happened: "motion", "battery_check", "sleep_test", "other_wake",
// "power_on", "restart", "usb_reset" or "reset". Valid after boot_profile_early().
const char *boot_profile_cause(void);

// A battery check (battery_guard) goes back to the same deep sleep: keeps the
// time the sleep began, so the next wake's slept_s covers the whole sleep.
void boot_profile_sleep_again(void);

// Once per boot, when the record is complete (armable and MQTT up, and on a
// motion wake also armed) or 20 s after app start, writes the JSON record into
// buf and returns true.
bool boot_profile_take_report(char *buf, size_t len);

#ifdef __cplusplus
}
#endif
