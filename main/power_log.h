#pragma once

// =========================================================================
// Power log: battery charge over time, for working out the current drawn in
// each state without a meter
//
// What: records the charge (MAX17048 SOC at its full 1/256 % resolution) and
// cell voltage at every wake, every deep sleep and every hourly battery check
// that goes straight back to sleep. Each sleep record also says how the awake
// time was spent (on the table, in hand, armed, casting, Wi-Fi connected,
// streaming readings). The last POWER_LOG_CAPACITY records sit in RTC memory, so they survive deep
// sleep and restarts (not power loss), and each boot sends them all to
// wand/<id>/power (retained). tools/power_log.py collects them into a CSV and
// works out the drain in %/h and mA for deep sleep and each awake state.
// Why: the battery wires can't take a meter in series, and the fuel gauge is
// the only current measurement on the board. Its charge drops too slowly to
// read while awake for a minute, but over days of normal use the changes
// across many sleeps and wakes add up to a usable figure.
// =========================================================================

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define POWER_LOG_CAPACITY 48

// Where awake time goes (gesture_task calls power_log_account()).
typedef enum
{
    PL_TABLE, // On the table, awake (counting down to sleep)
    PL_HAND,  // In hand, not armed yet (settling)
    PL_ARMED, // Armed, waiting for a spell
    PL_CAST,  // Drawing a spell
    PL_STATE_COUNT
} power_log_state_t;

// The kind of deep sleep a record starts.
typedef enum
{
    PL_SLEEP_MOTION,   // Wake-on-motion deep sleep
    PL_SLEEP_SHUTDOWN, // Low-battery shutdown
    PL_SLEEP_TEST,     // Sleep test (boot_profile.h)
} power_log_sleep_t;

// First in app_main, after boot_profile_early(): keeps the log if it survived
// (deep sleep or a restart) and starts a new one otherwise.
void power_log_init(void);

// Normal boot, once the fuel gauge is up: records the wake.
void power_log_wake(void);

// A battery-check timer wake that goes straight back to sleep (battery_guard).
void power_log_check(bool shutdown);

// gesture_task, on every IMU report: adds the time since the last call to
// "state", to the Wi-Fi total if connected, and to the streaming total while
// readings are streamed to the PC or the data-collection server (raw_stream.h).
// Streaming keeps Wi-Fi busy, so tools/power_log.py keeps those wakes apart.
void power_log_account(power_log_state_t state, bool wifi_connected, bool streaming);

// Immediately before esp_deep_sleep_start(): records the sleep and how the
// awake time was spent.
void power_log_sleep(power_log_sleep_t kind);

// True once after each new record: ha_task then publishes the log.
bool power_log_changed(void);

// Writes the whole log as JSON into buf. Returns the length, 0 if it did not fit.
size_t power_log_json(char *buf, size_t len);

#ifdef __cplusplus
}
#endif
