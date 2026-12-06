#pragma once

// =========================================================================
// Logging only while on USB power
//
// What: logging is on while USB power is present (a computer can read the
// console) and off on battery.
// Why: on battery nobody can read the console, yet formatting log lines costs
// CPU time, and ESP-IDF's USB console busy-waits up to 50 ms for a host to
// drain its buffer before it starts dropping output. Plugging in a cable is
// how a wand is diagnosed, so logs come back as soon as USB power does.
// =========================================================================

#ifdef __cplusplus
extern "C" {
#endif

// Turns logging on or off to match USB power. Call at boot (after
// battery_fg_init(), before anything else logs) and then periodically to
// follow plug/unplug; it only acts on a change. Single caller at a time.
void usb_log_update(void);

#ifdef __cplusplus
}
#endif
