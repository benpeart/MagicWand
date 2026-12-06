#pragma once

#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * ha_task_start()
 *
 * Home Assistant MQTT integration (Core 0, live-inference mode only).
 *
 * What it publishes (topics are per device: wand/<device ID>/..., where the
 * device ID is a wand setting editable in the setup portal):
 *   - spell    : an HA "event" entity, so casting the same spell twice still
 *                triggers automations.
 *   - battery  : retained state-of-charge.
 *   - diag     : one retained JSON document behind ~25 diagnostic entities
 *                (Wi-Fi health, power, IMU, calibration, counters).
 *   - status   : availability ("online" on connect, "offline" via LWT).
 * What it accepts: wand/<id>/cmd "calibrate" / "wifi_setup", from two HA button
 *   entities. A persistent MQTT session delivers a press made while the wand
 *   slept on its next wake.
 * Why it is event-driven: it blocks until a spell, an MQTT/Wi-Fi event or the
 *   5-minute fallback, so it never keeps the CPU out of light sleep.
 * Discovery is retained and re-sent only when its content changes or Home
 *   Assistant restarts. After a device ID change, the old ID's entities are removed. See docs/wifi_design.md section 11.
 * -------------------------------------------------------------------------- */
void ha_task_start(void);

// Flushes pending MQTT state, publishes a final battery update, and cleanly
// disconnects MQTT before ESP32-S3 deep sleep.
void ha_task_prepare_sleep(TickType_t timeout_ticks);

// Something shown in the diagnostics changed (Wi-Fi event, calibration result):
// publishes a fresh diag document soon (bursts are coalesced). Safe from any
// task and before ha_task_start() (then it does nothing).
void ha_task_notify_diag_changed(void);

// True while connected to the MQTT broker. A new firmware counts as healthy
// only once this is true (ota_update.cpp), so a build that can't reach Home
// Assistant is rolled back.
bool ha_task_is_connected(void);

#ifdef __cplusplus
}
#endif
