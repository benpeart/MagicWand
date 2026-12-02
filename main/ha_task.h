#pragma once

#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * ha_task_start()
 *
 * Dedicated Home Assistant MQTT integration task running on Core 0.
 *
 * KEY IMPROVEMENTS:
 *   1. Uses shared wifi_mgr (no duplicate Wi-Fi/NVS init; reconnect-safe).
 *   2. Registers MQTT event handler BEFORE calling esp_mqtt_client_start() once.
 *   3. Publishes Home Assistant MQTT Discovery using an `event` entity
 *      (homeassistant/event/magic_wand_001/spell/config) so casting the same
 *      spell back-to-back ALWAYS triggers automations.
 *   4. Re-publishes discovery on every MQTT connect and whenever Home Assistant
 *      broadcasts "online" on `homeassistant/status`.
 *   5. Power-optimized telemetry: publishes battery + RSSI on wake and
 *      piggybacked with spell casts (or every 5 minutes max while continuously
 *      awake) instead of waking the radio every 10 seconds.
 * -------------------------------------------------------------------------- */
void ha_task_start(void);

// Flushes pending MQTT state, publishes a final battery update, and cleanly
// disconnects MQTT before ESP32-S3 deep sleep.
void ha_task_prepare_sleep(TickType_t timeout_ticks);

#ifdef __cplusplus
}
#endif
