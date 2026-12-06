#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// Wi-Fi Manager: the rest of the firmware's single entry point to networking
// (used by ha_task, wifi_capture_task and gesture_task)
//
// What it owns:
//   - The setup portal: a WPA2 SoftAP "MagicWand-Setup-XXXX" with captive DNS
//     and a web page at http://192.168.4.1/ where every wand setting (Wi-Fi,
//     Home Assistant/MQTT, portal, tuning) can be changed. The settings
//     themselves are stored and validated by wand_settings.
//   - The optional static IPv4 + DNS.
// What it delegates: the station connection itself (connect, roam, detect and
// repair failures, decide when the portal opens) to wifi_supervisor.
//
// Design and rationale: docs/wifi_design.md.
// =========================================================================

// Connection health snapshot, published to Home Assistant as diagnostics.
typedef struct
{
    const char *state;           // Supervisor state: "online", "backoff", "scanning", ...
    bool connected;              // Has an IPv4 address
    bool portal_active;
    int8_t rssi;                 // dBm, 0 when not connected
    uint8_t channel;
    uint8_t bssid[6];            // Current AP
    char ip[16];
    uint32_t connect_ms_last;    // Time from the start of the last connection effort to IP
    uint32_t reconnects;         // Online connections lost since boot
    uint32_t roams;              // AP changes while online since boot
    uint32_t repairs[6];         // Attempts per repair rung since boot (wifi_policy.h wp_rung_t)
    uint16_t last_disc_reason;   // ESP-IDF / wifi_policy reason code
    const char *last_disc_reason_str;
    bool rebooted_for_repair;    // This boot was the supervisor's last-resort reboot
    uint32_t change_counter;     // Increments on notable events (roam, repair, portal, ...)
} wifi_mgr_stats_t;

// Initializes netif, the default event loop and the Wi-Fi driver, then starts
// the connection supervisor (or the setup portal when no SSID is saved or
// force_portal is true). Non-blocking. Requires NVS (wand_stats_init()).
// Also counts as the first pickup of this boot.
esp_err_t wifi_mgr_init(bool force_portal);

// Blocks until the station has an IPv4 address or timeout_ticks expires.
bool wifi_mgr_wait_connected(TickType_t timeout_ticks);

// Non-blocking connection state check.
bool wifi_mgr_is_connected(void);

// True while the setup portal is open (gesture_task defers deep sleep).
bool wifi_mgr_is_portal_active(void);

// Current AP RSSI in dBm, or 0 if disconnected.
int wifi_mgr_get_rssi(void);

// Saves the known-AP cache and shuts Wi-Fi down cleanly (closing the portal)
// before ESP32-S3 deep sleep. Blocks for at most ~1 s.
void wifi_mgr_prepare_deep_sleep(void);

// gesture_task: the wand was just picked up (left ON_TABLE). Pickups are what
// re-open the setup portal when it is needed and cut a long backoff short.
void wifi_mgr_notify_pickup(void);

// gesture_task: a spell is being cast/captured or the IMU is calibrating.
// Defers roaming scans (which briefly interrupt traffic) and the reboot repair.
void wifi_mgr_set_app_busy(bool busy);
// Last value given to wifi_mgr_set_app_busy(): true while a spell is being
// drawn. A firmware update waits for false before restarting.
bool wifi_mgr_is_app_busy(void);

// True while the wand should stay awake so its web pages can be reached: on USB
// power with "Web access on USB power" on. gesture_task skips deep sleep then.
bool wifi_mgr_web_keeps_awake(void);

// Opens the setup portal now (Home Assistant "Start Wi-Fi setup" button),
// keeping the current connection up while it is open.
void wifi_mgr_request_portal(void);

// Snapshot of connection health for diagnostics.
void wifi_mgr_get_stats(wifi_mgr_stats_t *out);

// Called (from the supervisor task) after notable connection events so a
// consumer such as ha_task can publish fresh diagnostics. Keep it short.
void wifi_mgr_set_change_callback(void (*cb)(void));

#ifdef __cplusplus
}
#endif
