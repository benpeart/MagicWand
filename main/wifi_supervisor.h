#pragma once

// =========================================================================
// Wi-Fi connection supervisor (internal to the Wi-Fi manager)
//
// What: owns the ESP32-S3 station. Connects fast on pickup, keeps the
// connection healthy, roams to stronger APs, detects every failure mode and
// repairs it with an escalating ladder, and decides when the setup portal opens.
// Why a dedicated task: every Wi-Fi/IP event and timer is funneled through one
// queue into one task, so connection state is never touched concurrently, and
// the task blocks while things are healthy (no polling, no wakeups).
// Decisions come from wifi_policy.c; this file only executes them.
// Only wifi_mgr.cpp should include this header. See docs/wifi_design.md.
// =========================================================================

#include <stdbool.h>
#include "esp_err.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "wifi_mgr.h"

#ifdef __cplusplus
extern "C" {
#endif

// Portal services the supervisor switches on/off (implemented in wifi_mgr.cpp):
// the HTTP setup page and captive DNS. The supervisor handles the radio side.
typedef struct
{
    void (*start_services)(void);
    void (*stop_services)(void);
} wifi_supervisor_portal_ops_t;

// Starts the supervisor. ssid == NULL/"" means no credentials are saved (the
// portal opens right away). force_portal opens the portal even with credentials.
esp_err_t wifi_supervisor_start(const char *ssid, const char *password, bool force_portal,
                                esp_netif_t *sta_netif, esp_netif_t *ap_netif,
                                const wifi_supervisor_portal_ops_t *portal_ops);

bool wifi_supervisor_wait_connected(TickType_t timeout_ticks);
bool wifi_supervisor_is_connected(void);
bool wifi_supervisor_is_portal_active(void);
int wifi_supervisor_get_rssi(void);

void wifi_supervisor_notify_pickup(void);
void wifi_supervisor_set_app_busy(bool busy);
void wifi_supervisor_request_portal(void);

// The setup page saw a request: keeps the portal from timing out mid-setup.
void wifi_supervisor_portal_activity(void);

// Credentials changed: drop the cached APs of the old network.
void wifi_supervisor_forget_aps(void);

// Saves state and stops Wi-Fi before deep sleep (blocks up to ~1 s).
void wifi_supervisor_stop_for_sleep(void);

void wifi_supervisor_get_stats(wifi_mgr_stats_t *out);
void wifi_supervisor_set_change_callback(void (*cb)(void));

#ifdef __cplusplus
}
#endif
