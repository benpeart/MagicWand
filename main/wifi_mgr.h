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
// Unified Wi-Fi Manager + Automatic SoftAP Captive Portal Web UI
// (Shared by both ha_task and wifi_capture_task)
// =========================================================================
// Features:
//  - Safe NVS initialization (erase-and-retry on full/version mismatch).
//  - Zero hardcoded Wi-Fi credentials required: stores SSID/password, MQTT
//    broker URI/credentials, capture server, and optional static IP in NVS.
//  - Automatically starts a SoftAP ("MagicWand-Setup", 192.168.4.1) with a
//    captive-portal DNS redirect and embedded HTTP Web UI allowing live Wi-Fi
//    SSID scanning, selection, and configuration whenever:
//      1. No Wi-Fi SSID is configured in NVS, OR
//      2. force_portal == true, OR
//      3. Initial STA connection fails after repeated retries.
//  - RTC-cached BSSID/channel WIFI_FAST_SCAN + optional static IP for
//    sub-500 ms reconnect after ESP32-S3 deep sleep.
//  - Modem sleep enabled (WIFI_PS_MIN_MODEM) for low awake power consumption.

// Initializes NVS, netif, default event loop, and Wi-Fi STA (or SoftAP Web UI
// if unconfigured / force_portal == true). Non-blocking after start.
esp_err_t wifi_mgr_init(bool force_portal);

// Blocks until Wi-Fi acquires an IPv4 address or timeout_ticks expires.
bool wifi_mgr_wait_connected(TickType_t timeout_ticks);

// Non-blocking connection state check.
bool wifi_mgr_is_connected(void);

// Returns true while the SoftAP provisioning Web UI is active (prevents deep sleep).
bool wifi_mgr_is_portal_active(void);

// Returns current AP RSSI in dBm, or 0 if disconnected.
int wifi_mgr_get_rssi(void);

// Cleanly caches current AP channel/BSSID to RTC memory and shuts down Wi-Fi
// (and portal if running) prior to ESP32-S3 deep sleep.
void wifi_mgr_prepare_deep_sleep(void);

// Retrieves MQTT broker URI from NVS (falls back to optional wifi_info.h / default).
void wifi_mgr_get_mqtt_uri(char *buf, size_t buf_len);

// Retrieves optional MQTT username and password from NVS (empty string if unset).
void wifi_mgr_get_mqtt_credentials(char *user_buf, size_t user_len,
                                   char *pass_buf, size_t pass_len);

// Retrieves TCP training-capture server host and port from NVS.
void wifi_mgr_get_capture_server(char *host_buf, size_t host_len, uint16_t *port_out);

#ifdef __cplusplus
}
#endif
