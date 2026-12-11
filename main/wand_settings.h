#pragma once

// =========================================================================
// Wand settings: every Wi-Fi, Home Assistant and tuning value the user can change
//
// What: one place that knows each setting, its menuconfig default, its rule
// (settings_rules.h) and its NVS key. Values are loaded once at boot into a
// read-only snapshot; the setup portal is the only writer, and it reboots the
// wand after saving, so no locking is needed.
// Why: a wand must be fully configurable from its own setup page by someone
// without the build environment. menuconfig ("Magic Wand Settings (defaults)")
// only supplies the defaults used when a value was never set on the wand, or
// was cleared in the portal to go back to the default.
// Storage: NVS namespace "wand_cfg". A key that is absent means "use the default".
// See docs/setup_and_configuration.md §2A.
// =========================================================================

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    // Wi-Fi network
    char wifi_ssid[33];          // "" = not configured (the portal opens)
    char wifi_pass[64];          // "" = open network
    char hostname[33];           // Name shown in the router's client list (DHCP)
    // Home Assistant / MQTT
    char device_id[33];          // MQTT topics, client ID, HA unique IDs
    char device_name[33];        // HA device name
    char mqtt_uri[128];
    char mqtt_user[64];
    char mqtt_pass[64];
    // Setup portal
    char portal_pass[64];        // WPA2 password of MagicWand-Setup-XXXX
    int32_t portal_timeout_min;
    // Wi-Fi tuning
    int32_t roam_rssi;           // dBm
    int32_t roam_hyst_db;
    int32_t ip_timeout_s;
    int32_t max_backoff_s;
    bool allow_reboot;
    // Static IPv4 (all empty = DHCP)
    char static_ip[16];
    char static_gw[16];
    char static_nm[16];
    char static_dns[16];         // "" = use the gateway
    // Wand behaviour
    bool cal_prompt;             // Run the guided IMU calibration until one succeeds
    // Training capture server
    char cap_host[64];
    int32_t cap_port;
    // Data-collection server (CONFIG_WAND_COLLECTOR; "" = off). See main/collector_link.h.
    char col_url[128];
    char col_token[81];
    // Web pages (settings + firmware upload) on the home network while on USB
    // power, behind the portal password. See docs/ota_updates.md.
    bool web_on_usb;
} wand_settings_t;

// Loads the snapshot from NVS (after wand_stats_init() has initialized NVS).
// Invalid stored values are replaced by their defaults with a warning.
void wand_settings_load(void);

// The snapshot loaded at boot (loads it on first use).
const wand_settings_t *wand_settings_get(void);

// Setup page support (used by wifi_mgr.cpp).

// JSON for the form: for each field its stored override ("v", "" = default in
// use) and its default ("d"). Secrets are never returned, only whether they are
// set. Returns the length, or 0 if buf is too small.
size_t wand_settings_form_json(char *buf, size_t len);

// Looks up a submitted form field by key; returns false if it was not submitted.
typedef bool (*wand_settings_lookup_t)(const char *key, char *out, size_t out_len, void *ctx);

// Validates a submitted form and, only if every value is acceptable, stores it.
// Empty fields go back to their default, except password fields, where empty
// keeps the saved password (they are never shown). On failure nothing is
// written and err describes the first problem. *network_changed reports a new
// SSID or Wi-Fi password (the known-AP cache must be dropped).
esp_err_t wand_settings_save_form(wand_settings_lookup_t lookup, void *ctx,
                                  char *err, size_t err_len, bool *network_changed);

#ifdef __cplusplus
}
#endif
