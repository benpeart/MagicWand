#pragma once

// =========================================================================
// Wi-Fi policy: the decisions behind the wand's connection supervisor
//
// What: pure functions that decide how to react to a disconnect, which access
// point to try next, how long to back off, how far to escalate repairs, when to
// open the setup portal and when to roam.
// Why separate: every decision that makes the connection reliable lives here,
// free of ESP-IDF calls, so it can be unit-tested on a PC
// (test/test_wifi_policy_host.c). wifi_supervisor.cpp only executes them.
// See docs/wifi_design.md for the design these implement.
// =========================================================================

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// -------------------------------------------------------------------------
// Disconnect reasons
// -------------------------------------------------------------------------
// ESP-IDF disconnect reason codes used by the policy, mirrored here so this
// file builds without ESP-IDF; wifi_supervisor.cpp static_asserts they match.
enum
{
    WP_R_AUTH_EXPIRE              = 2,
    WP_R_AUTH_LEAVE               = 3,
    WP_R_INACTIVITY               = 4,
    WP_R_ASSOC_TOOMANY            = 5,
    WP_R_ASSOC_LEAVE              = 8,
    WP_R_PWRCAP_BAD               = 10,
    WP_R_SUPCHAN_BAD              = 11,
    WP_R_BSS_TRANSITION_DISASSOC  = 12,
    WP_R_MIC_FAILURE              = 14,
    WP_R_4WAY_HANDSHAKE_TIMEOUT   = 15,
    WP_R_802_1X_AUTH_FAILED       = 23,
    WP_R_BEACON_TIMEOUT           = 200,
    WP_R_NO_AP_FOUND              = 201,
    WP_R_AUTH_FAIL                = 202,
    WP_R_ASSOC_FAIL               = 203,
    WP_R_HANDSHAKE_TIMEOUT        = 204,
    WP_R_CONNECTION_FAIL          = 205,
    WP_R_AP_TSF_RESET             = 206,
    WP_R_ROAMING                  = 207,
    WP_R_ASSOC_COMEBACK_TOO_LONG  = 208,
    WP_R_SA_QUERY_TIMEOUT         = 209,
    WP_R_NO_AP_COMPATIBLE_SEC     = 210,
    WP_R_NO_AP_AUTHMODE_THRESHOLD = 211,
    WP_R_NO_AP_RSSI_THRESHOLD     = 212,

    // Failures the supervisor detects itself (outside the IEEE/ESP range)
    WP_R_NO_IP                    = 1001, // Associated but DHCP never completed
    WP_R_CONNECT_TIMEOUT          = 1002, // Driver never reported success or failure
    WP_R_LOST_IP                  = 1003, // IP lease lost while online
};

// What a disconnect means for recovery.
typedef enum
{
    WP_CLASS_LINK_LOST = 0, // Radio link dropped; the AP is probably still there
    WP_CLASS_AP_MISSING,    // The targeted AP could not be found
    WP_CLASS_AP_REFUSED,    // The AP is there but would not take us right now
    WP_CLASS_CREDENTIALS,   // Looks like a wrong password
    WP_CLASS_SELF,          // We caused it (sleep, roam, repair); not a failure
} wp_class_t;

// Classifies a disconnect reason. self_disconnect_pending says whether the
// supervisor itself just asked the driver to disconnect (so a "leaving"
// reason is ours, not the AP's).
wp_class_t wp_classify_reason(uint16_t reason, bool self_disconnect_pending);

// Short human-readable name for a reason code (for logs and HA diagnostics).
const char *wp_reason_str(uint16_t reason);

// -------------------------------------------------------------------------
// Known access points for the configured SSID
// -------------------------------------------------------------------------
#define WP_MAX_APS            8
#define WP_TABLE_MAGIC        0x57415031u // "WAP1"
#define WP_BENCH_SECONDS      300         // Skip a failing AP for 5 minutes

typedef struct
{
    uint8_t bssid[6];
    uint8_t channel;
    int8_t rssi;              // Last observed signal (dBm)
    uint16_t ok_count;        // Successful connections (saturating)
    uint16_t fail_count;      // Failed attempts (saturating)
    uint32_t last_seen_s;     // Time base: seconds, monotonic across deep sleep
    uint32_t benched_until_s; // Skip until this time (0 = not benched)
} wp_ap_t;

typedef struct
{
    uint32_t magic;       // WP_TABLE_MAGIC when valid
    uint32_t net_hash;    // Hash of SSID + password the table belongs to
    uint8_t count;
    int8_t last_idx;      // AP we were last online with (-1 = none)
    uint8_t reserved[2];
    wp_ap_t ap[WP_MAX_APS];
} wp_ap_table_t;

// FNV-1a hash of the network identity, so a table is discarded when the
// credentials change.
uint32_t wp_net_hash(const char *ssid, const char *password);

void wp_table_reset(wp_ap_table_t *t, uint32_t net_hash);
bool wp_table_valid(const wp_ap_table_t *t, uint32_t net_hash);

// A table restored from flash after a cold boot carries timestamps from a
// different time base; clear them so benches and ages don't misfire.
void wp_table_forget_times(wp_ap_table_t *t);

int wp_table_find(const wp_ap_table_t *t, const uint8_t bssid[6]);

// Records an AP seen in a scan or connected to. Returns its index. *structural
// is set when the table changed in a way worth persisting (new AP, new channel).
int wp_table_upsert(wp_ap_table_t *t, const uint8_t bssid[6], uint8_t channel,
                    int8_t rssi, uint32_t now_s, bool *structural);

// Records the outcome of a connection attempt to entry idx.
void wp_table_note_result(wp_ap_table_t *t, int idx, bool ok);

// Benches entry idx (skipped by the pickers) until now_s + seconds.
void wp_table_bench(wp_ap_table_t *t, int idx, uint32_t now_s, uint32_t seconds);

// Best non-benched AP by signal, history and reliability, optionally
// excluding one BSSID (the current AP when roaming). -1 if none.
int wp_table_pick(const wp_ap_table_t *t, uint32_t now_s, const uint8_t *exclude_bssid);

// AP to try first without scanning: the last one we were online with if it is
// not benched, otherwise the best pick. -1 if the table is empty.
int wp_table_fast_target(const wp_ap_table_t *t, uint32_t now_s);

// Bitmask of the 2.4 GHz channels the known APs use (bit n = channel n), for
// targeted scans that skip empty channels.
uint16_t wp_table_channel_bits(const wp_ap_table_t *t);

// -------------------------------------------------------------------------
// Backoff and repair ladder
// -------------------------------------------------------------------------
typedef enum
{
    WP_RUNG_RETRY = 0,      // Same AP again
    WP_RUNG_TARGETED_SCAN,  // Scan known channels, best non-benched AP
    WP_RUNG_FULL_SCAN,      // Scan every channel, cache ignored
    WP_RUNG_WIFI_RESTART,   // esp_wifi_stop()/start()
    WP_RUNG_DRIVER_REINIT,  // esp_wifi_deinit()/init()
    WP_RUNG_REBOOT,         // Last resort, only when idle and not done recently
    WP_RUNG_COUNT
} wp_rung_t;

const char *wp_rung_str(wp_rung_t rung);

// Delay before the next attempt after `failures` consecutive failed cycles:
// 0 for the first, then 0.5 s doubling to max_ms, with +/-20 % jitter so
// several devices don't retry in lockstep after a router reboot.
// rnd is any random 32-bit value.
uint32_t wp_backoff_ms(uint32_t failures, uint32_t max_ms, uint32_t rnd);

// Next repair rung after a failed cycle at `cur`. Escalates one rung at a time,
// but never past a full scan when the SSID is simply not on the air (restarting
// the driver can't fix a powered-off router), never past the current rung for a
// credential problem (the portal handles that), and only reboots when permitted.
wp_rung_t wp_ladder_next(wp_rung_t cur, wp_class_t last_failure, bool ssid_visible,
                         bool reboot_permitted, wp_rung_t max_rung);

// First rung to use when an online connection drops: a lost link is worth one
// immediate retry of the same AP; anything else goes straight to a scan.
wp_rung_t wp_first_rung_after_drop(wp_class_t cls);

// -------------------------------------------------------------------------
// Credential failure tracking
// -------------------------------------------------------------------------
// A single handshake timeout can be bad radio; the same failure on two
// different APs, or three times on one, means the password is wrong.
typedef struct
{
    uint8_t count;
    uint8_t distinct;
    uint8_t last_bssid[6];
} wp_cred_t;

void wp_cred_reset(wp_cred_t *c);
// Records a credential-class failure; returns true when credentials are now
// considered bad.
bool wp_cred_record(wp_cred_t *c, const uint8_t bssid[6]);

// -------------------------------------------------------------------------
// Setup portal
// -------------------------------------------------------------------------
typedef struct
{
    bool has_creds;               // An SSID is saved
    bool creds_bad;               // wp_cred_record() said so
    bool user_requested;          // HA button / explicit request
    bool connected_since_pickup;  // Got an IP since the wand was last picked up
    bool shown_since_pickup;      // Portal already opened (and closed) this pickup
    bool failed_full_scan;        // An attempt at rung >= FULL_SCAN just failed
} wp_portal_in_t;

// Whether to open the portal now. Pickups (not timers) re-arm it, so it
// appears when someone is holding the wand and never drains a wand on a table.
bool wp_should_open_portal(const wp_portal_in_t *in);

// -------------------------------------------------------------------------
// Roaming
// -------------------------------------------------------------------------
// Roam only to a clearly better AP, so the wand doesn't flap between two APs
// of similar strength.
bool wp_should_roam(int8_t current_rssi, int8_t candidate_rssi, uint8_t hysteresis_db);

// Roams are rate-limited; a scan interrupts traffic and a roam costs a reconnect.
bool wp_roam_allowed(uint32_t now_s, uint32_t last_roam_s, uint32_t min_interval_s);

// RSSI-low threshold after a roam search found nothing better: lowered by 5 dB
// (not below -90) so the same weak-but-best link doesn't re-trigger a scan
// every few seconds. The configured threshold is restored on the next (re)connect.
int8_t wp_threshold_after_failed_search(int8_t current_threshold);

// -------------------------------------------------------------------------
// Web server on the home network (settings page + firmware upload)
// -------------------------------------------------------------------------
// The server runs for the setup portal, and also on the home network while
// on USB power and online with "Web access on USB power" on. Never on battery
// alone: waiting for a browser would keep the wand awake.
bool wp_web_on_lan(bool web_on_usb, bool usb_power, bool online);

// Deep sleep is held off while web access could be wanted (on USB power with
// the setting on), so the page and uploads can reach the wand. Online or not:
// it may be reconnecting.
bool wp_web_keeps_awake(bool web_on_usb, bool usb_power);

#ifdef __cplusplus
}
#endif
