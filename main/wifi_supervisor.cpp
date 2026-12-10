// Wi-Fi connection supervisor. See wifi_supervisor.h for what it is responsible
// for and docs/wifi_design.md for the state machine, repair ladder and roaming
// rules. Decisions live in wifi_policy.c; this file turns them into driver calls.
#include "wifi_supervisor.h"
#include "wifi_policy.h"
#include "wand_settings.h"
#include "led_status.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "esp_attr.h"
#include "nvs.h"
#include "lwip/ip4_addr.h"
#include "sdkconfig.h"
#if CONFIG_ESP_WIFI_WNM_SUPPORT
#include "esp_wnm.h"
#include "boot_profile.h"
#endif
#include <string.h>
#include <stdio.h>
#include <time.h>

static const char *TAG = "wifi_sup";

// The policy mirrors these ESP-IDF reason codes so it can be tested on a PC.
static_assert((int)WP_R_ASSOC_LEAVE == (int)WIFI_REASON_ASSOC_LEAVE, "reason mirror");
static_assert((int)WP_R_4WAY_HANDSHAKE_TIMEOUT == (int)WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT, "reason mirror");
static_assert((int)WP_R_BEACON_TIMEOUT == (int)WIFI_REASON_BEACON_TIMEOUT, "reason mirror");
static_assert((int)WP_R_NO_AP_FOUND == (int)WIFI_REASON_NO_AP_FOUND, "reason mirror");
static_assert((int)WP_R_HANDSHAKE_TIMEOUT == (int)WIFI_REASON_HANDSHAKE_TIMEOUT, "reason mirror");
static_assert((int)WP_R_CONNECTION_FAIL == (int)WIFI_REASON_CONNECTION_FAIL, "reason mirror");
static_assert((int)WP_R_ROAMING == (int)WIFI_REASON_ROAMING, "reason mirror");
static_assert((int)WP_R_NO_AP_RSSI_THRESHOLD == (int)WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD, "reason mirror");

// =========================================================================
// Tunables (Kconfig "Magic Wand Wi-Fi" where the user may want to change them)
// =========================================================================
#define WIFI_COUNTRY             "US"   // Channels 1-11: fewer channels to scan
#define CONNECT_TIMEOUT_MS       10000  // Driver must report success/failure by then
#define SCAN_TIMEOUT_MS          5000
// Tunables come from wand_settings (portal-editable, menuconfig defaults).
#define CFG                      (wand_settings_get())
#define IP_TIMEOUT_MS            ((uint32_t)CFG->ip_timeout_s * 1000u)
#define MAX_BACKOFF_MS           ((uint32_t)CFG->max_backoff_s * 1000u)
#define BTM_WAIT_MS              3000   // Give the AP this long to steer us (802.11v)
#define ROAM_MIN_INTERVAL_S      60
#define PORTAL_IDLE_MS           ((uint32_t)CFG->portal_timeout_min * 60u * 1000u)
#define PORTAL_RETRY_MS          60000  // Quiet STA retries while the portal is up
#define REBOOT_MIN_INTERVAL_S    (30 * 60)
#define SETTLE_MS                150    // Minimum gap between attempts: lets the
                                        // driver's events for the last one drain
#define RSSI_UNSEEN              (-127) // Known AP that did not answer the last scan
#define SCAN_MAX_RECORDS         20
#define LISTEN_INTERVAL          3      // Wake every 3rd beacon (pairs with DTIM 3)

#define CONNECTED_BIT            BIT0

#define NVS_NS                   "wand_wifi"
#define NVS_KEY_APS              "aps"

// =========================================================================
// State
// =========================================================================
enum class St : uint8_t
{
    Stopped,     // Deep-sleep shutdown done, or not started
    NoCreds,     // Nothing to connect to; radio only on while the portal is open
    Connecting,  // esp_wifi_connect() issued, waiting for association
    Scanning,    // Our scan in flight, choosing an AP
    WaitIp,      // Associated, waiting for DHCP / static IP
    Online,
    RoamScan,    // Online, scanning for a better AP
    RoamBtm,     // Asked the AP to steer us (802.11v), waiting
    RoamSwitch,  // Leaving the current AP for a better one
    Backoff,     // Waiting before the next repair rung
    Restarting,  // Driver stop/start or deinit/init in progress
};

static const char *st_str(St s)
{
    switch (s)
    {
    case St::Stopped:    return "stopped";
    case St::NoCreds:    return "no_credentials";
    case St::Connecting: return "connecting";
    case St::Scanning:   return "scanning";
    case St::WaitIp:     return "waiting_for_ip";
    case St::Online:     return "online";
    case St::RoamScan:   return "roam_scan";
    case St::RoamBtm:    return "roam_btm";
    case St::RoamSwitch: return "roam_switch";
    case St::Backoff:    return "backoff";
    case St::Restarting: return "restarting";
    }
    return "?";
}

enum class Ev : uint8_t
{
    StaStart, Connected, Disconnected, GotIp, LostIp, ScanDone, RssiLow,
    ApJoin, ApLeave, StateTimer, PortalTimer,
    Pickup, Busy, PortalRequest, PortalActivity, ForgetAps, Stop,
};

struct Msg
{
    Ev ev;
    bool flag;
    int8_t rssi;
    uint8_t channel;
    uint16_t reason;
    uint32_t gen;
    uint8_t bssid[6];
};

struct Tmr
{
    esp_timer_handle_t h;
    volatile uint32_t gen; // Bumped on every arm/cancel so stale expiries are ignored
    Ev ev;
};

// What to do once the driver reports STA_START.
enum class OnStart : uint8_t { Nothing, FastConnect, FullScan };

// Reboot bookkeeping survives esp_restart() (RTC_NOINIT) so the last-resort
// reboot can be rate-limited and reported after the restart.
struct RebootRec
{
    uint32_t magic;
    uint32_t time_s;
    uint32_t blocked;        // Set by a repair reboot, cleared once online again
    uint32_t pending_report; // Report "rebooted_for_repair" once after the restart
};
#define REBOOT_MAGIC 0x52424F54u // "RBOT"
static RTC_NOINIT_ATTR RebootRec s_reboot_rec;

// Known-AP table: RTC copy survives deep sleep (instant fast-connect on wake);
// the NVS copy survives cold boots (resets, updates, battery swaps).
static RTC_DATA_ATTR wp_ap_table_t s_rtc_table;
static wp_ap_table_t s_table;
static bool s_table_dirty = false;
static uint32_t s_net_hash = 0;

static QueueHandle_t s_q = NULL;
static EventGroupHandle_t s_bits = NULL;
static SemaphoreHandle_t s_stop_done = NULL;
static Tmr s_state_tmr = {NULL, 0, Ev::StateTimer};
static Tmr s_portal_tmr = {NULL, 0, Ev::PortalTimer};

static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif = NULL;
static wifi_supervisor_portal_ops_t s_portal_ops = {};

static char s_ssid[33] = {0};
static char s_pass[65] = {0};
static bool s_has_creds = false;

static St s_st = St::Stopped;
static bool s_radio_started = false;
static OnStart s_on_start = OnStart::Nothing;
static bool s_associated = false;
static bool s_self_disc_pending = false;

static wp_rung_t s_rung = WP_RUNG_RETRY;
static wp_rung_t s_next_rung = WP_RUNG_RETRY;
static uint32_t s_failures = 0;
static bool s_ssid_visible = true;
static int s_target_idx = -1;
static wp_cred_t s_cred;
static bool s_creds_bad = false;

static bool s_scan_ours = false;
static bool s_scan_full = false;

static bool s_busy = false;
static bool s_roam_pending = false;
static bool s_roam_in_progress = false;
static int s_roam_cand = -1;
static uint32_t s_last_roam_s = 0;
static int8_t s_rssi_thr = -72; // Set from settings on every connect

static bool s_portal_open = false;
static bool s_portal_user_req = false;
static int s_ap_clients = 0;
static bool s_portal_shown_since_pickup = false;
static bool s_connected_since_pickup = false;

static int64_t s_effort_start_us = -1; // -1: no connection effort in progress

static uint8_t s_cur_bssid[6] = {0};
static uint8_t s_cur_channel = 0;

static portMUX_TYPE s_stats_mux = portMUX_INITIALIZER_UNLOCKED;
static wifi_mgr_stats_t s_stats = {};
static void (*s_change_cb)(void) = NULL;

// =========================================================================
// Small helpers
// =========================================================================
// Seconds on a clock that keeps running through deep sleep and esp_restart()
// (it restarts from 0 only on power-up), for benches and rate limits.
static uint32_t now_s(void)
{
    return (uint32_t)time(NULL);
}

static void post(const Msg &m)
{
    if (s_q && xQueueSend(s_q, &m, 0) != pdTRUE)
        ESP_LOGW(TAG, "Event queue full; dropped event %d", (int)m.ev);
}

static void post_simple(Ev ev, bool flag = false)
{
    Msg m = {};
    m.ev = ev;
    m.flag = flag;
    post(m);
}

static void tmr_cb(void *arg)
{
    Tmr *t = (Tmr *)arg;
    Msg m = {};
    m.ev = t->ev;
    m.gen = t->gen;
    post(m);
}

static void tmr_arm(Tmr &t, uint32_t ms)
{
    esp_timer_stop(t.h);
    t.gen++;
    esp_timer_start_once(t.h, (uint64_t)(ms ? ms : 1) * 1000ULL);
}

static void tmr_cancel(Tmr &t)
{
    esp_timer_stop(t.h);
    t.gen++;
}

static void set_state(St st)
{
    if (s_st != st)
        ESP_LOGD(TAG, "%s -> %s", st_str(s_st), st_str(st));
    s_st = st;
    portENTER_CRITICAL(&s_stats_mux);
    s_stats.state = st_str(st);
    portEXIT_CRITICAL(&s_stats_mux);
}

// Lets ha_task publish fresh diagnostics after anything worth knowing about.
static void notify_change(void)
{
    portENTER_CRITICAL(&s_stats_mux);
    s_stats.change_counter++;
    s_stats.portal_active = s_portal_open;
    portEXIT_CRITICAL(&s_stats_mux);
    if (s_change_cb)
        s_change_cb();
}

static void set_connected(bool on)
{
    if (on)
    {
        xEventGroupSetBits(s_bits, CONNECTED_BIT);
    }
    else
    {
        xEventGroupClearBits(s_bits, CONNECTED_BIT);
        portENTER_CRITICAL(&s_stats_mux);
        s_stats.connected = false;
        s_stats.ip[0] = '\0';
        portEXIT_CRITICAL(&s_stats_mux);
    }
}

static void record_reason(uint16_t reason)
{
    portENTER_CRITICAL(&s_stats_mux);
    s_stats.last_disc_reason = reason;
    s_stats.last_disc_reason_str = wp_reason_str(reason);
    portEXIT_CRITICAL(&s_stats_mux);
}

// Disconnects on purpose. Only an associated station produces a disconnect
// event, so only then do we expect (and later ignore) one.
static void self_disconnect(void)
{
    if (s_associated)
        s_self_disc_pending = true;
    esp_wifi_disconnect();
}

// =========================================================================
// Known-AP table persistence
// =========================================================================
static void table_load(void)
{
    if (wp_table_valid(&s_rtc_table, s_net_hash))
    {
        s_table = s_rtc_table; // Deep-sleep wake: same clock, keep benches and ages
        ESP_LOGI(TAG, "Known APs restored from RTC (%d)", s_table.count);
        return;
    }

    nvs_handle_t h;
    size_t len = sizeof(s_table);
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK)
    {
        esp_err_t err = nvs_get_blob(h, NVS_KEY_APS, &s_table, &len);
        nvs_close(h);
        if (err == ESP_OK && len == sizeof(s_table) && wp_table_valid(&s_table, s_net_hash))
        {
            wp_table_forget_times(&s_table); // Cold boot: the clock restarted
            ESP_LOGI(TAG, "Known APs restored from flash (%d)", s_table.count);
            return;
        }
    }
    wp_table_reset(&s_table, s_net_hash);
}

// RTC copy is free, so it is always current; flash is written only when the set
// of APs or their channels changed, to keep flash wear negligible.
static void table_save(void)
{
    s_rtc_table = s_table;
    if (!s_table_dirty)
        return;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK)
        return;
    esp_err_t err = nvs_set_blob(h, NVS_KEY_APS, &s_table, sizeof(s_table));
    if (err == ESP_OK)
        err = nvs_commit(h);
    nvs_close(h);
    if (err == ESP_OK)
        s_table_dirty = false;
    else
        ESP_LOGW(TAG, "Failed to save known APs: %s", esp_err_to_name(err));
}

static void table_forget(void)
{
    wp_table_reset(&s_table, s_net_hash);
    s_rtc_table.magic = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK)
    {
        nvs_erase_key(h, NVS_KEY_APS);
        nvs_commit(h);
        nvs_close(h);
    }
}

static int table_note_seen(const uint8_t bssid[6], uint8_t channel, int8_t rssi)
{
    bool structural = false;
    int idx = wp_table_upsert(&s_table, bssid, channel, rssi, now_s(), &structural);
    if (structural)
        s_table_dirty = true;
    return idx;
}

// =========================================================================
// Radio control
// =========================================================================
static void build_sta_config(wifi_config_t *c, const uint8_t *bssid, uint8_t channel)
{
    memset(c, 0, sizeof(*c));
    memcpy(c->sta.ssid, s_ssid, strnlen(s_ssid, sizeof(c->sta.ssid)));
    memcpy(c->sta.password, s_pass, strnlen(s_pass, sizeof(c->sta.password)));
    c->sta.scan_method = WIFI_FAST_SCAN;
    c->sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    if (bssid)
    {
        // Target one AP on a known channel: no scan before associating. Applies to
        // this attempt only; the next attempt chooses again.
        // Expected log noise: with BTM enabled, ESP-IDF's supplicant tries to
        // clear this pin as soon as it associates. The driver is still "connecting"
        // then, so it logs "sta is connecting, cannot set config". This is harmless
        // because connect_to() writes a fresh config before every attempt.
        c->sta.bssid_set = true;
        memcpy(c->sta.bssid, bssid, 6);
        c->sta.channel = channel;
    }
    // Never fall back to an open/WEP network that merely copies our SSID.
    c->sta.threshold.authmode = s_pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    c->sta.pmf_cfg.capable = true;
    c->sta.pmf_cfg.required = false;
    c->sta.listen_interval = LISTEN_INTERVAL;
    c->sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
#if CONFIG_ESP_WIFI_11KV_SUPPORT
    c->sta.btm_enabled = 1; // Let the AP steer us (802.11v)
    c->sta.rm_enabled = 1;  // Neighbor reports (802.11k)
#endif
#if CONFIG_ESP_WIFI_11R_SUPPORT
    c->sta.ft_enabled = 1;  // Fast transition when the AP offers it
#endif
}

static void ap_configure(void)
{
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    wifi_config_t ap = {};
    int n = snprintf((char *)ap.ap.ssid, sizeof(ap.ap.ssid), "MagicWand-Setup-%02X%02X", mac[4], mac[5]);
    ap.ap.ssid_len = (uint8_t)n;
    snprintf((char *)ap.ap.password, sizeof(ap.ap.password), "%s", CFG->portal_pass);
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.channel = s_cur_channel ? s_cur_channel : 1;
    ap.ap.max_connection = 4;
    ap.ap.pmf_cfg.required = false;
    esp_err_t err = esp_wifi_set_config(WIFI_IF_AP, &ap);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "SoftAP config failed: %s", esp_err_to_name(err));
    else
        ESP_LOGW(TAG, "Setup portal: join Wi-Fi '%s' and open http://192.168.4.1/", (char *)ap.ap.ssid);
}

static esp_err_t radio_init_driver(void)
{
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK)
        return err;
    // The wand keeps its own settings; stop the driver writing its copy to flash
    // on every connect.
    return esp_wifi_set_storage(WIFI_STORAGE_RAM);
}

static void radio_configure_and_start(void)
{
    ESP_ERROR_CHECK(esp_wifi_set_mode(s_portal_open ? WIFI_MODE_APSTA : WIFI_MODE_STA));
    esp_err_t err = esp_wifi_set_country_code(WIFI_COUNTRY, true);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Country code: %s", esp_err_to_name(err));
    // 20 MHz is more robust at the edge of coverage than 40 MHz.
    err = esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Bandwidth: %s", esp_err_to_name(err));
    if (s_portal_open)
        ap_configure();
    ESP_ERROR_CHECK(esp_wifi_start());
    s_radio_started = true;
    // Modem sleep keeps a connected-idle wand at ~1 mA; a SoftAP must stay awake.
    esp_wifi_set_ps(s_portal_open ? WIFI_PS_NONE : WIFI_PS_MAX_MODEM);
}

static void radio_stop(void)
{
    if (!s_radio_started)
        return;
    self_disconnect();
    esp_wifi_stop();
    s_radio_started = false;
    s_associated = false;
}

// =========================================================================
// Setup portal (radio side; HTTP/DNS live in wifi_mgr.cpp)
// =========================================================================
static void portal_open(bool user_requested)
{
    if (s_portal_open)
        return;
    s_portal_open = true;
    s_portal_user_req = user_requested;
    s_portal_shown_since_pickup = true;
    s_ap_clients = 0;
    ESP_LOGW(TAG, "Opening setup portal (%s)", user_requested ? "requested" : "needed");

    if (s_radio_started)
    {
        esp_wifi_set_mode(WIFI_MODE_APSTA);
        ap_configure();
        esp_wifi_set_ps(WIFI_PS_NONE);
    }
    else if (s_st == St::NoCreds)
    {
        radio_configure_and_start();
    }

    if (s_portal_ops.start_services)
        s_portal_ops.start_services();
    led_status_set_overlay(WAND_LED_PROVISIONING);
    tmr_arm(s_portal_tmr, PORTAL_IDLE_MS);
    notify_change();
}

static void portal_close(const char *why)
{
    if (!s_portal_open)
        return;
    ESP_LOGW(TAG, "Closing setup portal (%s)", why);
    if (s_portal_ops.stop_services)
        s_portal_ops.stop_services();
    tmr_cancel(s_portal_tmr);
    s_portal_open = false;
    s_portal_user_req = false;
    s_ap_clients = 0;
    if (s_radio_started)
    {
        esp_wifi_set_mode(WIFI_MODE_STA);
        esp_wifi_set_ps(WIFI_PS_MAX_MODEM);
    }
    led_status_set_overlay(WAND_LED_OFF);
    notify_change();
}

// =========================================================================
// Connection attempts and the repair ladder
// =========================================================================
static void attempt_failed(uint16_t reason, const uint8_t *bssid);

static void connect_to(int idx)
{
    const wp_ap_t &ap = s_table.ap[idx];
    s_target_idx = idx;
    wifi_config_t c;
    build_sta_config(&c, ap.bssid, ap.channel);
    esp_wifi_set_config(WIFI_IF_STA, &c);
    ESP_LOGI(TAG, "Connecting to " MACSTR " ch %u (%d dBm, rung %s)",
             MAC2STR(ap.bssid), ap.channel, ap.rssi, wp_rung_str(s_rung));
    set_state(St::Connecting);
    tmr_arm(s_state_tmr, CONNECT_TIMEOUT_MS);
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "esp_wifi_connect: %s", esp_err_to_name(err));
        attempt_failed(WP_R_CONNECT_TIMEOUT, ap.bssid);
    }
}

static void start_scan(bool full, bool while_online)
{
    wifi_scan_config_t sc = {};
    sc.ssid = (uint8_t *)s_ssid;       // Only our network: less to process, finds hidden SSIDs
    sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    sc.scan_time.active.min = 30;
    sc.scan_time.active.max = 80;
    if (while_online)
        sc.home_chan_dwell_time = 30; // Return to our AP between channels while roaming
    if (!full)
    {
        uint16_t bits = wp_table_channel_bits(&s_table);
        if (bits == 0)
            full = true;
        else
            sc.channel_bitmap.ghz_2_channels = bits;
    }
    s_scan_full = full;
    s_scan_ours = true;
    esp_err_t err = esp_wifi_scan_start(&sc, false);
    if (err != ESP_OK)
    {
        s_scan_ours = false;
        ESP_LOGW(TAG, "Scan start failed: %s", esp_err_to_name(err));
        if (while_online)
            set_state(St::Online);
        else
            attempt_failed(WP_R_CONNECT_TIMEOUT, NULL);
        return;
    }
    if (!while_online)
        set_state(St::Scanning);
    tmr_arm(s_state_tmr, SCAN_TIMEOUT_MS);
}

static void radio_restart(bool reinit)
{
    ESP_LOGW(TAG, "Repair: %s", reinit ? "re-initializing Wi-Fi driver" : "restarting Wi-Fi");
    set_state(St::Restarting);
    s_scan_ours = false;
    radio_stop();
    if (reinit)
    {
        esp_wifi_deinit();
        esp_err_t err = radio_init_driver();
        if (err != ESP_OK)
            ESP_LOGE(TAG, "Wi-Fi driver re-init failed: %s", esp_err_to_name(err));
    }
    s_on_start = OnStart::FullScan;
    radio_configure_and_start();
    tmr_arm(s_state_tmr, CONNECT_TIMEOUT_MS);
}

static bool reboot_permitted(void)
{
    if (!CFG->allow_reboot)
        return false;
    if (s_busy)
        return false;
    if (s_reboot_rec.magic == REBOOT_MAGIC)
    {
        // Never reboot twice without having been online in between (no boot
        // loops), and at most once per 30 minutes.
        if (s_reboot_rec.blocked)
            return false;
        uint32_t now = now_s();
        if (now >= s_reboot_rec.time_s && (now - s_reboot_rec.time_s) < REBOOT_MIN_INTERVAL_S)
            return false;
    }
    return true;
}

static void do_reboot(void)
{
    ESP_LOGE(TAG, "Repair: all other repairs failed; rebooting");
    s_reboot_rec.magic = REBOOT_MAGIC;
    s_reboot_rec.time_s = now_s();
    s_reboot_rec.blocked = 1;
    s_reboot_rec.pending_report = 1;
    table_save();
    esp_restart();
}

static void run_rung(wp_rung_t rung)
{
    // Someone is using the setup page: a station connect can move the SoftAP's
    // channel and drop their phone, so wait.
    if (s_portal_open && s_ap_clients > 0)
    {
        s_next_rung = rung;
        set_state(St::Backoff);
        tmr_arm(s_state_tmr, PORTAL_RETRY_MS);
        return;
    }

    s_rung = rung;
    portENTER_CRITICAL(&s_stats_mux);
    s_stats.repairs[rung]++;
    portEXIT_CRITICAL(&s_stats_mux);
    if (s_effort_start_us < 0)
        s_effort_start_us = esp_timer_get_time();

    switch (rung)
    {
    case WP_RUNG_RETRY:
    {
        int idx = (s_target_idx >= 0 && s_target_idx < s_table.count)
                      ? s_target_idx
                      : wp_table_fast_target(&s_table, now_s());
        if (idx >= 0)
            connect_to(idx);
        else
            start_scan(false, false); // Nothing cached yet (first boot): scan
        break;
    }
    case WP_RUNG_TARGETED_SCAN:
        start_scan(false, false);
        break;
    case WP_RUNG_FULL_SCAN:
        start_scan(true, false);
        break;
    case WP_RUNG_WIFI_RESTART:
        notify_change();
        radio_restart(false);
        break;
    case WP_RUNG_DRIVER_REINIT:
        notify_change();
        radio_restart(true);
        break;
    case WP_RUNG_REBOOT:
    default:
        do_reboot();
        break;
    }
}

// One connection attempt failed (or an online connection dropped): classify,
// update the AP table, maybe open the portal, then schedule the next rung.
static void attempt_failed(uint16_t reason, const uint8_t *bssid)
{
    static const uint8_t zero[6] = {0};
    wp_class_t cls = wp_classify_reason(reason, false);
    bool was_online = (s_st == St::Online || s_st == St::RoamScan || s_st == St::RoamBtm ||
                       s_st == St::RoamSwitch || s_roam_in_progress);
    s_roam_in_progress = false;
    tmr_cancel(s_state_tmr);
    set_connected(false);
    record_reason(reason);

    if (was_online)
    {
        portENTER_CRITICAL(&s_stats_mux);
        s_stats.reconnects++;
        portEXIT_CRITICAL(&s_stats_mux);
        s_effort_start_us = esp_timer_get_time();
        s_failures = 0;
    }

    int idx = bssid ? wp_table_find(&s_table, bssid) : -1;
    if (idx >= 0)
    {
        wp_table_note_result(&s_table, idx, false);
        if (cls == WP_CLASS_AP_MISSING || cls == WP_CLASS_AP_REFUSED)
            wp_table_bench(&s_table, idx, now_s(), WP_BENCH_SECONDS);
    }

    if (cls == WP_CLASS_CREDENTIALS && wp_cred_record(&s_cred, bssid ? bssid : zero) && !s_creds_bad)
    {
        ESP_LOGE(TAG, "Wi-Fi password appears to be wrong (rejected by %u AP(s))", s_cred.distinct);
        s_creds_bad = true;
    }

    wp_portal_in_t in = {};
    in.has_creds = s_has_creds;
    in.creds_bad = s_creds_bad;
    in.connected_since_pickup = s_connected_since_pickup;
    in.shown_since_pickup = s_portal_shown_since_pickup;
    in.failed_full_scan = !was_online && s_rung >= WP_RUNG_FULL_SCAN;
    if (!s_portal_open && wp_should_open_portal(&in))
        portal_open(false);

    wp_rung_t next;
    if (was_online)
        next = wp_first_rung_after_drop(cls);
    else
        next = wp_ladder_next(s_rung, cls, s_ssid_visible, reboot_permitted(),
                              s_portal_open ? WP_RUNG_FULL_SCAN : WP_RUNG_REBOOT);
    if (next != WP_RUNG_RETRY)
        s_target_idx = -1; // Let the next pick choose freely

    uint32_t delay = wp_backoff_ms(s_failures, MAX_BACKOFF_MS, esp_random());
    s_failures++;
    if (s_portal_open && delay < PORTAL_RETRY_MS)
        delay = PORTAL_RETRY_MS;
    if (delay < SETTLE_MS)
        delay = SETTLE_MS; // "Immediate" retry: still let the last attempt's events drain

    ESP_LOGW(TAG, "Attempt failed (%s) at rung %s; next %s in %lu ms",
             wp_reason_str(reason), wp_rung_str(s_rung), wp_rung_str(next), (unsigned long)delay);
    s_next_rung = next;
    set_state(St::Backoff);
    notify_change();
    tmr_arm(s_state_tmr, delay);
}

// =========================================================================
// Roaming
// =========================================================================
static void start_roam_scan(void)
{
    if (!wp_roam_allowed(now_s(), s_last_roam_s, ROAM_MIN_INTERVAL_S))
    {
        s_rssi_thr = wp_threshold_after_failed_search(s_rssi_thr);
        esp_wifi_set_rssi_threshold(s_rssi_thr);
        return;
    }
    ESP_LOGI(TAG, "Signal weak; looking for a better AP");
    set_state(St::RoamScan);
    start_scan(true, true);
}

static void legacy_switch(int cand)
{
    s_roam_cand = cand;
    s_roam_in_progress = true;
    set_state(St::RoamSwitch);
    tmr_arm(s_state_tmr, CONNECT_TIMEOUT_MS);
    self_disconnect(); // The connect to the candidate follows our own disconnect event
}

static void roam_scan_done(void)
{
    wifi_ap_record_t cur = {};
    if (esp_wifi_sta_get_ap_info(&cur) != ESP_OK)
    {
        set_state(St::Online);
        return;
    }
    int cand = wp_table_pick(&s_table, now_s(), cur.bssid);
    if (cand >= 0 && s_table.ap[cand].rssi != RSSI_UNSEEN &&
        wp_should_roam(cur.rssi, s_table.ap[cand].rssi, (uint8_t)CFG->roam_hyst_db))
    {
        s_last_roam_s = now_s();
        ESP_LOGI(TAG, "Roaming " MACSTR " (%d dBm) -> " MACSTR " (%d dBm)",
                 MAC2STR(cur.bssid), cur.rssi, MAC2STR(s_table.ap[cand].bssid), s_table.ap[cand].rssi);
#if CONFIG_ESP_WIFI_WNM_SUPPORT
        // Prefer asking the AP: it can hand us over with 802.11r and knows its load.
        if (esp_wnm_is_btm_supported_connection() &&
            esp_wnm_send_bss_transition_mgmt_query(REASON_RSSI, NULL, 1) == 0)
        {
            s_roam_cand = cand;
            set_state(St::RoamBtm);
            tmr_arm(s_state_tmr, BTM_WAIT_MS);
            return;
        }
#endif
        legacy_switch(cand);
        return;
    }
    // Nothing clearly better: stay, and stop this weak-but-best link from
    // re-triggering a scan every few seconds.
    s_rssi_thr = wp_threshold_after_failed_search(s_rssi_thr);
    esp_wifi_set_rssi_threshold(s_rssi_thr);
    set_state(St::Online);
}

// =========================================================================
// Event handlers (supervisor task)
// =========================================================================
static void on_scan_done(void)
{
    if (!s_scan_ours)
        return; // The setup page's scan; it reads its own results
    s_scan_ours = false;
    tmr_cancel(s_state_tmr);

    static wifi_ap_record_t recs[SCAN_MAX_RECORDS];
    uint16_t n = SCAN_MAX_RECORDS;
    if (esp_wifi_scan_get_ap_records(&n, recs) != ESP_OK)
        n = 0;

    // Known APs on the scanned channels that didn't answer are gone (or out of
    // range) right now: rank them last so the pick uses what is actually on air.
    uint16_t scanned = s_scan_full ? 0xFFFF : wp_table_channel_bits(&s_table);
    for (int i = 0; i < s_table.count; i++)
    {
        if (scanned & (1u << s_table.ap[i].channel))
            s_table.ap[i].rssi = RSSI_UNSEEN;
    }

    bool found = false;
    for (uint16_t i = 0; i < n; i++)
    {
        if (strncmp((const char *)recs[i].ssid, s_ssid, sizeof(recs[i].ssid)) != 0)
            continue;
        table_note_seen(recs[i].bssid, recs[i].primary, recs[i].rssi);
        found = true;
    }
    if (s_scan_full)
        s_ssid_visible = found; // Only a full scan can say the network is gone
    else if (found)
        s_ssid_visible = true;

    if (s_st == St::RoamScan)
    {
        roam_scan_done();
        return;
    }
    if (s_st != St::Scanning)
        return;

    int idx = wp_table_pick(&s_table, now_s(), NULL);
    if (found && idx >= 0 && s_table.ap[idx].rssi != RSSI_UNSEEN)
        connect_to(idx);
    else
        attempt_failed(WP_R_NO_AP_FOUND, NULL);
}

static void on_connected(const Msg &m)
{
    s_associated = true;
    memcpy(s_cur_bssid, m.bssid, 6);
    s_cur_channel = m.channel;
    if (s_st == St::Online)
    {
        // The supplicant moved us (802.11v/r) without a disconnect in between.
        portENTER_CRITICAL(&s_stats_mux);
        s_stats.roams++;
        memcpy(s_stats.bssid, m.bssid, 6);
        s_stats.channel = m.channel;
        portEXIT_CRITICAL(&s_stats_mux);
        notify_change();
        return;
    }
    if (s_st == St::RoamBtm)
        s_roam_in_progress = true;
    set_state(St::WaitIp);
    tmr_arm(s_state_tmr, IP_TIMEOUT_MS);
}

static void on_got_ip(void)
{
    tmr_cancel(s_state_tmr);
    wifi_ap_record_t ap = {};
    int idx = -1;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
    {
        idx = table_note_seen(ap.bssid, ap.primary, ap.rssi);
        wp_table_note_result(&s_table, idx, true);
        memcpy(s_cur_bssid, ap.bssid, 6);
        s_cur_channel = ap.primary;
    }
    s_target_idx = idx; // A later drop retries this AP first
    table_save();

    esp_netif_ip_info_t ipi = {};
    esp_netif_get_ip_info(s_sta_netif, &ipi);

    uint32_t connect_ms = 0;
    if (s_effort_start_us >= 0)
        connect_ms = (uint32_t)((esp_timer_get_time() - s_effort_start_us) / 1000);
    s_effort_start_us = -1;

    portENTER_CRITICAL(&s_stats_mux);
    if (s_roam_in_progress)
        s_stats.roams++;
    s_stats.connected = true;
    s_stats.connect_ms_last = connect_ms;
    memcpy(s_stats.bssid, s_cur_bssid, 6);
    s_stats.channel = s_cur_channel;
    snprintf(s_stats.ip, sizeof(s_stats.ip), IPSTR, IP2STR(&ipi.ip));
    portEXIT_CRITICAL(&s_stats_mux);

    s_roam_in_progress = false;
    s_failures = 0;
    s_rung = WP_RUNG_RETRY;
    wp_cred_reset(&s_cred);
    s_creds_bad = false;
    s_connected_since_pickup = true;
    if (s_reboot_rec.magic == REBOOT_MAGIC)
        s_reboot_rec.blocked = 0;

    s_rssi_thr = (int8_t)CFG->roam_rssi;
    esp_wifi_set_rssi_threshold(s_rssi_thr);

    set_state(St::Online);
    set_connected(true);
    ESP_LOGI(TAG, "Online: " IPSTR " via " MACSTR " ch %u (%d dBm) in %lu ms",
             IP2STR(&ipi.ip), MAC2STR(s_cur_bssid), s_cur_channel, ap.rssi, (unsigned long)connect_ms);

    if (s_portal_open && !s_portal_user_req)
        portal_close("connected");
    notify_change();
}

static void on_disconnected(const Msg &m)
{
    s_associated = false;
    bool self = s_self_disc_pending;
    s_self_disc_pending = false;
    wp_class_t cls = wp_classify_reason(m.reason, self);

    switch (s_st)
    {
    case St::Stopped:
    case St::NoCreds:
    case St::Restarting:
    case St::Backoff:
    case St::Scanning:
        return; // Expected (our own teardown) or stale

    case St::RoamSwitch:
        if (cls == WP_CLASS_SELF && s_roam_cand >= 0)
        {
            connect_to(s_roam_cand);
            return;
        }
        attempt_failed(m.reason, m.bssid);
        return;

    case St::Online:
    case St::RoamScan:
    case St::RoamBtm:
    case St::WaitIp:
    case St::Connecting:
        if (m.reason == WP_R_ROAMING)
        {
            // The supplicant is moving us; the connect event follows.
            s_roam_in_progress = true;
            set_state(St::Connecting);
            tmr_arm(s_state_tmr, CONNECT_TIMEOUT_MS);
            return;
        }
        if (cls == WP_CLASS_SELF)
            return;
        if (s_st == St::RoamScan)
            esp_wifi_scan_stop();
        set_connected(false);
        attempt_failed(m.reason, m.bssid);
        return;
    }
}

static void on_state_timer(void)
{
    switch (s_st)
    {
    case St::Backoff:
        run_rung(s_next_rung);
        break;
    case St::Connecting:
    case St::RoamSwitch:
    case St::Restarting:
        self_disconnect();
        attempt_failed(WP_R_CONNECT_TIMEOUT, s_target_idx >= 0 ? s_table.ap[s_target_idx].bssid : NULL);
        break;
    case St::WaitIp:
        ESP_LOGW(TAG, "Associated but no IP after %d s", (int)CFG->ip_timeout_s);
        self_disconnect();
        attempt_failed(WP_R_NO_IP, s_cur_bssid);
        break;
    case St::Scanning:
        esp_wifi_scan_stop();
        s_scan_ours = false;
        attempt_failed(WP_R_CONNECT_TIMEOUT, NULL);
        break;
    case St::RoamScan:
        esp_wifi_scan_stop();
        s_scan_ours = false;
        set_state(St::Online);
        break;
    case St::RoamBtm:
        // The AP didn't steer us in time: switch ourselves.
        if (s_roam_cand >= 0)
            legacy_switch(s_roam_cand);
        else
            set_state(St::Online);
        break;
    default:
        break;
    }
}

static void on_portal_timer(void)
{
    if (!s_portal_open)
        return;
    if (s_ap_clients > 0)
    {
        tmr_arm(s_portal_tmr, PORTAL_IDLE_MS); // Someone is mid-setup
        return;
    }
    portal_close("idle timeout");
    if (!s_has_creds)
    {
        radio_stop(); // Nothing to connect to; the next pickup re-opens the portal
        set_state(St::NoCreds);
    }
}

static void on_pickup(void)
{
    s_portal_shown_since_pickup = false;
    s_connected_since_pickup = (s_st == St::Online);
    if (!s_has_creds)
    {
        portal_open(false);
        return;
    }
    if (s_creds_bad && !s_portal_open)
        portal_open(false);
    if (s_st == St::Backoff)
    {
        // Someone is holding the wand: try now instead of finishing a long backoff.
        tmr_cancel(s_state_tmr);
        s_failures = 1;
        s_effort_start_us = esp_timer_get_time();
        run_rung(s_next_rung);
    }
}

static void on_stop(void)
{
    tmr_cancel(s_state_tmr);
    tmr_cancel(s_portal_tmr);
    portal_close("deep sleep");
    if (s_scan_ours)
        esp_wifi_scan_stop();
    s_scan_ours = false;
    table_save();
    radio_stop();
    set_connected(false);
    set_state(St::Stopped);
    xSemaphoreGive(s_stop_done);
}

static void handle(const Msg &m)
{
    if (s_st == St::Stopped && m.ev != Ev::Stop)
        return; // Shut down for deep sleep; ignore stragglers

    switch (m.ev)
    {
    case Ev::StaStart:
    {
        OnStart action = s_on_start;
        s_on_start = OnStart::Nothing;
        if (!s_has_creds)
            break;
        if (action == OnStart::FastConnect)
        {
            if (s_effort_start_us < 0)
                s_effort_start_us = 0; // First connect: measure from boot
            run_rung(WP_RUNG_RETRY);
        }
        else if (action == OnStart::FullScan)
        {
            start_scan(true, false);
        }
        break;
    }
    case Ev::Connected:      on_connected(m); break;
    case Ev::Disconnected:   on_disconnected(m); break;
    case Ev::GotIp:          on_got_ip(); break;
    case Ev::LostIp:
        if (s_st == St::Online || s_st == St::WaitIp)
        {
            self_disconnect();
            attempt_failed(WP_R_LOST_IP, s_cur_bssid);
        }
        break;
    case Ev::ScanDone:       on_scan_done(); break;
    case Ev::RssiLow:
        if (s_st != St::Online)
            break;
        if (s_busy)
            s_roam_pending = true; // Don't interrupt a spell; roam when idle
        else
            start_roam_scan();
        break;
    case Ev::ApJoin:
        s_ap_clients++;
        if (s_portal_open)
            tmr_arm(s_portal_tmr, PORTAL_IDLE_MS);
        break;
    case Ev::ApLeave:
        if (s_ap_clients > 0)
            s_ap_clients--;
        if (s_portal_open)
            tmr_arm(s_portal_tmr, PORTAL_IDLE_MS);
        if (s_ap_clients == 0 && s_st == St::Backoff)
            tmr_arm(s_state_tmr, 5000); // Resume paused retries soon
        break;
    case Ev::StateTimer:
        if (m.gen == s_state_tmr.gen)
            on_state_timer();
        break;
    case Ev::PortalTimer:
        if (m.gen == s_portal_tmr.gen)
            on_portal_timer();
        break;
    case Ev::Pickup:         on_pickup(); break;
    case Ev::Busy:
        s_busy = m.flag;
        if (!s_busy && s_roam_pending)
        {
            s_roam_pending = false;
            if (s_st == St::Online)
                start_roam_scan();
        }
        break;
    case Ev::PortalRequest:  portal_open(true); break;
    case Ev::PortalActivity:
        if (s_portal_open)
            tmr_arm(s_portal_tmr, PORTAL_IDLE_MS);
        break;
    case Ev::ForgetAps:      table_forget(); break;
    case Ev::Stop:
        if (s_st == St::Stopped)
            xSemaphoreGive(s_stop_done);
        else
            on_stop();
        break;
    }
}

static void supervisor_task(void *arg)
{
    (void)arg;
    Msg m;
    for (;;)
    {
        if (xQueueReceive(s_q, &m, portMAX_DELAY) == pdTRUE)
            handle(m);
    }
}

// Runs in the default event loop task: translate driver events into messages
// for the supervisor task and return immediately.
static void on_driver_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    Msg m = {};
    if (base == WIFI_EVENT)
    {
        switch (id)
        {
        case WIFI_EVENT_STA_START:
            m.ev = Ev::StaStart;
            break;
        case WIFI_EVENT_STA_CONNECTED:
        {
            const wifi_event_sta_connected_t *e = (const wifi_event_sta_connected_t *)data;
            m.ev = Ev::Connected;
            memcpy(m.bssid, e->bssid, 6);
            m.channel = e->channel;
            break;
        }
        case WIFI_EVENT_STA_DISCONNECTED:
        {
            const wifi_event_sta_disconnected_t *e = (const wifi_event_sta_disconnected_t *)data;
            m.ev = Ev::Disconnected;
            m.reason = e->reason;
            m.rssi = e->rssi;
            memcpy(m.bssid, e->bssid, 6);
            break;
        }
        case WIFI_EVENT_SCAN_DONE:
            m.ev = Ev::ScanDone;
            break;
        case WIFI_EVENT_STA_BSS_RSSI_LOW:
            m.ev = Ev::RssiLow;
            m.rssi = (int8_t)((const wifi_event_bss_rssi_low_t *)data)->rssi;
            break;
        case WIFI_EVENT_AP_STACONNECTED:
            m.ev = Ev::ApJoin;
            break;
        case WIFI_EVENT_AP_STADISCONNECTED:
            m.ev = Ev::ApLeave;
            break;
        default:
            return;
        }
    }
    else if (base == IP_EVENT)
    {
        if (id == IP_EVENT_STA_GOT_IP)
        {
            boot_profile_mark(BP_WIFI_UP);
            m.ev = Ev::GotIp;
        }
        else if (id == IP_EVENT_STA_LOST_IP)
            m.ev = Ev::LostIp;
        else
            return;
    }
    else
    {
        return;
    }
    post(m);
}

// =========================================================================
// Public API
// =========================================================================
esp_err_t wifi_supervisor_start(const char *ssid, const char *password, bool force_portal,
                                esp_netif_t *sta_netif, esp_netif_t *ap_netif,
                                const wifi_supervisor_portal_ops_t *portal_ops)
{
    s_sta_netif = sta_netif;
    s_ap_netif = ap_netif;
    if (portal_ops)
        s_portal_ops = *portal_ops;
    snprintf(s_ssid, sizeof(s_ssid), "%s", ssid ? ssid : "");
    snprintf(s_pass, sizeof(s_pass), "%s", password ? password : "");
    s_has_creds = s_ssid[0] != '\0';
    s_net_hash = wp_net_hash(s_ssid, s_pass);
    wp_cred_reset(&s_cred);

    // Reboot record: RTC_NOINIT memory is random after power-up.
    if (s_reboot_rec.magic != REBOOT_MAGIC || esp_reset_reason() == ESP_RST_POWERON)
        memset(&s_reboot_rec, 0, sizeof(s_reboot_rec));
    if (s_reboot_rec.magic == REBOOT_MAGIC && s_reboot_rec.pending_report)
    {
        s_stats.rebooted_for_repair = (esp_reset_reason() == ESP_RST_SW);
        s_reboot_rec.pending_report = 0;
    }

    s_stats.state = st_str(St::Stopped);
    s_stats.last_disc_reason_str = wp_reason_str(0);

    if (s_has_creds)
        table_load();
    else
        wp_table_reset(&s_table, s_net_hash);

    s_q = xQueueCreate(24, sizeof(Msg));
    s_bits = xEventGroupCreate();
    s_stop_done = xSemaphoreCreateBinary();
    if (!s_q || !s_bits || !s_stop_done)
        return ESP_ERR_NO_MEM;

    esp_timer_create_args_t ta = {};
    ta.callback = tmr_cb;
    ta.arg = &s_state_tmr;
    ta.name = "wifi_sup_state";
    ESP_ERROR_CHECK(esp_timer_create(&ta, &s_state_tmr.h));
    ta.arg = &s_portal_tmr;
    ta.name = "wifi_sup_portal";
    ESP_ERROR_CHECK(esp_timer_create(&ta, &s_portal_tmr.h));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &on_driver_event, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &on_driver_event, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_LOST_IP, &on_driver_event, NULL, NULL));

    ESP_ERROR_CHECK(radio_init_driver());

    if (xTaskCreatePinnedToCore(supervisor_task, "wifi_sup", 4096, NULL, 4, NULL, 0) != pdPASS)
        return ESP_ERR_NO_MEM;

    // The boot itself is the first pickup.
    s_portal_shown_since_pickup = false;
    s_connected_since_pickup = false;
    if (!s_has_creds)
    {
        ESP_LOGW(TAG, "No Wi-Fi credentials saved");
        set_state(St::NoCreds);
        portal_open(false); // Starts the radio in APSTA mode
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Connecting to '%s' (%d known AP(s))", s_ssid, s_table.count);
    s_on_start = OnStart::FastConnect;
    set_state(St::Backoff); // Placeholder until STA_START arrives
    if (force_portal)
        portal_open(true); // Radio starts below in APSTA mode
    radio_configure_and_start();
    return ESP_OK;
}

bool wifi_supervisor_wait_connected(TickType_t timeout_ticks)
{
    if (!s_bits)
        return false;
    return (xEventGroupWaitBits(s_bits, CONNECTED_BIT, pdFALSE, pdTRUE, timeout_ticks) & CONNECTED_BIT) != 0;
}

bool wifi_supervisor_is_connected(void)
{
    return s_bits && (xEventGroupGetBits(s_bits) & CONNECTED_BIT) != 0;
}

bool wifi_supervisor_is_portal_active(void)
{
    return s_portal_open;
}

int wifi_supervisor_get_rssi(void)
{
    if (!wifi_supervisor_is_connected())
        return 0;
    wifi_ap_record_t info = {};
    return (esp_wifi_sta_get_ap_info(&info) == ESP_OK) ? info.rssi : 0;
}

void wifi_supervisor_notify_pickup(void)          { post_simple(Ev::Pickup); }
void wifi_supervisor_set_app_busy(bool busy)      { post_simple(Ev::Busy, busy); }
void wifi_supervisor_request_portal(void)         { post_simple(Ev::PortalRequest); }
void wifi_supervisor_portal_activity(void)        { post_simple(Ev::PortalActivity); }
void wifi_supervisor_forget_aps(void)             { post_simple(Ev::ForgetAps); }
void wifi_supervisor_set_change_callback(void (*cb)(void)) { s_change_cb = cb; }

void wifi_supervisor_stop_for_sleep(void)
{
    if (!s_q)
        return;
    xSemaphoreTake(s_stop_done, 0); // Clear a stale give
    post_simple(Ev::Stop);
    if (xSemaphoreTake(s_stop_done, pdMS_TO_TICKS(1000)) != pdTRUE)
        ESP_LOGW(TAG, "Wi-Fi stop for sleep timed out");
}

void wifi_supervisor_get_stats(wifi_mgr_stats_t *out)
{
    if (!out)
        return;
    portENTER_CRITICAL(&s_stats_mux);
    *out = s_stats;
    portEXIT_CRITICAL(&s_stats_mux);
    out->portal_active = s_portal_open;
    out->rssi = (int8_t)wifi_supervisor_get_rssi();
    if (!out->state)
        out->state = st_str(St::Stopped);
    if (!out->last_disc_reason_str)
        out->last_disc_reason_str = wp_reason_str(out->last_disc_reason);
}
