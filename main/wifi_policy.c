// Wi-Fi policy implementation. See wifi_policy.h for what each decision is for
// and docs/wifi_design.md for the reasoning behind the thresholds.
#include "wifi_policy.h"

#include <string.h>

// =========================================================================
// Disconnect reasons
// =========================================================================
wp_class_t wp_classify_reason(uint16_t reason, bool self_disconnect_pending)
{
    switch (reason)
    {
    // "Station is leaving" codes are ours when we just called disconnect;
    // otherwise the AP is going away (reboot, config change).
    case WP_R_ASSOC_LEAVE:
    case WP_R_AUTH_LEAVE:
        return self_disconnect_pending ? WP_CLASS_SELF : WP_CLASS_LINK_LOST;

    // The supplicant moved us to another AP (802.11v/r); a connect follows.
    case WP_R_ROAMING:
        return WP_CLASS_SELF;

    case WP_R_NO_AP_FOUND:
    case WP_R_NO_AP_COMPATIBLE_SEC:
    case WP_R_NO_AP_AUTHMODE_THRESHOLD:
    case WP_R_NO_AP_RSSI_THRESHOLD:
        return WP_CLASS_AP_MISSING;

    case WP_R_ASSOC_TOOMANY:
    case WP_R_AP_TSF_RESET:
    case WP_R_PWRCAP_BAD:
    case WP_R_SUPCHAN_BAD:
    case WP_R_ASSOC_FAIL:
    case WP_R_ASSOC_COMEBACK_TOO_LONG:
    case WP_R_CONNECTION_FAIL:
        return WP_CLASS_AP_REFUSED;

    // With WPA2-PSK a wrong password shows up as a handshake that never
    // completes (or an explicit auth/MIC failure).
    case WP_R_4WAY_HANDSHAKE_TIMEOUT:
    case WP_R_HANDSHAKE_TIMEOUT:
    case WP_R_AUTH_FAIL:
    case WP_R_MIC_FAILURE:
    case WP_R_802_1X_AUTH_FAILED:
        return WP_CLASS_CREDENTIALS;

    // Beacon timeout, inactivity, expired auth, BSS-transition disassoc, our own
    // timeouts, and anything unknown: treat as a lost link and let the ladder
    // escalate if it keeps happening.
    default:
        return WP_CLASS_LINK_LOST;
    }
}

const char *wp_reason_str(uint16_t reason)
{
    switch (reason)
    {
    case 0:                              return "none";
    case WP_R_AUTH_EXPIRE:               return "auth_expire";
    case WP_R_AUTH_LEAVE:                return "auth_leave";
    case WP_R_INACTIVITY:                return "inactivity";
    case WP_R_ASSOC_TOOMANY:             return "ap_full";
    case WP_R_ASSOC_LEAVE:               return "assoc_leave";
    case WP_R_PWRCAP_BAD:                return "pwrcap_bad";
    case WP_R_SUPCHAN_BAD:               return "supchan_bad";
    case WP_R_BSS_TRANSITION_DISASSOC:   return "bss_transition";
    case WP_R_MIC_FAILURE:               return "mic_failure";
    case WP_R_4WAY_HANDSHAKE_TIMEOUT:    return "4way_handshake_timeout";
    case WP_R_802_1X_AUTH_FAILED:        return "8021x_auth_failed";
    case WP_R_BEACON_TIMEOUT:            return "beacon_timeout";
    case WP_R_NO_AP_FOUND:               return "no_ap_found";
    case WP_R_AUTH_FAIL:                 return "auth_fail";
    case WP_R_ASSOC_FAIL:                return "assoc_fail";
    case WP_R_HANDSHAKE_TIMEOUT:         return "handshake_timeout";
    case WP_R_CONNECTION_FAIL:           return "connection_fail";
    case WP_R_AP_TSF_RESET:              return "ap_tsf_reset";
    case WP_R_ROAMING:                   return "roaming";
    case WP_R_ASSOC_COMEBACK_TOO_LONG:   return "assoc_comeback_too_long";
    case WP_R_SA_QUERY_TIMEOUT:          return "sa_query_timeout";
    case WP_R_NO_AP_COMPATIBLE_SEC:      return "no_ap_compatible_security";
    case WP_R_NO_AP_AUTHMODE_THRESHOLD:  return "no_ap_authmode_threshold";
    case WP_R_NO_AP_RSSI_THRESHOLD:      return "no_ap_rssi_threshold";
    case WP_R_NO_IP:                     return "no_ip";
    case WP_R_CONNECT_TIMEOUT:           return "connect_timeout";
    case WP_R_LOST_IP:                   return "lost_ip";
    default:                             return "other";
    }
}

// =========================================================================
// Known-AP table
// =========================================================================
uint32_t wp_net_hash(const char *ssid, const char *password)
{
    uint32_t h = 2166136261u;
    const char *parts[2] = {ssid ? ssid : "", password ? password : ""};
    for (int p = 0; p < 2; p++)
    {
        for (const char *c = parts[p]; *c; c++)
        {
            h ^= (uint8_t)*c;
            h *= 16777619u;
        }
        h ^= 0xFFu; // Separator so ("ab","c") != ("a","bc")
        h *= 16777619u;
    }
    return h;
}

void wp_table_reset(wp_ap_table_t *t, uint32_t net_hash)
{
    memset(t, 0, sizeof(*t));
    t->magic = WP_TABLE_MAGIC;
    t->net_hash = net_hash;
    t->last_idx = -1;
}

bool wp_table_valid(const wp_ap_table_t *t, uint32_t net_hash)
{
    return t->magic == WP_TABLE_MAGIC && t->net_hash == net_hash && t->count <= WP_MAX_APS &&
           t->last_idx >= -1 && t->last_idx < (int)t->count;
}

void wp_table_forget_times(wp_ap_table_t *t)
{
    for (int i = 0; i < t->count; i++)
    {
        t->ap[i].last_seen_s = 0;
        t->ap[i].benched_until_s = 0;
    }
}

int wp_table_find(const wp_ap_table_t *t, const uint8_t bssid[6])
{
    for (int i = 0; i < t->count; i++)
    {
        if (memcmp(t->ap[i].bssid, bssid, 6) == 0)
            return i;
    }
    return -1;
}

int wp_table_upsert(wp_ap_table_t *t, const uint8_t bssid[6], uint8_t channel,
                    int8_t rssi, uint32_t now_s, bool *structural)
{
    bool changed = false;
    int idx = wp_table_find(t, bssid);
    if (idx < 0)
    {
        if (t->count < WP_MAX_APS)
        {
            idx = t->count++;
        }
        else
        {
            // Full: replace the entry seen longest ago, but never the AP we are
            // using, so a burst of neighbors can't evict our home AP.
            idx = -1;
            for (int i = 0; i < t->count; i++)
            {
                if (i == t->last_idx)
                    continue;
                if (idx < 0 || t->ap[i].last_seen_s < t->ap[idx].last_seen_s)
                    idx = i;
            }
        }
        memset(&t->ap[idx], 0, sizeof(t->ap[idx]));
        memcpy(t->ap[idx].bssid, bssid, 6);
        changed = true;
    }
    if (t->ap[idx].channel != channel)
        changed = true;
    t->ap[idx].channel = channel;
    t->ap[idx].rssi = rssi;
    t->ap[idx].last_seen_s = now_s;
    if (structural)
        *structural = changed;
    return idx;
}

void wp_table_note_result(wp_ap_table_t *t, int idx, bool ok)
{
    if (idx < 0 || idx >= t->count)
        return;
    if (ok)
    {
        if (t->ap[idx].ok_count < UINT16_MAX)
            t->ap[idx].ok_count++;
        t->ap[idx].fail_count = 0; // Old failures stop mattering once it works
        t->ap[idx].benched_until_s = 0;
        t->last_idx = (int8_t)idx;
    }
    else if (t->ap[idx].fail_count < UINT16_MAX)
    {
        t->ap[idx].fail_count++;
    }
}

void wp_table_bench(wp_ap_table_t *t, int idx, uint32_t now_s, uint32_t seconds)
{
    if (idx >= 0 && idx < t->count)
        t->ap[idx].benched_until_s = now_s + seconds;
}

static bool is_benched(const wp_ap_t *ap, uint32_t now_s)
{
    return ap->benched_until_s != 0 && now_s < ap->benched_until_s;
}

// Signal dominates; a proven AP gets a small bonus and a failing one a penalty,
// so equal-strength APs prefer the one that has actually worked.
static int score(const wp_ap_t *ap)
{
    int ok = ap->ok_count > 5 ? 5 : ap->ok_count;
    int fail = ap->fail_count > 5 ? 5 : ap->fail_count;
    return (int)ap->rssi + ok * 2 - fail * 4;
}

int wp_table_pick(const wp_ap_table_t *t, uint32_t now_s, const uint8_t *exclude_bssid)
{
    int best = -1;
    for (int i = 0; i < t->count; i++)
    {
        const wp_ap_t *ap = &t->ap[i];
        if (is_benched(ap, now_s) || ap->channel == 0)
            continue;
        if (exclude_bssid && memcmp(ap->bssid, exclude_bssid, 6) == 0)
            continue;
        if (best < 0 || score(ap) > score(&t->ap[best]))
            best = i;
    }
    return best;
}

int wp_table_fast_target(const wp_ap_table_t *t, uint32_t now_s)
{
    if (t->last_idx >= 0 && t->last_idx < t->count &&
        !is_benched(&t->ap[t->last_idx], now_s) && t->ap[t->last_idx].channel != 0)
        return t->last_idx;
    return wp_table_pick(t, now_s, NULL);
}

uint16_t wp_table_channel_bits(const wp_ap_table_t *t)
{
    uint16_t bits = 0;
    for (int i = 0; i < t->count; i++)
    {
        if (t->ap[i].channel >= 1 && t->ap[i].channel <= 14)
            bits |= (uint16_t)(1u << t->ap[i].channel);
    }
    return bits;
}

// =========================================================================
// Backoff and repair ladder
// =========================================================================
const char *wp_rung_str(wp_rung_t rung)
{
    static const char *names[WP_RUNG_COUNT] = {
        "retry", "targeted_scan", "full_scan", "wifi_restart", "driver_reinit", "reboot"};
    return (rung >= 0 && rung < WP_RUNG_COUNT) ? names[rung] : "?";
}

uint32_t wp_backoff_ms(uint32_t failures, uint32_t max_ms, uint32_t rnd)
{
    if (failures == 0)
        return 0;
    static const uint32_t steps[] = {500, 1000, 2000, 4000, 8000, 15000, 30000, 60000};
    const uint32_t n = sizeof(steps) / sizeof(steps[0]);
    uint32_t base = steps[(failures - 1) < n ? (failures - 1) : (n - 1)];
    if (base > max_ms)
        base = max_ms;
    // 80 %..120 % of base
    uint32_t pct = 80u + (rnd % 41u);
    return (uint32_t)(((uint64_t)base * pct) / 100u);
}

wp_rung_t wp_ladder_next(wp_rung_t cur, wp_class_t last_failure, bool ssid_visible,
                         bool reboot_permitted, wp_rung_t max_rung)
{
    if (last_failure == WP_CLASS_CREDENTIALS || last_failure == WP_CLASS_SELF)
        return cur;

    // The network is not on the air: keep scanning (with backoff) rather than
    // tearing down a healthy driver.
    if (!ssid_visible && cur >= WP_RUNG_FULL_SCAN)
        return WP_RUNG_FULL_SCAN;

    wp_rung_t next = (cur + 1 < WP_RUNG_COUNT) ? (wp_rung_t)(cur + 1) : WP_RUNG_REBOOT;
    if (next == WP_RUNG_REBOOT && !reboot_permitted)
        next = WP_RUNG_DRIVER_REINIT;
    if (next > max_rung)
        next = max_rung;
    return next;
}

wp_rung_t wp_first_rung_after_drop(wp_class_t cls)
{
    return (cls == WP_CLASS_LINK_LOST) ? WP_RUNG_RETRY : WP_RUNG_TARGETED_SCAN;
}

// =========================================================================
// Credential failure tracking
// =========================================================================
void wp_cred_reset(wp_cred_t *c)
{
    memset(c, 0, sizeof(*c));
}

bool wp_cred_record(wp_cred_t *c, const uint8_t bssid[6])
{
    static const uint8_t zero[6] = {0};
    if (c->count == 0 || memcmp(c->last_bssid, bssid, 6) != 0)
    {
        if (memcmp(bssid, zero, 6) != 0)
            c->distinct++;
        memcpy(c->last_bssid, bssid, 6);
    }
    if (c->count < UINT8_MAX)
        c->count++;
    return c->distinct >= 2 || c->count >= 3;
}

// =========================================================================
// Setup portal
// =========================================================================
bool wp_should_open_portal(const wp_portal_in_t *in)
{
    if (in->user_requested)
        return true;
    if (in->shown_since_pickup)
        return false; // Wait for the next pickup; never re-open on a timer
    if (!in->has_creds || in->creds_bad)
        return true;
    return !in->connected_since_pickup && in->failed_full_scan;
}

// =========================================================================
// Roaming
// =========================================================================
bool wp_should_roam(int8_t current_rssi, int8_t candidate_rssi, uint8_t hysteresis_db)
{
    return (int)candidate_rssi >= (int)current_rssi + (int)hysteresis_db;
}

bool wp_roam_allowed(uint32_t now_s, uint32_t last_roam_s, uint32_t min_interval_s)
{
    return last_roam_s == 0 || now_s < last_roam_s || (now_s - last_roam_s) >= min_interval_s;
}

int8_t wp_threshold_after_failed_search(int8_t current_threshold)
{
    int t = (int)current_threshold - 5;
    return (int8_t)(t < -90 ? -90 : t);
}

// =========================================================================
// Web server on the home network
// =========================================================================
bool wp_web_on_lan(bool web_on_usb, bool usb_power, bool online)
{
    return web_on_usb && usb_power && online;
}

bool wp_web_keeps_awake(bool web_on_usb, bool usb_power)
{
    return web_on_usb && usb_power;
}
