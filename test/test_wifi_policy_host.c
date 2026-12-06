// Host unit tests for main/wifi_policy.c: the decisions that keep the wand's
// Wi-Fi connected (reason classification, AP choice, backoff, repair ladder,
// credential detection, portal triggering, roaming). They run on a PC because
// these are the failure paths that are slow and awkward to provoke on hardware.
//
// Build & run: test/run_host_tests.ps1 (Windows, MSVC) or CTest with test/CMakeLists.txt;
// see docs/build_and_test.md section 1.
#include "wifi_policy.h"

#include <stdio.h>
#include <string.h>

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                          \
    do                                                                       \
    {                                                                        \
        g_checks++;                                                          \
        if (!(cond))                                                         \
        {                                                                    \
            g_failures++;                                                    \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
        }                                                                    \
    } while (0)

static const uint8_t AP_A[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x01};
static const uint8_t AP_B[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x02};
static const uint8_t AP_C[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x03};

// A disconnect must lead to the right kind of recovery: retry, scan, bench,
// portal, or nothing at all when we caused it.
static void test_classify(void)
{
    printf("classify reasons\n");
    CHECK(wp_classify_reason(WP_R_BEACON_TIMEOUT, false) == WP_CLASS_LINK_LOST);
    CHECK(wp_classify_reason(WP_R_INACTIVITY, false) == WP_CLASS_LINK_LOST);
    CHECK(wp_classify_reason(WP_R_NO_AP_FOUND, false) == WP_CLASS_AP_MISSING);
    CHECK(wp_classify_reason(WP_R_NO_AP_RSSI_THRESHOLD, false) == WP_CLASS_AP_MISSING);
    CHECK(wp_classify_reason(WP_R_ASSOC_TOOMANY, false) == WP_CLASS_AP_REFUSED);
    CHECK(wp_classify_reason(WP_R_CONNECTION_FAIL, false) == WP_CLASS_AP_REFUSED);
    CHECK(wp_classify_reason(WP_R_4WAY_HANDSHAKE_TIMEOUT, false) == WP_CLASS_CREDENTIALS);
    CHECK(wp_classify_reason(WP_R_HANDSHAKE_TIMEOUT, false) == WP_CLASS_CREDENTIALS);
    CHECK(wp_classify_reason(WP_R_ROAMING, false) == WP_CLASS_SELF);
    // "Leaving" is ours only if we asked for it; otherwise the AP went away.
    CHECK(wp_classify_reason(WP_R_ASSOC_LEAVE, true) == WP_CLASS_SELF);
    CHECK(wp_classify_reason(WP_R_ASSOC_LEAVE, false) == WP_CLASS_LINK_LOST);
    CHECK(wp_classify_reason(WP_R_NO_IP, false) == WP_CLASS_LINK_LOST);
    CHECK(wp_classify_reason(9999, false) == WP_CLASS_LINK_LOST);
    CHECK(strcmp(wp_reason_str(WP_R_BEACON_TIMEOUT), "beacon_timeout") == 0);
    CHECK(strcmp(wp_reason_str(WP_R_NO_IP), "no_ip") == 0);
    CHECK(strcmp(wp_reason_str(4242), "other") == 0);
}

// The table must survive credential checks, prefer strong and proven APs,
// skip benched ones, and never evict the AP in use.
static void test_table(void)
{
    printf("known-AP table\n");
    wp_ap_table_t t;
    uint32_t h = wp_net_hash("IoT-2.4G", "secret");
    CHECK(h != wp_net_hash("IoT-2.4G", "other"));
    CHECK(wp_net_hash("ab", "c") != wp_net_hash("a", "bc"));

    wp_table_reset(&t, h);
    CHECK(wp_table_valid(&t, h));
    CHECK(!wp_table_valid(&t, h + 1));
    CHECK(wp_table_fast_target(&t, 100) == -1);
    CHECK(wp_table_channel_bits(&t) == 0);

    bool structural = false;
    int a = wp_table_upsert(&t, AP_A, 1, -70, 100, &structural);
    CHECK(a == 0 && structural);
    int b = wp_table_upsert(&t, AP_B, 6, -55, 100, &structural);
    CHECK(b == 1 && structural);
    wp_table_upsert(&t, AP_A, 1, -68, 101, &structural);
    CHECK(!structural); // Only RSSI changed: not worth a flash write
    wp_table_upsert(&t, AP_A, 11, -68, 102, &structural);
    CHECK(structural);  // Channel moved
    wp_table_upsert(&t, AP_A, 1, -70, 103, NULL);
    CHECK(wp_table_channel_bits(&t) == ((1u << 1) | (1u << 6)));

    // Strongest wins...
    CHECK(wp_table_pick(&t, 200, NULL) == b);
    // ...unless it is excluded (roaming away from it) or benched.
    CHECK(wp_table_pick(&t, 200, AP_B) == a);
    wp_table_bench(&t, b, 200, WP_BENCH_SECONDS);
    CHECK(wp_table_pick(&t, 250, NULL) == a);
    CHECK(wp_table_pick(&t, 200 + WP_BENCH_SECONDS, NULL) == b); // Bench expired

    // Fast target is the last AP we were online with, even if not strongest.
    wp_table_note_result(&t, a, true);
    CHECK(t.last_idx == a);
    CHECK(wp_table_fast_target(&t, 1000) == a);
    wp_table_bench(&t, a, 1000, WP_BENCH_SECONDS);
    CHECK(wp_table_fast_target(&t, 1001) == b);

    // Failures lower an AP's rank against an equally strong proven AP.
    wp_table_reset(&t, h);
    a = wp_table_upsert(&t, AP_A, 1, -60, 10, NULL);
    b = wp_table_upsert(&t, AP_B, 6, -60, 10, NULL);
    wp_table_note_result(&t, a, false);
    wp_table_note_result(&t, a, false);
    CHECK(wp_table_pick(&t, 20, NULL) == b);
    wp_table_note_result(&t, a, true); // Success clears old failures
    CHECK(t.ap[a].fail_count == 0);

    // Full table: the oldest entry is evicted, never the AP in use.
    wp_table_reset(&t, h);
    uint8_t mac[6] = {0xAA, 0, 0, 0, 0, 0};
    for (int i = 0; i < WP_MAX_APS; i++)
    {
        mac[5] = (uint8_t)i;
        wp_table_upsert(&t, mac, 1, -60, (uint32_t)(10 + i), NULL);
    }
    wp_table_note_result(&t, 0, true); // Entry 0 is oldest but in use
    int c = wp_table_upsert(&t, AP_C, 11, -50, 500, NULL);
    CHECK(c == 1);
    CHECK(wp_table_find(&t, AP_C) == 1);
    mac[5] = 0;
    CHECK(wp_table_find(&t, mac) == 0);

    // Restored-from-flash tables lose their time base.
    wp_table_bench(&t, 1, 500, 300);
    wp_table_forget_times(&t);
    CHECK(t.ap[1].benched_until_s == 0 && t.ap[1].last_seen_s == 0);
}

// Backoff grows, caps, and jitters within +/-20 %.
static void test_backoff(void)
{
    printf("backoff\n");
    CHECK(wp_backoff_ms(0, 60000, 7) == 0);
    for (uint32_t r = 0; r < 200; r += 13)
    {
        uint32_t d1 = wp_backoff_ms(1, 60000, r);
        CHECK(d1 >= 400 && d1 <= 600);
        uint32_t d4 = wp_backoff_ms(4, 60000, r);
        CHECK(d4 >= 3200 && d4 <= 4800);
        uint32_t dmax = wp_backoff_ms(50, 60000, r);
        CHECK(dmax >= 48000 && dmax <= 72000);
        uint32_t capped = wp_backoff_ms(50, 10000, r);
        CHECK(capped >= 8000 && capped <= 12000);
    }
}

// The ladder escalates one rung at a time, stops at a full scan when the
// network is off the air, and only reboots when allowed.
static void test_ladder(void)
{
    printf("repair ladder\n");
    wp_rung_t r = WP_RUNG_RETRY;
    r = wp_ladder_next(r, WP_CLASS_LINK_LOST, true, true, WP_RUNG_REBOOT);
    CHECK(r == WP_RUNG_TARGETED_SCAN);
    r = wp_ladder_next(r, WP_CLASS_LINK_LOST, true, true, WP_RUNG_REBOOT);
    CHECK(r == WP_RUNG_FULL_SCAN);
    r = wp_ladder_next(r, WP_CLASS_LINK_LOST, true, true, WP_RUNG_REBOOT);
    CHECK(r == WP_RUNG_WIFI_RESTART);
    r = wp_ladder_next(r, WP_CLASS_LINK_LOST, true, true, WP_RUNG_REBOOT);
    CHECK(r == WP_RUNG_DRIVER_REINIT);
    CHECK(wp_ladder_next(r, WP_CLASS_LINK_LOST, true, true, WP_RUNG_REBOOT) == WP_RUNG_REBOOT);
    CHECK(wp_ladder_next(r, WP_CLASS_LINK_LOST, true, false, WP_RUNG_REBOOT) == WP_RUNG_DRIVER_REINIT);

    // Router powered off: the SSID is not visible, so no driver restarts.
    CHECK(wp_ladder_next(WP_RUNG_FULL_SCAN, WP_CLASS_AP_MISSING, false, true, WP_RUNG_REBOOT) ==
          WP_RUNG_FULL_SCAN);
    CHECK(wp_ladder_next(WP_RUNG_TARGETED_SCAN, WP_CLASS_AP_MISSING, false, true, WP_RUNG_REBOOT) ==
          WP_RUNG_FULL_SCAN);

    // Wrong password: escalation can't help; the portal takes over.
    CHECK(wp_ladder_next(WP_RUNG_TARGETED_SCAN, WP_CLASS_CREDENTIALS, true, true, WP_RUNG_REBOOT) ==
          WP_RUNG_TARGETED_SCAN);

    // While the portal is open the SoftAP must survive: capped at a full scan.
    CHECK(wp_ladder_next(WP_RUNG_FULL_SCAN, WP_CLASS_LINK_LOST, true, true, WP_RUNG_FULL_SCAN) ==
          WP_RUNG_FULL_SCAN);

    CHECK(wp_first_rung_after_drop(WP_CLASS_LINK_LOST) == WP_RUNG_RETRY);
    CHECK(wp_first_rung_after_drop(WP_CLASS_AP_MISSING) == WP_RUNG_TARGETED_SCAN);
    CHECK(strcmp(wp_rung_str(WP_RUNG_REBOOT), "reboot") == 0);
}

// One flaky handshake is not a wrong password; the same failure on two APs,
// or three times on one, is.
static void test_credentials(void)
{
    printf("credential detection\n");
    wp_cred_t c;
    wp_cred_reset(&c);
    CHECK(!wp_cred_record(&c, AP_A));
    CHECK(!wp_cred_record(&c, AP_A));
    CHECK(wp_cred_record(&c, AP_A));

    wp_cred_reset(&c);
    CHECK(!wp_cred_record(&c, AP_A));
    CHECK(wp_cred_record(&c, AP_B));
}

// The portal opens when someone is holding the wand and needs it, and never
// re-opens on its own.
static void test_portal(void)
{
    printf("portal decision\n");
    wp_portal_in_t in;
    memset(&in, 0, sizeof(in));

    // First flash / NVS erased: open on every pickup.
    CHECK(wp_should_open_portal(&in));
    in.shown_since_pickup = true;
    CHECK(!wp_should_open_portal(&in));

    // Saved credentials, network just down: only after a full scan fails.
    memset(&in, 0, sizeof(in));
    in.has_creds = true;
    CHECK(!wp_should_open_portal(&in));
    in.failed_full_scan = true;
    CHECK(wp_should_open_portal(&in));
    in.connected_since_pickup = true; // Worked earlier this pickup: a blip, not setup
    CHECK(!wp_should_open_portal(&in));

    // Wrong password: open right away.
    memset(&in, 0, sizeof(in));
    in.has_creds = true;
    in.creds_bad = true;
    CHECK(wp_should_open_portal(&in));

    // HA button: always.
    memset(&in, 0, sizeof(in));
    in.has_creds = true;
    in.connected_since_pickup = true;
    in.shown_since_pickup = true;
    in.user_requested = true;
    CHECK(wp_should_open_portal(&in));
}

static void test_roaming(void)
{
    printf("roaming\n");
    CHECK(wp_should_roam(-75, -67, 8));
    CHECK(!wp_should_roam(-75, -68, 8));
    CHECK(!wp_should_roam(-60, -70, 8));
    CHECK(wp_roam_allowed(100, 0, 60));
    CHECK(!wp_roam_allowed(100, 50, 60));
    CHECK(wp_roam_allowed(110, 50, 60));
    CHECK(wp_roam_allowed(10, 50, 60)); // Clock went backwards (cold boot): allow
    CHECK(wp_threshold_after_failed_search(-72) == -77);
    CHECK(wp_threshold_after_failed_search(-88) == -90);
    CHECK(wp_threshold_after_failed_search(-90) == -90);
}

// The settings page and firmware upload are reachable from the home network
// only on USB power, online, with the setting on; the wand stays awake for it
// only on USB power with the setting on, never on battery.
static void test_web_access(void)
{
    printf("web access\n");
    CHECK(wp_web_on_lan(true, true, true));
    CHECK(!wp_web_on_lan(false, true, true)); // Setting off
    CHECK(!wp_web_on_lan(true, false, true)); // On battery
    CHECK(!wp_web_on_lan(true, true, false)); // Offline
    CHECK(!wp_web_on_lan(false, false, false));

    CHECK(wp_web_keeps_awake(true, true));
    CHECK(!wp_web_keeps_awake(true, false));  // Battery: sleep as usual
    CHECK(!wp_web_keeps_awake(false, true));  // Setting off: sleep on USB too
    CHECK(!wp_web_keeps_awake(false, false));
    // Kept awake while reconnecting on USB, so the page comes back by itself
    CHECK(wp_web_keeps_awake(true, true) && !wp_web_on_lan(true, true, false));
}

int main(void)
{
    test_classify();
    test_table();
    test_backoff();
    test_ladder();
    test_credentials();
    test_portal();
    test_roaming();
    test_web_access();
    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
