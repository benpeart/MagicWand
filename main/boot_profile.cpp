// Boot profile: milestone times for each boot (see boot_profile.h).
#include "boot_profile.h"

#include <stdio.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rtc_time.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"

static const char *TAG = "boot_profile";

#define BP_MAGIC 0x42505246u // "BPRF"
#define REPORT_TIMEOUT_US (20LL * 1000000LL)

// RTC memory: kept through deep sleep, cleared at power-on.
static RTC_DATA_ATTR uint32_t s_rtc_magic;
static RTC_DATA_ATTR uint64_t s_rtc_sleep_at_us; // esp_rtc_get_time_us() when sleep started
static RTC_DATA_ATTR uint32_t s_rtc_test_timer_s;
static RTC_DATA_ATTR uint8_t s_rtc_quiet;
static RTC_DATA_ATTR uint32_t s_rtc_cycle;

static int64_t s_marks[BP_COUNT]; // esp_timer_get_time() at each milestone, 0 = not reached
static esp_sleep_wakeup_cause_t s_cause;
static esp_reset_reason_t s_reset;
static bool s_test_wake;
static bool s_quiet;
static int64_t s_slept_us = -1;      // time asleep (RTC clock), -1 if unknown
static int64_t s_wake_to_app_us = -1; // sleep tests only: timer expiry -> app_main
static bool s_reported;

static const char *const MARK_KEYS[BP_COUNT] = {
    "app_main", "imu_init", "imu_up", "reports_on", "first_report",
    "quat_valid", "armable", "off_table", "aimed", "armed", "wifi_up", "mqtt_up",
};

void boot_profile_early(void)
{
    const int64_t now = esp_timer_get_time();
    const uint64_t rtc_now = esp_rtc_get_time_us();
    s_marks[BP_APP_MAIN] = now > 0 ? now : 1;
    s_cause = esp_sleep_get_wakeup_cause();
    s_reset = esp_reset_reason();

    if (s_rtc_magic == BP_MAGIC && s_reset == ESP_RST_DEEPSLEEP && rtc_now > s_rtc_sleep_at_us)
    {
        s_slept_us = (int64_t)(rtc_now - s_rtc_sleep_at_us);
        if (s_rtc_test_timer_s && s_cause == ESP_SLEEP_WAKEUP_TIMER)
        {
            s_test_wake = true;
            s_quiet = s_rtc_quiet != 0;
            s_wake_to_app_us = s_slept_us - (int64_t)s_rtc_test_timer_s * 1000000LL;
        }
    }
    s_rtc_magic = 0;
    s_rtc_test_timer_s = 0;
    s_rtc_quiet = 0;
    s_rtc_cycle++;
}

void boot_profile_mark(bp_mark_t mark)
{
    if (mark >= BP_COUNT || s_marks[mark])
        return;
    const int64_t now = esp_timer_get_time();
    s_marks[mark] = now > 0 ? now : 1;
}

void boot_profile_before_sleep(uint32_t test_timer_s, bool quiet)
{
    s_rtc_sleep_at_us = esp_rtc_get_time_us();
    s_rtc_test_timer_s = test_timer_s;
    s_rtc_quiet = quiet ? 1 : 0;
    s_rtc_magic = BP_MAGIC;
}

void boot_profile_sleep_again(void)
{
    // boot_profile_early() cleared the magic; s_rtc_sleep_at_us still holds
    // when the sleep began. A battery check is never a sleep test.
    if (s_slept_us >= 0)
        s_rtc_magic = BP_MAGIC;
}

bool boot_profile_is_test_wake(void)
{
    return s_test_wake;
}

bool boot_profile_quiet(void)
{
    return s_quiet;
}

const char *boot_profile_cause(void)
{
    if (s_test_wake)
        return "sleep_test";
    switch (s_cause)
    {
    case ESP_SLEEP_WAKEUP_EXT0:
        return "motion";
    case ESP_SLEEP_WAKEUP_TIMER:
        return "battery_check";
    case ESP_SLEEP_WAKEUP_UNDEFINED:
        break;
    default:
        return "other_wake";
    }
    switch (s_reset)
    {
    case ESP_RST_POWERON:
        return "power_on";
    case ESP_RST_SW:
        return "restart";
    case ESP_RST_USB:
        return "usb_reset";
    default:
        return "reset";
    }
}

bool boot_profile_take_report(char *buf, size_t len)
{
    if (s_reported || !buf || len < 64)
        return false;
    // A pickup can arm well after MQTT is up: wait for it, or the record of a
    // slow pickup would have no "armed" time.
    const bool motion_wake = !s_test_wake && s_cause == ESP_SLEEP_WAKEUP_EXT0;
    const bool complete = s_marks[BP_ARMABLE] && s_marks[BP_MQTT_UP] && (s_marks[BP_ARMED] || !motion_wake);
    if (!complete && esp_timer_get_time() < REPORT_TIMEOUT_US)
        return false;
    s_reported = true;

    // Times in ms since the chip started (esp_timer); "wake_to_app" adds the
    // part before esp_timer starts for sleep tests, where the wake time is known.
    int off = snprintf(buf, len, "{\"cause\":\"%s\",\"cycle\":%lu,\"quiet\":%s",
                       boot_profile_cause(), (unsigned long)s_rtc_cycle, s_quiet ? "true" : "false");
    if (s_slept_us >= 0 && off > 0 && (size_t)off < len)
        off += snprintf(buf + off, len - off, ",\"slept_s\":%.1f", s_slept_us / 1e6);
    if (s_wake_to_app_us >= 0 && off > 0 && (size_t)off < len)
        off += snprintf(buf + off, len - off, ",\"wake_to_app\":%.1f", s_wake_to_app_us / 1000.0);
    for (int i = 0; i < BP_COUNT && off > 0 && (size_t)off < len; i++)
    {
        if (s_marks[i])
            off += snprintf(buf + off, len - off, ",\"%s\":%.1f", MARK_KEYS[i], s_marks[i] / 1000.0);
        else
            off += snprintf(buf + off, len - off, ",\"%s\":null", MARK_KEYS[i]);
    }
    if (off > 0 && (size_t)off < len)
        snprintf(buf + off, len - off, "}");
    ESP_LOGI(TAG, "%s", buf);
    return true;
}
