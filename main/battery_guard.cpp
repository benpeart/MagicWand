#include "battery_guard.h"

#include <stdint.h>

#include "battery_fg.h"
#include "boot_profile.h"
#include "power_log.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "sdkconfig.h"

static const char *TAG = "battery_guard";

#define BNO_HINTN_GPIO ((gpio_num_t)CONFIG_WAND_BNO_PIN_HINTN)
#define CHECK_INTERVAL_US ((uint64_t)CONFIG_WAND_BATTERY_CHECK_INTERVAL_MIN * 60ULL * 1000000ULL)

// Which deep sleep the wand is in, so a timer wake knows how to go back to it.
// RTC memory: kept through deep sleep, cleared at power-on.
#define GUARD_MAGIC 0x42475244u // "BGRD"
static RTC_DATA_ATTR uint32_t s_magic;
static RTC_DATA_ATTR uint8_t s_kind;

bool battery_guard_is_critical(void)
{
    if (battery_fg_is_vbus_present())
        return false;

    const int pct = battery_fg_read_percent();
    const float volts = battery_fg_read_voltage();
    const bool low_pct = pct >= 0 && pct <= CONFIG_WAND_BATTERY_SHUTDOWN_PCT;
    const bool low_mv = volts > 0.0f && volts * 1000.0f < (float)CONFIG_WAND_BATTERY_SHUTDOWN_MV;
    return low_pct || low_mv;
}

bool battery_guard_is_low(void)
{
    if (battery_fg_is_vbus_present())
        return false;
    const int pct = battery_fg_read_percent();
    return pct >= 0 && pct <= CONFIG_WAND_BATTERY_LOW_PCT;
}

void battery_guard_arm(battery_guard_sleep_t kind)
{
    s_kind = (uint8_t)kind;
    s_magic = GUARD_MAGIC;
    esp_sleep_enable_timer_wakeup(CHECK_INTERVAL_US);
}

// Back to the same deep sleep without touching the IMU: its pins are still held
// from the last sleep (nothing has released them yet), and in wake-on-motion
// sleep it is still watching for motion.
static void sleep_again(battery_guard_sleep_t kind)
{
    power_log_check(kind == BATTERY_GUARD_SLEEP_SHUTDOWN); // Reads the gauge first: before hibernate
    battery_fg_prepare_deep_sleep();
    gpio_deep_sleep_hold_en();
    if (kind == BATTERY_GUARD_SLEEP_MOTION)
    {
        esp_sleep_enable_ext0_wakeup(BNO_HINTN_GPIO, 0);
        rtc_gpio_pulldown_dis(BNO_HINTN_GPIO);
        rtc_gpio_pullup_en(BNO_HINTN_GPIO);
    }
    battery_guard_arm(kind);
    boot_profile_sleep_again();
    esp_deep_sleep_disable_rom_logging(); // Next wake only: the ROM's boot messages slow it
    esp_deep_sleep_start();
}

void battery_guard_early_boot(void)
{
    const bool armed = s_magic == GUARD_MAGIC;
    const battery_guard_sleep_t kind = (battery_guard_sleep_t)s_kind;
    s_magic = 0; // A normal boot starts clean; every sleep re-arms

    // The timer wake of a sleep test is not a battery check: boot normally.
    if (boot_profile_is_test_wake())
        return;

    if (!armed || esp_sleep_get_wakeup_cause() != ESP_SLEEP_WAKEUP_TIMER)
        return;

    if (battery_fg_is_vbus_present())
    {
        ESP_LOGI(TAG, "Battery check: USB power connected, waking up");
        return;
    }

    if (kind == BATTERY_GUARD_SLEEP_SHUTDOWN)
    {
        // The cell can't have charged without USB power: stay off.
        sleep_again(BATTERY_GUARD_SLEEP_SHUTDOWN);
    }

    if (kind == BATTERY_GUARD_SLEEP_MOTION)
    {
        // Moved during the check: boot normally (the IMU has a report waiting).
        if (rtc_gpio_get_level(BNO_HINTN_GPIO) == 0)
            return;
        // Still fine: back to wake-on-motion sleep. Otherwise boot normally;
        // gesture_task_start() then sees the low battery and shuts down cleanly.
        if (!battery_guard_is_critical())
            sleep_again(BATTERY_GUARD_SLEEP_MOTION);
    }
}
