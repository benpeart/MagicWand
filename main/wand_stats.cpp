#include "wand_stats.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_sleep.h"
#include "nvs_flash.h"
#include "nvs.h"
#include <string.h>

static const char *TAG = "wand_stats";

#define STATS_NAMESPACE "wand_stats"
#define STATS_KEY       "v1"

static wand_stats_t s_stats = {};
static SemaphoreHandle_t s_lock = NULL;

// Counters change a few times per pickup at most, so writing through to NVS on
// every change is cheap and means a reset or battery swap never loses counts.
// The exception is the wake counter: a flash write costs ~40 ms of wake time,
// so it is saved before the next deep sleep (wand_stats_flush()) or with the
// next change; a reset or battery swap while awake loses only that wake.
static bool s_dirty = false;

static void persist_locked(void)
{
    s_dirty = false;
    nvs_handle_t h;
    if (nvs_open(STATS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
        return;
    esp_err_t err = nvs_set_blob(h, STATS_KEY, &s_stats, sizeof(s_stats));
    if (err == ESP_OK)
        err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Failed to persist stats: %s", esp_err_to_name(err));
}

void wand_stats_init(void)
{
    // NVS is shared by Wi-Fi settings, the AP table and these stats; initialize it
    // once, here, before anything else reads it. Only an unusable layout is erased.
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_LOGW(TAG, "NVS partition unusable (%s); erasing", esp_err_to_name(ret));
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock != NULL);

    nvs_handle_t h;
    if (nvs_open(STATS_NAMESPACE, NVS_READONLY, &h) == ESP_OK)
    {
        size_t len = sizeof(s_stats);
        if (nvs_get_blob(h, STATS_KEY, &s_stats, &len) != ESP_OK || len != sizeof(s_stats))
            memset(&s_stats, 0, sizeof(s_stats));
        nvs_close(h);
    }

    const bool wake = (esp_reset_reason() == ESP_RST_DEEPSLEEP);
    bool persist_now = !wake;
    if (wake)
        s_stats.wakes++;
    else
        s_stats.boots++;
    if (s_stats.cal_result == WAND_CAL_RUNNING)
    {
        s_stats.cal_result = WAND_CAL_FAILED_TIMEOUT; // Interrupted by a reset
        persist_now = true;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (persist_now)
        persist_locked();
    else
        s_dirty = true; // A wake: saved before the next sleep (wand_stats_flush())
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "boots=%lu wakes=%lu spells=%lu/%lu rejected, cal=%s, reset=%s",
             (unsigned long)s_stats.boots, (unsigned long)s_stats.wakes,
             (unsigned long)s_stats.spells_cast, (unsigned long)s_stats.spells_rejected,
             wand_stats_cal_result_str(s_stats.cal_result), wand_stats_reset_reason_str());
}

void wand_stats_flush(void)
{
    if (!s_lock)
        return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_dirty)
        persist_locked();
    xSemaphoreGive(s_lock);
}

void wand_stats_spell_cast(void)
{
    if (!s_lock)
        return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_stats.spells_cast++;
    persist_locked();
    xSemaphoreGive(s_lock);
}

void wand_stats_spell_rejected(void)
{
    if (!s_lock)
        return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_stats.spells_rejected++;
    persist_locked();
    xSemaphoreGive(s_lock);
}

void wand_stats_set_calibration(wand_cal_result_t result, uint8_t accuracy)
{
    if (!s_lock)
        return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_stats.cal_result = (uint8_t)result;
    s_stats.cal_accuracy = accuracy;
    if (result == WAND_CAL_OK)
        s_stats.cal_ok_ever = 1;
    persist_locked();
    xSemaphoreGive(s_lock);
}

void wand_stats_get(wand_stats_t *out)
{
    if (!out)
        return;
    if (!s_lock)
    {
        memset(out, 0, sizeof(*out));
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_stats;
    xSemaphoreGive(s_lock);
}

const char *wand_stats_cal_result_str(uint8_t result)
{
    switch (result)
    {
    case WAND_CAL_NEVER:           return "never";
    case WAND_CAL_OK:              return "ok";
    case WAND_CAL_FAILED_TIMEOUT:  return "timeout";
    case WAND_CAL_FAILED_ACCURACY: return "low_accuracy";
    case WAND_CAL_FAILED_SAVE:     return "save_failed";
    case WAND_CAL_RUNNING:         return "running";
    default:                       return "unknown";
    }
}

const char *wand_stats_reset_reason_str(void)
{
    switch (esp_reset_reason())
    {
    case ESP_RST_POWERON:   return "power_on";
    case ESP_RST_EXT:       return "external";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_watchdog";
    case ESP_RST_TASK_WDT:  return "task_watchdog";
    case ESP_RST_WDT:       return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    case ESP_RST_USB:       return "usb";
    case ESP_RST_JTAG:      return "jtag";
    default:                return "unknown";
    }
}
