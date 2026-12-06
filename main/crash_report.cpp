// Last saved crash, for Home Assistant. See crash_report.h.
//
// The dump stays in flash after it is reported, so it can still be decoded
// over USB (idf.py coredump-info) and Home Assistant keeps showing the same
// line until the next crash replaces it.
#include "crash_report.h"
#include "crash_summary.h"

#include "esp_core_dump.h"
#include "esp_log.h"
#include "esp_partition.h"

#include <string.h>

static const char *TAG = "crash_report";

const char *crash_report_summary(void)
{
    static char s_summary[CRASH_SUMMARY_MAX];
    static bool s_done = false;
    if (s_done)
        return s_summary;
    s_done = true;

    // Wands updated over Wi-Fi keep their old partition table until a USB flash.
    if (!esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, NULL))
    {
        strcpy(s_summary, "not saved (needs one USB flash)");
        return s_summary;
    }

    esp_err_t err = esp_core_dump_image_check();
    if (err == ESP_ERR_INVALID_CRC)
    {
        strcpy(s_summary, "saved crash is unreadable");
        return s_summary;
    }
    if (err != ESP_OK)
    {
        strcpy(s_summary, "none");
        return s_summary;
    }

    static esp_core_dump_summary_t sum; // ~200 bytes: off the caller's stack
    if (esp_core_dump_get_summary(&sum) != ESP_OK)
    {
        strcpy(s_summary, "saved crash is unreadable");
        return s_summary;
    }
    char reason[96] = "";
    if (esp_core_dump_get_panic_reason(reason, sizeof(reason)) != ESP_OK)
        reason[0] = '\0';

    crash_info_t c = {};
    c.reason = reason;
    c.exc_cause = sum.ex_info.exc_cause;
    c.task = sum.exc_task;
    c.pc = sum.exc_pc;
    c.bt = sum.exc_bt_info.bt;
    c.bt_depth = sum.exc_bt_info.depth;
    c.bt_corrupted = sum.exc_bt_info.corrupted;
    c.elf_sha = (const char *)sum.app_elf_sha256;
    crash_summary_format(&c, s_summary, sizeof(s_summary));
    ESP_LOGW(TAG, "Last crash: %s", s_summary);
    return s_summary;
}
