// Data-collection server link (see collector_link.h).
#include "collector_link.h"

#include "sdkconfig.h"

#if CONFIG_WAND_COLLECTOR

#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_websocket_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "battery_fg.h"
#include "gesture_task.h"
#include "led_status.h"
#include "raw_stream.h"
#include "wand_settings.h"
#include "wand_stats.h"
#include "wifi_capture_task.h"
#include "wifi_mgr.h"

static const char *TAG = "collector";

#define LINK_TASK_CORE     0
#define LINK_TASK_PRIORITY 3
#define LINK_TASK_STACK    (4 * 1024)
#define STATUS_EVERY_MS    10000

static esp_websocket_client_handle_t s_client;
static volatile bool s_send_hello;
static volatile bool s_ready; // Connected and the hello sent: the server takes nothing before the hello

bool collector_link_enabled(void)
{
    const wand_settings_t *ws = wand_settings_get();
    return ws->col_url[0] != '\0' && ws->col_token[0] != '\0';
}

bool collector_link_connected(void)
{
    return s_ready && s_client && esp_websocket_client_is_connected(s_client);
}

static bool send_text_now(const char *data, size_t len, int timeout_ms)
{
    return s_client && esp_websocket_client_is_connected(s_client) &&
           esp_websocket_client_send_text(s_client, data, (int)len, pdMS_TO_TICKS(timeout_ms)) == (int)len;
}

bool collector_link_send_text(const char *data, size_t len, int timeout_ms)
{
    return collector_link_connected() && send_text_now(data, len, timeout_ms);
}

bool collector_link_send_bin(const void *data, size_t len, int timeout_ms)
{
    if (!collector_link_connected())
        return false;
    return esp_websocket_client_send_bin(s_client, (const char *)data, (int)len, pdMS_TO_TICKS(timeout_ms)) ==
           (int)len;
}

// "battery":..,"cal_result":..,"cal_accuracy":..,"rssi":..,"ram_free":..,"ram_min":.. (no braces).
// ram_* is internal RAM (TLS needs it; PSRAM doesn't count): free now and the lowest since boot.
static int status_fields(char *buf, size_t len)
{
    wand_stats_t st;
    wand_stats_get(&st);
    return snprintf(buf, len,
                    "\"battery\":%d,\"cal_result\":\"%s\",\"cal_accuracy\":%u,\"rssi\":%d,\"ram_free\":%u,\"ram_min\":%u",
                    battery_fg_read_percent(), wand_stats_cal_result_str(st.cal_result), (unsigned)st.cal_accuracy,
                    wifi_mgr_get_rssi(), (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                    (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL));
}

static void send_hello(void)
{
    static char buf[1536];
    const esp_app_desc_t *app = esp_app_get_description();
    char elf_sha[17];
    esp_app_get_elf_sha256(elf_sha, sizeof(elf_sha));
    const char *imu = wand_imu_ids_json();
    int off = snprintf(buf, sizeof(buf),
                       "{\"type\":\"hello\",\"format\":1,\"device_id\":\"%s\",\"firmware\":\"%s\","
                       "\"elf_sha256\":\"%s\",\"imu\":%s,\"record_size\":%d,\"status\":{",
                       wand_settings_get()->device_id, app->version, elf_sha, imu[0] ? imu : "null",
                       RAW_STREAM_RECORD_SIZE);
    off += status_fields(buf + off, sizeof(buf) - off);
    off += snprintf(buf + off, sizeof(buf) - off, "},\"settings\":{");
    if (off < (int)sizeof(buf))
        off += (int)gesture_capture_settings_json(buf + off, sizeof(buf) - off - 4);
    off += snprintf(buf + off, sizeof(buf) - off, "}}");
    if (off >= (int)sizeof(buf))
    {
        ESP_LOGE(TAG, "Hello too long");
        return;
    }
    s_ready = send_text_now(buf, (size_t)off, 2000);
    if (!s_ready)
        ESP_LOGW(TAG, "Hello not sent");
}

static void send_status(void)
{
    char buf[200];
    int off = snprintf(buf, sizeof(buf), "{\"type\":\"status\",");
    off += status_fields(buf + off, sizeof(buf) - off);
    off += snprintf(buf + off, sizeof(buf) - off, "}");
    if (off < (int)sizeof(buf))
        collector_link_send_text(buf, (size_t)off, 1000);
}

static void handle_command(const char *data, int len)
{
    cJSON *msg = cJSON_ParseWithLength(data, (size_t)len);
    if (!msg)
        return;
    const cJSON *cmd = cJSON_GetObjectItemCaseSensitive(msg, "cmd");
    if (cJSON_IsString(cmd) && strcmp(cmd->valuestring, "stream") == 0)
    {
        const cJSON *sec = cJSON_GetObjectItemCaseSensitive(msg, "seconds");
        if (cJSON_IsNumber(sec) && sec->valuedouble >= 0 && sec->valuedouble <= 3600)
            raw_stream_request((uint32_t)sec->valuedouble);
    }
    else if (cJSON_IsString(cmd) && strcmp(cmd->valuestring, "hold_light") == 0)
    {
        const cJSON *sec = cJSON_GetObjectItemCaseSensitive(msg, "seconds");
        if (cJSON_IsNumber(sec) && sec->valuedouble >= 0 && sec->valuedouble <= 3600)
            led_status_hold_ready((uint32_t)(sec->valuedouble * 1000));
    }
    else
    {
        ESP_LOGW(TAG, "Unknown command: %.*s", len, data);
    }
    cJSON_Delete(msg);
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *event_data)
{
    (void)arg;
    (void)base;
    const esp_websocket_event_data_t *d = (const esp_websocket_event_data_t *)event_data;
    switch (id)
    {
    case WEBSOCKET_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Connected to %s", wand_settings_get()->col_url);
        s_ready = false;
        s_send_hello = true; // From the link task: event handlers mustn't block on sends
        break;
    case WEBSOCKET_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "Disconnected");
        s_ready = false;
        led_status_hold_ready(0); // The server asks again when the link is back
        break;
    case WEBSOCKET_EVENT_DATA:
        // Commands are small: one whole text frame each
        if (d->op_code == 0x1 && d->payload_offset == 0 && d->data_len == d->payload_len)
            handle_command(d->data_ptr, d->data_len);
        break;
    case WEBSOCKET_EVENT_ERROR:
        ESP_LOGW(TAG, "Link error");
        break;
    default:
        break;
    }
}

static void link_task(void *arg)
{
    (void)arg;
    const wand_settings_t *ws = wand_settings_get();
    while (!wifi_mgr_wait_connected(pdMS_TO_TICKS(5000)))
    {
    }

    static char auth_header[sizeof(ws->col_token) + 32];
    snprintf(auth_header, sizeof(auth_header), "Authorization: Bearer %s\r\n", ws->col_token);

    esp_websocket_client_config_t cfg = {};
    cfg.uri = ws->col_url;
    cfg.headers = auth_header;
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.reconnect_timeout_ms = 5000;
    cfg.network_timeout_ms = 10000;
    cfg.buffer_size = 2048;
    cfg.task_stack = 6 * 1024;
    cfg.task_prio = 4;
    cfg.task_core_id_set = true;
    cfg.task_core_id = 0; // Off core 1 (IMU, spell detector): its TLS handshake takes ~1 s of CPU
    cfg.ping_interval_sec = 15;
    s_client = esp_websocket_client_init(&cfg);
    if (!s_client)
    {
        ESP_LOGE(TAG, "Can't create the link");
        vTaskDelete(NULL);
        return;
    }
    esp_websocket_register_events(s_client, WEBSOCKET_EVENT_ANY, on_event, NULL);
    ESP_LOGI(TAG, "Connecting to %s", ws->col_url);
    esp_websocket_client_start(s_client);

    TickType_t last_status = 0, last_hello = 0;
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(50));
        if (!s_client || !esp_websocket_client_is_connected(s_client))
            continue;
        const TickType_t now = xTaskGetTickCount();
        if (!s_ready)
        {
            // Right after connecting, then every 2 s until the hello goes out
            if (s_send_hello || now - last_hello >= pdMS_TO_TICKS(2000))
            {
                s_send_hello = false;
                last_hello = last_status = now;
                send_hello();
            }
        }
        else if (now - last_status >= pdMS_TO_TICKS(STATUS_EVERY_MS))
        {
            last_status = now;
            send_status();
        }
    }
}

void collector_link_start(void)
{
    if (!collector_link_enabled())
    {
        ESP_LOGI(TAG, "No data-collection server set");
        return;
    }
    xTaskCreatePinnedToCore(link_task, TAG, LINK_TASK_STACK, NULL, LINK_TASK_PRIORITY, NULL, LINK_TASK_CORE);
}

#else // !CONFIG_WAND_COLLECTOR

bool collector_link_enabled(void)
{
    return false;
}

void collector_link_start(void)
{
}

bool collector_link_connected(void)
{
    return false;
}

bool collector_link_send_text(const char *data, size_t len, int timeout_ms)
{
    (void)data;
    (void)len;
    (void)timeout_ms;
    return false;
}

bool collector_link_send_bin(const void *data, size_t len, int timeout_ms)
{
    (void)data;
    (void)len;
    (void)timeout_ms;
    return false;
}

#endif
