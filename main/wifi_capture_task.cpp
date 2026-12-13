#define LOG_LOCAL_LEVEL ESP_LOG_INFO

#include "wifi_capture_task.h"
#include "collector_link.h"
#include "wifi_mgr.h"
#include "wand_settings.h"
#include "spell_feedback.h"
#include "queues.h"
#include "data_types.h"
#include "gesture_task.h"
#include "wand_stats.h"
#include "bno08x_sh2.h"
#include "esp_app_desc.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include <fcntl.h>
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <inttypes.h>

static const char *TAG = "wifi_capture_task";

// Pin networking to Core 0 so Core 1 remains dedicated to real-time IMU capture
#define CAPTURE_TASK_CORE     0
#define CAPTURE_TASK_PRIORITY 4
#define CAPTURE_TASK_STACK    (6 * 1024)

// The capture server is on the local network: it answers within milliseconds.
#define CONNECT_TIMEOUT_MS    2000

// A capture is ~50 KB of JSON (mostly raw readings), streamed through this buffer.
#define TX_BUF_SIZE           4096
static char s_tx_buf[TX_BUF_SIZE];

int capture_connect(const char *host, uint16_t port)
{
    ESP_LOGI(TAG, "Connecting to capture server %s:%u", host, (unsigned)port);

    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0)
    {
        ESP_LOGE(TAG, "socket() failed: errno %d", errno);
        return -1;
    }

    struct timeval tv = {.tv_sec = 3, .tv_usec = 0};
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in server_addr = {};
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port);
    if (inet_pton(AF_INET, host, &server_addr.sin_addr) != 1)
    {
        ESP_LOGE(TAG, "Invalid capture server IPv4 address: %s", host);
        close(sock);
        return -1;
    }

    // A blocking connect() to an unreachable server waits out every SYN retry
    // (~18 s), holding up the spells queued behind it and flashing the reject
    // long after the cast. Connect without blocking and give up after
    // CONNECT_TIMEOUT_MS instead.
    const int flags = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    int err = 0;
    if (connect(sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) != 0)
    {
        err = errno;
        if (err == EINPROGRESS)
        {
            fd_set wfds;
            FD_ZERO(&wfds);
            FD_SET(sock, &wfds);
            struct timeval ctv = {.tv_sec = CONNECT_TIMEOUT_MS / 1000,
                                  .tv_usec = (CONNECT_TIMEOUT_MS % 1000) * 1000};
            const int ready = select(sock + 1, NULL, &wfds, NULL, &ctv);
            if (ready > 0)
            {
                socklen_t len = sizeof(err);
                if (getsockopt(sock, SOL_SOCKET, SO_ERROR, &err, &len) != 0)
                    err = errno;
            }
            else
            {
                err = (ready == 0) ? ETIMEDOUT : errno;
            }
        }
    }
    if (err != 0)
    {
        ESP_LOGE(TAG, "connect(%s:%u) failed: %s", host, (unsigned)port,
                 err == ETIMEDOUT ? "no answer" : strerror(err));
        close(sock);
        return -1;
    }
    fcntl(sock, F_SETFL, flags); // Blocking again: send_all() relies on SO_SNDTIMEO

    return sock;
}

static bool send_all(int sock, const char *data, size_t len)
{
    size_t sent_total = 0;
    while (sent_total < len)
    {
        int n = send(sock, data + sent_total, len - sent_total, 0);
        if (n <= 0)
        {
            ESP_LOGE(TAG, "send() failed at %u/%u bytes (errno %d)",
                     (unsigned)sent_total, (unsigned)len, errno);
            return false;
        }
        sent_total += (size_t)n;
    }
    return true;
}

// With the data-collection server, a capture goes as one WebSocket message,
// so it is assembled here first (PSRAM; a capture is ~50-60 KB).
#define MSG_BUF_SIZE (96 * 1024)
static char *s_msg_buf;

// Streams JSON through s_tx_buf into the socket (sock >= 0) or into
// s_msg_buf (sock < 0), a buffer at a time.
typedef struct
{
    int sock;
    size_t off;
    bool ok;
    size_t msg_len;
} JsonOut;

static void out_flush(JsonOut *o)
{
    if (o->ok && o->off)
    {
        if (o->sock >= 0)
        {
            o->ok = send_all(o->sock, s_tx_buf, o->off);
        }
        else if (o->msg_len + o->off <= MSG_BUF_SIZE)
        {
            memcpy(s_msg_buf + o->msg_len, s_tx_buf, o->off);
            o->msg_len += o->off;
        }
        else
        {
            ESP_LOGE(TAG, "Capture larger than %u bytes", (unsigned)MSG_BUF_SIZE);
            o->ok = false;
        }
    }
    o->off = 0;
}

static void out_printf(JsonOut *o, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void out_printf(JsonOut *o, const char *fmt, ...)
{
    if (!o->ok)
        return;
    for (int attempt = 0; attempt < 2; attempt++)
    {
        va_list ap;
        va_start(ap, fmt);
        const int n = vsnprintf(s_tx_buf + o->off, TX_BUF_SIZE - o->off, fmt, ap);
        va_end(ap);
        if (n >= 0 && (size_t)n < TX_BUF_SIZE - o->off)
        {
            o->off += (size_t)n;
            if (o->off > TX_BUF_SIZE - 512)
                out_flush(o);
            return;
        }
        out_flush(o); // Didn't fit: send what's buffered and try again on an empty buffer
    }
    ESP_LOGE(TAG, "Capture JSON field too long");
    o->ok = false;
}

// The BNO08x's part number and firmware version, read once.
static char s_imu_ids[96];

const char *wand_imu_ids_json(void)
{
    if (s_imu_ids[0])
        return s_imu_ids;
    sh2_ProductIds_t ids = {};
    if (bno08x_get_product_ids(&ids) == ESP_OK && ids.numEntries > 0)
    {
        const sh2_ProductId_t *e = &ids.entry[0];
        snprintf(s_imu_ids, sizeof(s_imu_ids),
                 "{\"part\":%lu,\"version\":\"%u.%u.%u\",\"build\":%lu}",
                 (unsigned long)e->swPartNumber, (unsigned)e->swVersionMajor, (unsigned)e->swVersionMinor,
                 (unsigned)e->swVersionPatch, (unsigned long)e->swBuildNumber);
    }
    return s_imu_ids;
}

static const char *status_str(uint8_t status)
{
    switch (status)
    {
    case CAPTURE_OK: return "ok";
    case CAPTURE_TOO_SHORT: return "too_short";
    case CAPTURE_ARC_TOO_SMALL: return "arc_too_small";
    default: return "unknown";
    }
}

// One capture as a JSON document (format 2; tools/capture_server.py):
// firmware and IMU identity, the settings that shaped it, the wand's result
// and normalized spell, and the raw readings it came from. Sent to the
// data-collection server when it is set (collector_link.h), otherwise to the
// capture server on the local network.
static bool transmit_window(const GestureWindow *win, const char *host, uint16_t port)
{
    if (!wifi_mgr_is_connected())
    {
        ESP_LOGW(TAG, "Wi-Fi not connected; dropping capture window");
        return false;
    }
    wand_imu_ids_json();

    const bool to_collector = collector_link_enabled();
    int sock = -1;
    if (to_collector)
    {
        if (!collector_link_connected())
        {
            ESP_LOGW(TAG, "Data-collection server not connected; dropping capture window");
            return false;
        }
        if (!s_msg_buf)
            s_msg_buf = (char *)heap_caps_malloc(MSG_BUF_SIZE, MALLOC_CAP_SPIRAM);
        if (!s_msg_buf)
        {
            ESP_LOGE(TAG, "No memory for the capture");
            return false;
        }
    }
    else
    {
        sock = capture_connect(host, port);
        if (sock < 0)
            return false;
    }
    JsonOut o = {sock, 0, true, 0};

    const esp_app_desc_t *app = esp_app_get_description();
    char elf_sha[17];
    esp_app_get_elf_sha256(elf_sha, sizeof(elf_sha));
    wand_stats_t stats;
    wand_stats_get(&stats);
    static char settings[768];
    if (!gesture_capture_settings_json(settings, sizeof(settings)))
        settings[0] = '\0';

    out_printf(&o, "{\"format\":2,\"firmware\":\"%s\",\"elf_sha256\":\"%s\",\"device_id\":\"%s\",",
               app->version, elf_sha, wand_settings_get()->device_id);
    out_printf(&o, "\"imu\":%s,\"calibration\":{\"result\":\"%s\",\"accuracy\":%u},",
               s_imu_ids[0] ? s_imu_ids : "null", wand_stats_cal_result_str(stats.cal_result),
               (unsigned)stats.cal_accuracy);
    out_printf(&o, "\"settings\":{%s},", settings);
    out_printf(&o, "\"status\":\"%s\",\"cut_off\":%s,\"duration_ms\":%lu,\"total_arc_rad\":%.5f,\"rms_scale_rad\":%.5f,",
               status_str(win->status), win->cut_off ? "true" : "false", (unsigned long)win->duration_ms,
               (double)win->total_arc_rad, (double)win->rms_scale_rad);

    if (win->status == CAPTURE_OK)
    {
        out_printf(&o, "\"features_cols\":[\"x_norm\",\"z_norm\",\"dx\",\"dz\"],\"features\":[");
        for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
        {
            const GestureSample &g = win->samples[i];
            out_printf(&o, "%s[%.6f,%.6f,%.6f,%.6f]", i ? "," : "", (double)g.x_norm, (double)g.z_norm,
                       (double)g.dx, (double)g.dz);
        }
        out_printf(&o, "],");
    }
    else
    {
        out_printf(&o, "\"features\":null,");
    }

    // Raw readings: t in us from the first one.
    const int64_t t0 = win->raw_count ? win->raw[0].timestamp_us : 0;
    out_printf(&o, "\"onset_idx\":%u,\"norm_start\":%u,\"norm_count\":%u,\"t0_us\":%lld,",
               (unsigned)win->onset_idx, (unsigned)win->norm_start, (unsigned)win->norm_count, (long long)t0);
    out_printf(&o, "\"raw_cols\":[\"t_us\",\"ax\",\"ay\",\"az\",\"gx\",\"gy\",\"gz\",\"qw\",\"qx\",\"qy\",\"qz\","
                   "\"accuracy\",\"stability\",\"seq\"],\"raw\":[");
    for (int i = 0; i < win->raw_count; i++)
    {
        const RawImuSample &r = win->raw[i];
        out_printf(&o, "%s[%lld,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f,%.7f,%u,%u,%u]", i ? "," : "",
                   (long long)(r.timestamp_us - t0), (double)r.ax, (double)r.ay, (double)r.az, (double)r.gx,
                   (double)r.gy, (double)r.gz, (double)r.qw, (double)r.qx, (double)r.qy, (double)r.qz,
                   (unsigned)r.accuracy, (unsigned)r.stability, (unsigned)r.seq);
    }
    out_printf(&o, "]}\n");
    out_flush(&o);
    if (to_collector)
        return o.ok && collector_link_send_text(s_msg_buf, o.msg_len, 10000);
    close(sock);
    return o.ok;
}

static void wifi_capture_task(void *arg)
{
    // Capture server from the wand settings (setup portal / menuconfig default)
    const char *server_host = wand_settings_get()->cap_host;
    uint16_t server_port = (uint16_t)wand_settings_get()->cap_port;

    ESP_LOGI(TAG, "Entering wifi_capture_task (target=%s:%u); waiting for Wi-Fi...",
             server_host, (unsigned)server_port);

    while (!wifi_mgr_wait_connected(pdMS_TO_TICKS(5000)))
    {
        ESP_LOGI(TAG, "Waiting for Wi-Fi connection...");
    }
    ESP_LOGI(TAG, "Wi-Fi ready; listening on g_fusion_queue for normalized 2D spells");

    GestureWindow *win = NULL;
    for (;;)
    {
        if (xQueueReceive(g_fusion_queue, &win, portMAX_DELAY) == pdTRUE && win != NULL)
        {
            const bool spell = win->status == CAPTURE_OK;
            const bool cut_off = win->cut_off != 0;
            const unsigned raw_count = win->raw_count;
            bool ok = transmit_window(win, server_host, server_port);
            gesture_window_release(win);

            // Rejected captures already flashed red in gesture_task. A spell cut off by
            // the time limit is still sent (its readings are useful) but shows red: its
            // end is missing, so it didn't work as cast. (Capture builds show the
            // status lights, so the person recording sees what was kept.)
            if (ok)
            {
                ESP_LOGI(TAG, "Uploaded %s capture (%u raw readings) to %s",
                         !spell ? "rejected" : cut_off ? "cut-off spell" : "spell",
                         raw_count, collector_link_enabled() ? "the data-collection server" : server_host);
                if (spell)
                    spell_feedback_capture_delivered(!cut_off);
            }
            else if (spell)
            {
                spell_feedback_capture_delivered(false);
            }
        }
    }
}

void wifi_capture_task_start(void)
{
    xTaskCreatePinnedToCore(
        wifi_capture_task,
        TAG,
        CAPTURE_TASK_STACK,
        NULL,
        CAPTURE_TASK_PRIORITY,
        NULL,
        CAPTURE_TASK_CORE);
}
