// Raw IMU stream for tuning the spell detector (see raw_stream.h).
#include "raw_stream.h"

#include "sdkconfig.h"

#if CONFIG_WAND_RAW_STREAM

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#include "collector_link.h"
#include "esp_heap_caps.h"
#include "freertos/idf_additions.h"
#include "gesture_task.h"
#include "wand_settings.h"
#include "wifi_capture_task.h"
#include "wifi_mgr.h"

static const char *TAG = "raw_stream";

#define STREAM_TASK_CORE     0
#define STREAM_TASK_PRIORITY 3
#define STREAM_TASK_STACK    (4 * 1024)
// 10 s of readings (in PSRAM): enough to ride out a slow internet link
#define STREAM_BUF_BYTES     (RAW_STREAM_RECORD_SIZE * 1000)
#define BATCH_MS             100 // To the data-collection server: ~10 readings per message

typedef struct __attribute__((packed))
{
    int64_t t_us;
    int64_t now_us;
    float ax, ay, az, gx, gy, gz, qw, qx, qy, qz;
    float energy;
    uint8_t accuracy, stability, seq, state;
} StreamRecord;
static_assert(sizeof(StreamRecord) == RAW_STREAM_RECORD_SIZE, "record layout");

static StreamBufferHandle_t s_buf;
static volatile int64_t s_until_us; // Stream until this esp_timer time; 0 = off
static volatile bool s_task_running;
static volatile uint32_t s_dropped;

static bool send_all(int sock, const void *data, size_t len)
{
    const char *p = (const char *)data;
    while (len)
    {
        const int n = send(sock, p, len, 0);
        if (n <= 0)
            return false;
        p += n;
        len -= (size_t)n;
    }
    return true;
}

// To the data-collection server (collector_link.h): batches of records as
// binary messages until the lease runs out. While the link is down, readings
// wait in the buffer (10 s) and go out when it reconnects; only what
// overflows the buffer is lost (counted in s_dropped).
static void stream_to_collector(void)
{
    static const char on[] = "{\"type\":\"stream\",\"on\":true}";
    xStreamBufferReset(s_buf);
    s_dropped = 0;
    bool announced = false; // "on" sent on the current connection
    ESP_LOGI(TAG, "Streaming raw IMU readings to the data-collection server");

    static uint8_t chunk[RAW_STREAM_RECORD_SIZE * 50];
    while (s_until_us && esp_timer_get_time() < s_until_us)
    {
        vTaskDelay(pdMS_TO_TICKS(BATCH_MS));
        if (!collector_link_connected())
        {
            announced = false; // Keep the readings until the link is back
            continue;
        }
        if (!announced && !(announced = collector_link_send_text(on, sizeof(on) - 1, 1000)))
            continue;
        size_t n;
        while ((n = xStreamBufferReceive(s_buf, chunk, sizeof(chunk), 0)) > 0)
        {
            if (!collector_link_send_bin(chunk, n, 2000))
            {
                s_dropped = s_dropped + n / RAW_STREAM_RECORD_SIZE;
                announced = false;
                break;
            }
        }
    }
    char off[64];
    const int len = snprintf(off, sizeof(off), "{\"type\":\"stream\",\"on\":false,\"dropped\":%lu}",
                             (unsigned long)s_dropped);
    collector_link_send_text(off, (size_t)len, 1000);
    ESP_LOGI(TAG, "Stream ended (%lu readings dropped)", (unsigned long)s_dropped);
    s_until_us = 0;
}

static void stream_task(void *arg)
{
    (void)arg;
    if (collector_link_enabled())
    {
        stream_to_collector();
        s_task_running = false;
        vTaskDelete(NULL);
        return;
    }
    const wand_settings_t *ws = wand_settings_get();
    const uint16_t port = (uint16_t)ws->cap_port;
    int sock = wifi_mgr_is_connected() ? capture_connect(ws->cap_host, port) : -1;
    if (sock < 0)
    {
        ESP_LOGW(TAG, "Can't reach %s:%u; not streaming", ws->cap_host, (unsigned)port);
        s_until_us = 0;
    }
    else
    {
        static char header[1024];
        int off = snprintf(header, sizeof(header), "{\"format\":1,\"record_size\":%d,\"settings\":{",
                           RAW_STREAM_RECORD_SIZE);
        off += (int)gesture_capture_settings_json(header + off, sizeof(header) - off - 4);
        off += snprintf(header + off, sizeof(header) - off, "}}\n");
        bool ok = send_all(sock, header, (size_t)off);
        xStreamBufferReset(s_buf);
        s_dropped = 0;
        ESP_LOGI(TAG, "Streaming raw IMU readings to %s:%u", ws->cap_host, (unsigned)port);

        static uint8_t chunk[RAW_STREAM_RECORD_SIZE * 25];
        while (ok && s_until_us && esp_timer_get_time() < s_until_us)
        {
            const size_t n = xStreamBufferReceive(s_buf, chunk, sizeof(chunk), pdMS_TO_TICKS(100));
            if (n)
                ok = send_all(sock, chunk, n);
        }
        ESP_LOGI(TAG, "Stream ended (%s, %lu readings dropped)", ok ? "time up or stopped" : "connection lost",
                 (unsigned long)s_dropped);
        s_until_us = 0;
        close(sock);
    }
    s_task_running = false;
    vTaskDelete(NULL);
}

void raw_stream_request(uint32_t seconds)
{
    if (!s_buf)
        s_buf = xStreamBufferCreateWithCaps(STREAM_BUF_BYTES, RAW_STREAM_RECORD_SIZE, MALLOC_CAP_SPIRAM);
    if (!s_buf)
        return;
    if (seconds == 0)
    {
        s_until_us = 0; // The task notices within 100 ms
        return;
    }
    s_until_us = esp_timer_get_time() + (int64_t)seconds * 1000000LL;
    if (!s_task_running)
    {
        s_task_running = true;
        if (xTaskCreatePinnedToCore(stream_task, TAG, STREAM_TASK_STACK, NULL, STREAM_TASK_PRIORITY, NULL,
                                    STREAM_TASK_CORE) != pdPASS)
        {
            s_task_running = false;
            s_until_us = 0;
        }
    }
}

bool raw_stream_active(void)
{
    return s_task_running;
}

void raw_stream_push(const RawImuSample *s, uint8_t state, float smoothed_energy, int64_t now_us)
{
    if (!s_task_running || !s_until_us || !s_buf)
        return;
    StreamRecord r = {};
    r.t_us = s->timestamp_us;
    r.now_us = now_us;
    r.ax = s->ax;
    r.ay = s->ay;
    r.az = s->az;
    r.gx = s->gx;
    r.gy = s->gy;
    r.gz = s->gz;
    r.qw = s->qw;
    r.qx = s->qx;
    r.qy = s->qy;
    r.qz = s->qz;
    r.energy = smoothed_energy;
    r.accuracy = s->accuracy;
    r.stability = s->stability;
    r.seq = s->seq;
    r.state = state;
    // Whole records only (a partial one would misalign the stream). The only writer, so this is safe.
    if (xStreamBufferSpacesAvailable(s_buf) < sizeof(r))
        s_dropped = s_dropped + 1;
    else
        xStreamBufferSend(s_buf, &r, sizeof(r), 0);
}

#else // !CONFIG_WAND_RAW_STREAM

void raw_stream_request(uint32_t seconds)
{
    (void)seconds;
}

bool raw_stream_active(void)
{
    return false;
}

void raw_stream_push(const RawImuSample *s, uint8_t state, float smoothed_energy, int64_t now_us)
{
    (void)s;
    (void)state;
    (void)smoothed_energy;
    (void)now_us;
}

#endif
