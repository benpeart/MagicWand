#define LOG_LOCAL_LEVEL ESP_LOG_INFO

#include "wifi_capture_task.h"
#include "wifi_mgr.h"
#include "wand_settings.h"
#include "led_status.h"
#include "queues.h"
#include "data_types.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include <fcntl.h>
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

// Entire 64-row 4-channel CSV + metadata header fits easily in ~3.5 KB
#define TX_BUF_SIZE           4096
static char s_tx_buf[TX_BUF_SIZE];

static int connect_to_server(const char *host, uint16_t port)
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

static bool transmit_window(const GestureWindow *win, const char *host, uint16_t port)
{
    if (!wifi_mgr_is_connected())
    {
        ESP_LOGW(TAG, "Wi-Fi not connected; dropping capture window");
        return false;
    }

    int off = snprintf(s_tx_buf, TX_BUF_SIZE,
                       "# duration_ms=%" PRIu32 ",total_arc_rad=%.4f,rms_scale_rad=%.4f\n"
                       "idx,x_norm,z_norm,dx,dz\n",
                       win->duration_ms, win->total_arc_rad, win->rms_scale_rad);
    if (off < 0 || off >= TX_BUF_SIZE)
        return false;

    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
    {
        const GestureSample &g = win->samples[i];
        int n = snprintf(s_tx_buf + off, TX_BUF_SIZE - off,
                         "%d,%.5f,%.5f,%.5f,%.5f\n",
                         i, g.x_norm, g.z_norm, g.dx, g.dz);
        if (n < 0 || (off + n) >= TX_BUF_SIZE)
        {
            ESP_LOGE(TAG, "TX buffer overflow formatting sample %d", i);
            return false;
        }
        off += n;
    }

    int sock = connect_to_server(host, port);
    if (sock < 0)
        return false;

    bool ok = send_all(sock, s_tx_buf, (size_t)off);
    close(sock);
    return ok;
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
            bool ok = transmit_window(win, server_host, server_port);
            gesture_window_release(win);

            if (ok)
            {
                ESP_LOGI(TAG, "Uploaded 64-pt normalized spell to %s:%u",
                         server_host, (unsigned)server_port);
                led_status_flash(WAND_LED_SPELL_OK, 400);
            }
            else
            {
                led_status_flash(WAND_LED_SPELL_REJECT, 500);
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
