// Firmware updates over Wi-Fi by upload. See ota_update.h and docs/ota_updates.md.
#include "ota_update.h"
#include "ota_image.h"
#include "ha_task.h"
#include "wifi_mgr.h"

#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "ota";

#define UPLOAD_CHUNK       4096
// A new firmware has this long after boot to get back online before it is
// rolled back. Generous: the Wi-Fi supervisor may need a scan and a retry.
#define HEALTH_TIMEOUT_MS  (120 * 1000)

static bool s_require_mqtt = true;
static volatile bool s_busy = false;           // An upload is being written
static volatile bool s_pending_verify = false; // First boot of a new image, not confirmed yet
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

// =========================================================================
// First boot of a new firmware
// =========================================================================
// Confirms the new firmware once it is back online, otherwise reboots into the
// previous one. A crash before this point rolls back too: the bootloader treats
// any reset of an unconfirmed image as a failure.
static void verify_task(void *arg)
{
    (void)arg;
    const char *ver = esp_app_get_description()->version;
    ESP_LOGW(TAG, "New firmware %s: confirming once Wi-Fi%s connected (%d s)", ver,
             s_require_mqtt ? " and MQTT are" : " is", HEALTH_TIMEOUT_MS / 1000);
    int64_t deadline = esp_timer_get_time() + (int64_t)HEALTH_TIMEOUT_MS * 1000;
    while (esp_timer_get_time() < deadline)
    {
        if (wifi_mgr_is_connected() && (!s_require_mqtt || ha_task_is_connected()))
        {
            esp_ota_mark_app_valid_cancel_rollback();
            s_pending_verify = false;
            ESP_LOGI(TAG, "Firmware %s confirmed", ver);
            vTaskDelete(NULL);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGE(TAG, "Firmware %s didn't get back online; rolling back", ver);
    esp_ota_mark_app_invalid_rollback_and_reboot();
}

// The version in the other slot if it failed its first boot ("" if not).
static void failed_version(char *out, size_t len)
{
    out[0] = '\0';
    const esp_partition_t *inv = esp_ota_get_last_invalid_partition();
    esp_app_desc_t d;
    if (inv && esp_ota_get_partition_description(inv, &d) == ESP_OK &&
        strcmp(d.version, esp_app_get_description()->version) != 0)
        snprintf(out, len, "%s", d.version);
}

// =========================================================================
// Upload
// =========================================================================
// ota_image.h mirrors these layouts so its checks can be tested on a PC.
static_assert(sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t) == OI_APP_DESC_OFFSET,
              "app descriptor moved");
static_assert(offsetof(esp_app_desc_t, magic_word) == 0, "esp_app_desc_t layout changed");
static_assert(offsetof(esp_app_desc_t, version) == OI_DESC_VERSION_OFFSET, "esp_app_desc_t layout changed");
static_assert(offsetof(esp_app_desc_t, project_name) == OI_DESC_PROJECT_OFFSET, "esp_app_desc_t layout changed");
static_assert(sizeof(((esp_app_desc_t *)0)->version) == OI_FIELD_LEN, "esp_app_desc_t layout changed");
static_assert(sizeof(((esp_app_desc_t *)0)->project_name) == OI_FIELD_LEN, "esp_app_desc_t layout changed");
static_assert(ESP_IMAGE_HEADER_MAGIC == OI_IMAGE_MAGIC, "image magic changed");
static_assert(ESP_APP_DESC_MAGIC_WORD == OI_APP_DESC_MAGIC, "app descriptor magic changed");

static int recv_some(httpd_req_t *req, char *buf, size_t len)
{
    for (int tries = 0; tries < 3; tries++)
    {
        int r = httpd_req_recv(req, buf, len);
        if (r != HTTPD_SOCK_ERR_TIMEOUT)
            return r;
    }
    return -1;
}

// Streams the upload into the inactive slot. The header is checked before
// anything is erased, so a wrong file is refused without touching flash.
static esp_err_t receive_and_flash(httpd_req_t *req, char *msg, size_t msg_len)
{
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part)
    {
        snprintf(msg, msg_len, "No update slot (flash the two-slot partition table over USB once)");
        return ESP_ERR_NOT_FOUND;
    }
    if (oi_check_size(req->content_len, part->size, msg, msg_len) != OI_OK)
        return ESP_ERR_INVALID_SIZE;

    char *buf = (char *)malloc(UPLOAD_CHUNK);
    if (!buf)
        return ESP_ERR_NO_MEM;

    // Enough for the checks (and the whole app descriptor), but never more
    // than the upload, so a tiny wrong file is refused instead of waited on.
    size_t need = OI_APP_DESC_OFFSET + sizeof(esp_app_desc_t);
    if (need > req->content_len)
        need = req->content_len;
    size_t have = 0;
    while (have < need)
    {
        int r = recv_some(req, buf + have, need - have);
        if (r <= 0)
        {
            free(buf);
            snprintf(msg, msg_len, "Upload interrupted");
            return ESP_FAIL;
        }
        have += (size_t)r;
    }
    char version[OI_FIELD_LEN + 1];
    switch (oi_check_header((const uint8_t *)buf, have, esp_app_get_description()->project_name, version, msg,
                            msg_len))
    {
    case OI_OK:
        break;
    case OI_WRONG_PROJECT:
        free(buf);
        return ESP_ERR_INVALID_VERSION;
    default: // Too short for a firmware image, or wrong magic bytes
        free(buf);
        if (have < OI_MIN_HEADER_BYTES)
            snprintf(msg, msg_len, "Not an ESP32 firmware image (send build/magic_wand.bin)");
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGW(TAG, "Receiving firmware %s (%u bytes) into %s", version, (unsigned)req->content_len, part->label);
    esp_ota_handle_t oh = 0;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &oh);
    if (err == ESP_OK)
        err = esp_ota_write(oh, buf, have);
    size_t total = have;
    while (err == ESP_OK && total < req->content_len)
    {
        int r = recv_some(req, buf, UPLOAD_CHUNK);
        if (r <= 0)
        {
            err = ESP_FAIL;
            snprintf(msg, msg_len, "Upload interrupted");
            break;
        }
        err = esp_ota_write(oh, buf, (size_t)r);
        total += (size_t)r;
    }
    free(buf);

    if (err == ESP_OK)
    {
        err = esp_ota_end(oh); // Checks the image hash and signature
        if (err == ESP_ERR_OTA_VALIDATE_FAILED)
            snprintf(msg, msg_len, "Image rejected: corrupt, or not signed with this project's key");
    }
    else if (oh)
    {
        esp_ota_abort(oh);
    }
    if (err == ESP_OK)
        err = esp_ota_set_boot_partition(part);
    if (err == ESP_OK)
        snprintf(msg, msg_len, "Installed %s; the wand is restarting", version);
    else if (!msg[0])
        snprintf(msg, msg_len, "Install failed: %s", esp_err_to_name(err));
    return err;
}

static void restart_cb(void *arg)
{
    (void)arg;
    esp_restart();
}

esp_err_t ota_update_handle_upload(httpd_req_t *req)
{
    bool start = false;
    portENTER_CRITICAL(&s_mux);
    if (!s_busy)
        s_busy = start = true;
    portEXIT_CRITICAL(&s_mux);
    httpd_resp_set_type(req, "text/plain");
    if (!start)
    {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "An upload is already in progress\n");
    }

    char msg[128] = "";
    esp_err_t err = receive_and_flash(req, msg, sizeof(msg));
    strlcat(msg, "\n", sizeof(msg));
    if (err != ESP_OK)
    {
        s_busy = false;
        ESP_LOGE(TAG, "Upload failed: %s", msg);
        httpd_resp_set_status(req, err == ESP_ERR_NO_MEM ? "500 Internal Server Error" : "400 Bad Request");
        return httpd_resp_sendstr(req, msg);
    }

    ESP_LOGW(TAG, "%s", msg);
    httpd_resp_sendstr(req, msg);
    // Restart once the reply is out; s_busy stays set so the wand doesn't sleep first.
    esp_timer_handle_t t = NULL;
    esp_timer_create_args_t a = {};
    a.callback = restart_cb;
    a.name = "ota_restart";
    if (esp_timer_create(&a, &t) == ESP_OK)
        esp_timer_start_once(t, 1000 * 1000);
    return ESP_OK;
}

// =========================================================================
// Public API
// =========================================================================
void ota_update_start(bool require_mqtt)
{
    s_require_mqtt = require_mqtt;
    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running && esp_ota_get_state_partition(running, &state) == ESP_OK && state == ESP_OTA_IMG_PENDING_VERIFY)
        s_pending_verify = true;

    char failed[OI_FIELD_LEN + 1];
    failed_version(failed, sizeof(failed));
    ESP_LOGI(TAG, "Firmware %s running from %s%s%s%s", app->version, running ? running->label : "?",
             s_pending_verify ? " (first boot, unconfirmed)" : "", failed[0] ? "; rolled back from " : "", failed);

    if (s_pending_verify)
        xTaskCreatePinnedToCore(verify_task, "ota_verify", 6144, NULL, 3, NULL, 0);
}

bool ota_update_blocks_sleep(void) { return s_pending_verify || s_busy; }
bool ota_update_receiving(void) { return s_busy; }

size_t ota_update_version_json(char *buf, size_t len)
{
    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    char failed[OI_FIELD_LEN + 1];
    failed_version(failed, sizeof(failed));
    return oi_version_json(buf, len, app->project_name, app->version, running ? running->label : "?",
                           !s_pending_verify, failed);
}
