// Firmware updates over Wi-Fi by upload.
//
// Why: the wand is sealed in its handle, so updates come over Wi-Fi instead of
// USB. You send build/magic_wand.bin from the wand's web page or a one-line
// POST from the PC (tools/upload_firmware.ps1); there is nothing to host and no
// router setup.
//
// What it guarantees:
//   - The image goes into the slot that isn't running, so a failed or cut-off
//     upload leaves the current firmware untouched.
//   - Only images built for this project and signed with this project's key
//     are installed.
//   - A new firmware must reach Wi-Fi (and MQTT, in live mode) within 2 minutes
//     of its first boot, or the bootloader returns to the previous one.
// The web server, page and password check live in wifi_mgr.cpp.
// See docs/ota_updates.md.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

// Call after wifi_mgr_init(). On the first boot of a new firmware, confirms it
// once it is online or rolls it back. require_mqtt: MQTT must connect too.
void ota_update_start(bool require_mqtt);

// True while an upload is being written or a new firmware is still unconfirmed
// (sleeping then would reset the chip, which rolls it back).
bool ota_update_blocks_sleep(void);

// True while an upload is being written to flash. The writes stall the IMU
// readings, and what comes through looks like motion (gesture_task ignores it).
bool ota_update_receiving(void);

// POST /update body = firmware image. Installs it and restarts the wand.
// The caller has already checked the password.
esp_err_t ota_update_handle_upload(httpd_req_t *req);

// What's running, as JSON: project, version, slot, whether it is confirmed, and
// the version that last failed its first boot ("" if none).
size_t ota_update_version_json(char *buf, size_t len);

#ifdef __cplusplus
}
#endif
