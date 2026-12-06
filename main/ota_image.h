#pragma once

// =========================================================================
// Firmware image checks and the /version reply
//
// What: the decisions ota_update.cpp makes about an uploaded firmware image
// before it touches flash (does it fit a slot, is it an ESP32 app image, was it
// built for this project) and the JSON that /version returns.
// Why separate: free of ESP-IDF calls, so it is unit-tested on a PC
// (test/test_ota_image_host.c). The layout constants mirror ESP-IDF's
// esp_image_header_t / esp_app_desc_t; ota_update.cpp static_asserts they
// match, so an IDF change breaks the build instead of the checks.
// tools/upload_firmware.ps1 reads the version at OI_VERSION_OFFSET too.
// =========================================================================

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OI_IMAGE_MAGIC          0xE9u        // esp_image_header_t.magic
#define OI_APP_DESC_MAGIC       0xABCD5432u  // esp_app_desc_t.magic_word
#define OI_APP_DESC_OFFSET      32u          // image header (24) + first segment header (8)
#define OI_DESC_VERSION_OFFSET  16u          // esp_app_desc_t.version
#define OI_DESC_PROJECT_OFFSET  48u          // esp_app_desc_t.project_name
#define OI_FIELD_LEN            32u          // version / project_name size
#define OI_VERSION_OFFSET       (OI_APP_DESC_OFFSET + OI_DESC_VERSION_OFFSET) // 48 in the file
#define OI_PROJECT_OFFSET       (OI_APP_DESC_OFFSET + OI_DESC_PROJECT_OFFSET) // 80 in the file
#define OI_MIN_HEADER_BYTES     (OI_PROJECT_OFFSET + OI_FIELD_LEN)            // Bytes the checks read

typedef enum
{
    OI_OK = 0,
    OI_BAD_SIZE,      // Empty, or larger than the update slot
    OI_TOO_SHORT,     // Fewer than OI_MIN_HEADER_BYTES available
    OI_NOT_FIRMWARE,  // Wrong magic bytes: not an ESP32 app image
    OI_WRONG_PROJECT, // A valid image, built from another project
} oi_result_t;

// Does an upload of image_len bytes fit a slot of slot_size bytes? On failure
// writes the reply text into msg.
oi_result_t oi_check_size(size_t image_len, size_t slot_size, char *msg, size_t msg_len);

// Checks the start of an upload (have bytes in buf) before anything is erased.
// On success copies the image's version (NUL-terminated) into version_out; on
// failure writes the reply text into msg.
oi_result_t oi_check_header(const uint8_t *buf, size_t have, const char *own_project,
                            char version_out[OI_FIELD_LEN + 1], char *msg, size_t msg_len);

// The /version reply, one line of JSON ending in '\n':
//   {"project":"...","version":"...","partition":"...","confirmed":true,"rolled_back":"..."}
// Strings are JSON-escaped. Returns the length, or 0 if buf is too small.
size_t oi_version_json(char *buf, size_t len, const char *project, const char *version,
                       const char *partition, bool confirmed, const char *rolled_back);

#ifdef __cplusplus
}
#endif
