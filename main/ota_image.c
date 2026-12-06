// Firmware image checks and the /version reply. See ota_image.h.
#include "ota_image.h"

#include <stdio.h>
#include <string.h>

oi_result_t oi_check_size(size_t image_len, size_t slot_size, char *msg, size_t msg_len)
{
    if (image_len == 0 || image_len > slot_size)
    {
        snprintf(msg, msg_len, "Image size %u doesn't fit the %u-byte slot", (unsigned)image_len,
                 (unsigned)slot_size);
        return OI_BAD_SIZE;
    }
    return OI_OK;
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Copies a fixed-size, possibly unterminated field.
static void copy_field(char out[OI_FIELD_LEN + 1], const uint8_t *field)
{
    size_t n = 0;
    while (n < OI_FIELD_LEN && field[n])
        n++;
    memcpy(out, field, n);
    out[n] = '\0';
}

oi_result_t oi_check_header(const uint8_t *buf, size_t have, const char *own_project,
                            char version_out[OI_FIELD_LEN + 1], char *msg, size_t msg_len)
{
    version_out[0] = '\0';
    if (!buf || have < OI_MIN_HEADER_BYTES)
    {
        snprintf(msg, msg_len, "Upload interrupted");
        return OI_TOO_SHORT;
    }
    if (buf[0] != OI_IMAGE_MAGIC || le32(buf + OI_APP_DESC_OFFSET) != OI_APP_DESC_MAGIC)
    {
        snprintf(msg, msg_len, "Not an ESP32 firmware image (send build/magic_wand.bin)");
        return OI_NOT_FIRMWARE;
    }
    char project[OI_FIELD_LEN + 1];
    copy_field(project, buf + OI_PROJECT_OFFSET);
    if (!own_project || strncmp(project, own_project, OI_FIELD_LEN) != 0)
    {
        snprintf(msg, msg_len, "Image is for project '%s', not this wand", project);
        return OI_WRONG_PROJECT;
    }
    copy_field(version_out, buf + OI_VERSION_OFFSET);
    return OI_OK;
}

// Appends s as a JSON string body (without quotes). Control characters are
// dropped. Returns false if it doesn't fit.
static bool put_escaped(char *buf, size_t len, size_t *pos, const char *s)
{
    for (; s && *s; s++)
    {
        unsigned char c = (unsigned char)*s;
        if (c < 0x20)
            continue;
        size_t need = (c == '"' || c == '\\') ? 2 : 1;
        if (*pos + need >= len)
            return false;
        if (need == 2)
            buf[(*pos)++] = '\\';
        buf[(*pos)++] = (char)c;
    }
    return true;
}

static bool put_raw(char *buf, size_t len, size_t *pos, const char *s)
{
    size_t n = strlen(s);
    if (*pos + n >= len)
        return false;
    memcpy(buf + *pos, s, n);
    *pos += n;
    return true;
}

size_t oi_version_json(char *buf, size_t len, const char *project, const char *version,
                       const char *partition, bool confirmed, const char *rolled_back)
{
    if (!buf || len == 0)
        return 0;
    size_t pos = 0;
    bool ok = put_raw(buf, len, &pos, "{\"project\":\"") && put_escaped(buf, len, &pos, project) &&
              put_raw(buf, len, &pos, "\",\"version\":\"") && put_escaped(buf, len, &pos, version) &&
              put_raw(buf, len, &pos, "\",\"partition\":\"") && put_escaped(buf, len, &pos, partition) &&
              put_raw(buf, len, &pos, confirmed ? "\",\"confirmed\":true" : "\",\"confirmed\":false") &&
              put_raw(buf, len, &pos, ",\"rolled_back\":\"") && put_escaped(buf, len, &pos, rolled_back) &&
              put_raw(buf, len, &pos, "\"}\n");
    if (!ok)
    {
        buf[0] = '\0';
        return 0;
    }
    buf[pos] = '\0';
    return pos;
}
