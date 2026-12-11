// Wand settings store. See wand_settings.h.
#include "wand_settings.h"
#include "settings_rules.h"

#include "esp_log.h"
#include "nvs.h"
#include "sdkconfig.h"
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "wand_settings";

#define NVS_NAMESPACE "wand_cfg"
#define VAL_MAX       128 // Longest value (MQTT URI) + NUL

// The menuconfig default must itself be usable, or a wand without saved
// settings would start a setup network nobody can join.
static_assert(sizeof(CONFIG_WAND_PORTAL_PASSWORD) - 1 >= 8 && sizeof(CONFIG_WAND_PORTAL_PASSWORD) - 1 <= 63,
              "CONFIG_WAND_PORTAL_PASSWORD must be 8-63 characters");

#ifdef CONFIG_WAND_WIFI_ALLOW_REBOOT
#define DEF_ALLOW_REBOOT 1
#else
#define DEF_ALLOW_REBOOT 0
#endif
#ifdef CONFIG_WAND_IMU_CAL_PROMPT
#define DEF_CAL_PROMPT 1
#else
#define DEF_CAL_PROMPT 0
#endif
#ifdef CONFIG_WAND_WEB_ON_USB
#define DEF_WEB_ON_USB 1
#else
#define DEF_WEB_ON_USB 0
#endif
#ifdef CONFIG_WAND_COLLECTOR_URL
#define DEF_COLLECTOR_URL CONFIG_WAND_COLLECTOR_URL
#else
#define DEF_COLLECTOR_URL ""
#endif

// =========================================================================
// Field table
// =========================================================================
enum FType : uint8_t
{
    F_TEXT,   // Shown in the form; empty = default
    F_SECRET, // Never shown; empty = keep the saved value
    F_INT,
    F_BOOL,
};

struct Field
{
    const char *key;   // NVS key and form field name (<= 15 chars)
    const char *label; // For error messages
    FType type;
    size_t off;
    size_t size;
    const char *def_str; // F_TEXT / F_SECRET default
    int32_t def_int;     // F_INT / F_BOOL default
    int32_t min, max;    // F_INT range
    bool (*valid)(const char *s);
};

static bool v_ssid(const char *s)
{
    size_t n = strlen(s);
    return n >= 1 && n <= 32;
}
static bool v_name(const char *s) { return sr_valid_text(s, 32, false); }
static bool v_user(const char *s) { return sr_valid_text(s, 63, true); }
static bool v_mqtt_pass(const char *s)
{
    if (strlen(s) > 63)
        return false;
    for (; *s; s++)
        if ((unsigned char)*s < 0x20 || (unsigned char)*s > 0x7E)
            return false;
    return true;
}
static bool v_ipv4_or_empty(const char *s) { return s[0] == '\0' || sr_valid_ipv4(s); }

#define MEMBER(m) offsetof(wand_settings_t, m), sizeof(wand_settings_t::m)
#define TEXT(key, label, m, def, fn)   {key, label, F_TEXT, MEMBER(m), def, 0, 0, 0, fn}
#define SECRET(key, label, m, def, fn) {key, label, F_SECRET, MEMBER(m), def, 0, 0, 0, fn}
#define INT(key, label, m, def, lo, hi) {key, label, F_INT, MEMBER(m), NULL, def, lo, hi, NULL}
#define BOOL(key, label, m, def)       {key, label, F_BOOL, MEMBER(m), NULL, def, 0, 1, NULL}

static const Field FIELDS[] = {
    TEXT("wifi_ssid", "Wi-Fi network name", wifi_ssid, CONFIG_WAND_WIFI_SSID, v_ssid),
    SECRET("wifi_pass", "Wi-Fi password (8-63 characters, or empty for an open network)", wifi_pass,
           CONFIG_WAND_WIFI_PASSWORD, sr_valid_wifi_pass),
    TEXT("hostname", "Hostname (1-32 of letters, digits and -)", hostname, CONFIG_WAND_HOSTNAME,
         sr_valid_hostname),
    TEXT("dev_id", "Device ID (1-32 of a-z, 0-9, _ and -)", device_id, CONFIG_WAND_DEVICE_ID, sr_valid_device_id),
    TEXT("dev_name", "Device name (1-32 characters, no quotes or backslashes)", device_name,
         CONFIG_WAND_DEVICE_NAME, v_name),
    TEXT("mqtt_uri", "MQTT broker URI (mqtt://host:port)", mqtt_uri, CONFIG_WAND_MQTT_URI, sr_valid_mqtt_uri),
    TEXT("mqtt_user", "MQTT username", mqtt_user, CONFIG_WAND_MQTT_USER, v_user),
    SECRET("mqtt_pass", "MQTT password (up to 63 characters)", mqtt_pass, CONFIG_WAND_MQTT_PASSWORD, v_mqtt_pass),
    SECRET("portal_pass", "Setup portal password (8-63 characters)", portal_pass, CONFIG_WAND_PORTAL_PASSWORD,
           sr_valid_wpa2_pass),
    INT("portal_to", "Portal timeout (minutes)", portal_timeout_min, CONFIG_WAND_PORTAL_TIMEOUT_MIN, 1, 60),
    INT("roam_rssi", "Roam threshold (dBm)", roam_rssi, CONFIG_WAND_WIFI_ROAM_RSSI, -90, -50),
    INT("roam_hyst", "Roam hysteresis (dB)", roam_hyst_db, CONFIG_WAND_WIFI_ROAM_HYSTERESIS_DB, 3, 20),
    INT("ip_to", "DHCP timeout (s)", ip_timeout_s, CONFIG_WAND_WIFI_IP_TIMEOUT_S, 3, 30),
    INT("backoff", "Maximum reconnect backoff (s)", max_backoff_s, CONFIG_WAND_WIFI_MAX_BACKOFF_S, 5, 600),
    BOOL("allow_rbt", "Allow repair reboot", allow_reboot, DEF_ALLOW_REBOOT),
    TEXT("static_ip", "Static IPv4", static_ip, "", v_ipv4_or_empty),
    TEXT("static_gw", "Static gateway", static_gw, "", v_ipv4_or_empty),
    TEXT("static_nm", "Static netmask", static_nm, "", v_ipv4_or_empty),
    TEXT("static_dns", "Static DNS", static_dns, "", v_ipv4_or_empty),
    BOOL("cal_prompt", "Calibration prompt", cal_prompt, DEF_CAL_PROMPT),
    TEXT("cap_host", "Capture server host", cap_host, CONFIG_WAND_CAPTURE_HOST, sr_valid_host),
    INT("cap_port", "Capture server port", cap_port, CONFIG_WAND_CAPTURE_PORT, 1, 65535),
    BOOL("web_usb", "Web access on USB power", web_on_usb, DEF_WEB_ON_USB),
#if CONFIG_WAND_COLLECTOR
    TEXT("col_url", "Data collection server (wss://host/wand)", col_url, DEF_COLLECTOR_URL, sr_valid_collector_url),
    SECRET("col_token", "Data collection wand token (24-80 characters)", col_token, "", sr_valid_collector_token),
#endif
};
#define FIELD_COUNT (sizeof(FIELDS) / sizeof(FIELDS[0]))

static wand_settings_t s_settings;
static bool s_loaded = false;

static const Field *find_field(const char *key)
{
    for (size_t i = 0; i < FIELD_COUNT; i++)
        if (strcmp(FIELDS[i].key, key) == 0)
            return &FIELDS[i];
    return NULL;
}

// =========================================================================
// Applying values to a settings struct
// =========================================================================
static void apply_default(const Field &f, wand_settings_t *s)
{
    uint8_t *p = (uint8_t *)s + f.off;
    switch (f.type)
    {
    case F_TEXT:
    case F_SECRET:
        snprintf((char *)p, f.size, "%s", f.def_str);
        break;
    case F_INT:
        *(int32_t *)p = f.def_int;
        break;
    case F_BOOL:
        *(bool *)p = f.def_int != 0;
        break;
    }
}

// Validates val for f and, if acceptable, stores it in s.
static bool apply_value(const Field &f, wand_settings_t *s, const char *val)
{
    uint8_t *p = (uint8_t *)s + f.off;
    switch (f.type)
    {
    case F_TEXT:
    case F_SECRET:
        if (strlen(val) >= f.size || (f.valid && !f.valid(val)))
            return false;
        snprintf((char *)p, f.size, "%s", val);
        return true;
    case F_INT:
    {
        int32_t v;
        if (!sr_parse_int(val, f.min, f.max, &v))
            return false;
        *(int32_t *)p = v;
        return true;
    }
    case F_BOOL:
        if (strcmp(val, "1") != 0 && strcmp(val, "0") != 0)
            return false;
        *(bool *)p = val[0] == '1';
        return true;
    }
    return false;
}

// Reads f's stored override as text. False if not stored (default in use).
static bool read_override(nvs_handle_t h, const Field &f, char *out, size_t len)
{
    out[0] = '\0';
    switch (f.type)
    {
    case F_TEXT:
    case F_SECRET:
    {
        size_t req = len;
        return nvs_get_str(h, f.key, out, &req) == ESP_OK;
    }
    case F_INT:
    {
        int32_t v;
        if (nvs_get_i32(h, f.key, &v) != ESP_OK)
            return false;
        snprintf(out, len, "%ld", (long)v);
        return true;
    }
    case F_BOOL:
    {
        uint8_t v;
        if (nvs_get_u8(h, f.key, &v) != ESP_OK)
            return false;
        snprintf(out, len, "%u", v ? 1u : 0u);
        return true;
    }
    }
    return false;
}

static void default_as_text(const Field &f, char *out, size_t len)
{
    if (f.type == F_TEXT || f.type == F_SECRET)
        snprintf(out, len, "%s", f.def_str);
    else
        snprintf(out, len, "%ld", (long)f.def_int);
}

// =========================================================================
// Load
// =========================================================================
void wand_settings_load(void)
{
    wand_settings_t s = {};
    for (size_t i = 0; i < FIELD_COUNT; i++)
        apply_default(FIELDS[i], &s);

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK)
    {
        char val[VAL_MAX];
        for (size_t i = 0; i < FIELD_COUNT; i++)
        {
            const Field &f = FIELDS[i];
            if (read_override(h, f, val, sizeof(val)) && !apply_value(f, &s, val))
            {
                ESP_LOGW(TAG, "Saved '%s' is invalid; using the default", f.key);
                apply_default(f, &s);
            }
        }
        nvs_close(h);
    }

    if (!sr_valid_static_ip_set(s.static_ip, s.static_gw, s.static_nm, s.static_dns))
    {
        ESP_LOGW(TAG, "Saved static IP settings are inconsistent; using DHCP");
        s.static_ip[0] = s.static_gw[0] = s.static_nm[0] = s.static_dns[0] = '\0';
    }
    if (!sr_valid_device_id(s.device_id))
        ESP_LOGE(TAG, "Device ID '%s' is invalid (menuconfig default?); MQTT topics may break", s.device_id);

    s_settings = s;
    s_loaded = true;
    ESP_LOGI(TAG, "Settings: ssid='%s' device_id=%s mqtt=%s static_ip=%s",
             s.wifi_ssid, s.device_id, s.mqtt_uri, s.static_ip[0] ? s.static_ip : "dhcp");
}

const wand_settings_t *wand_settings_get(void)
{
    if (!s_loaded)
        wand_settings_load();
    return &s_settings;
}

// =========================================================================
// Setup page: form JSON
// =========================================================================
struct JsonBuf
{
    char *buf;
    size_t len;
    size_t off;
    bool overflow;

    void raw(const char *s)
    {
        size_t n = strlen(s);
        if (off + n + 1 > len)
        {
            overflow = true;
            return;
        }
        memcpy(buf + off, s, n);
        off += n;
        buf[off] = '\0';
    }

    void str(const char *s) // Quoted and escaped; non-printable bytes dropped
    {
        raw("\"");
        char tmp[2] = {0, 0};
        for (; *s; s++)
        {
            unsigned char c = (unsigned char)*s;
            if (c == '"' || c == '\\')
                raw(c == '"' ? "\\\"" : "\\\\");
            else if (c >= 0x20 && c <= 0x7E)
            {
                tmp[0] = (char)c;
                raw(tmp);
            }
        }
        raw("\"");
    }
};

size_t wand_settings_form_json(char *buf, size_t len)
{
    if (!buf || len == 0)
        return 0;
    JsonBuf j = {buf, len, 0, false};
    buf[0] = '\0';

    nvs_handle_t h;
    bool have_nvs = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK;
    const wand_settings_t *cur = wand_settings_get();

    j.raw("{");
    char val[VAL_MAX], def[VAL_MAX];
    for (size_t i = 0; i < FIELD_COUNT; i++)
    {
        const Field &f = FIELDS[i];
        if (i)
            j.raw(",");
        j.str(f.key);
        j.raw(":{");
        if (f.type == F_SECRET)
        {
            // Only whether a password is in effect; never the password itself.
            const char *eff = (const char *)cur + f.off;
            j.raw(eff[0] ? "\"set\":true" : "\"set\":false");
        }
        else
        {
            if (!have_nvs || !read_override(h, f, val, sizeof(val)))
                val[0] = '\0';
            default_as_text(f, def, sizeof(def));
            j.raw("\"v\":");
            j.str(val);
            j.raw(",\"d\":");
            j.str(def);
            if (f.type == F_INT)
            {
                char range[40];
                snprintf(range, sizeof(range), ",\"min\":%ld,\"max\":%ld", (long)f.min, (long)f.max);
                j.raw(range);
            }
        }
        j.raw("}");
    }
    j.raw("}");

    if (have_nvs)
        nvs_close(h);
    return j.overflow ? 0 : j.off;
}

// =========================================================================
// Setup page: save
// =========================================================================
enum OpKind : uint8_t
{
    OP_NONE,  // Leave as is
    OP_SET,   // Store val
    OP_ERASE, // Remove the override (default applies)
};

struct Op
{
    OpKind kind;
    char val[VAL_MAX];
};

static esp_err_t write_op(nvs_handle_t h, const Field &f, const Op &op)
{
    if (op.kind == OP_ERASE)
    {
        esp_err_t e = nvs_erase_key(h, f.key);
        return e == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : e;
    }
    switch (f.type)
    {
    case F_TEXT:
    case F_SECRET:
        return nvs_set_str(h, f.key, op.val);
    case F_INT:
        return nvs_set_i32(h, f.key, (int32_t)strtol(op.val, NULL, 10));
    case F_BOOL:
        return nvs_set_u8(h, f.key, op.val[0] == '1' ? 1 : 0);
    }
    return ESP_ERR_INVALID_ARG;
}

esp_err_t wand_settings_save_form(wand_settings_lookup_t lookup, void *ctx,
                                  char *err, size_t err_len, bool *network_changed)
{
    if (network_changed)
        *network_changed = false;
    if (err && err_len)
        err[0] = '\0';

    Op *ops = (Op *)calloc(FIELD_COUNT, sizeof(Op));
    if (!ops)
        return ESP_ERR_NO_MEM;

    const wand_settings_t *cur = wand_settings_get();
    wand_settings_t next = *cur;
    esp_err_t result = ESP_OK;

    // 1. Validate each submitted field and work out the new values.
    for (size_t i = 0; i < FIELD_COUNT && result == ESP_OK; i++)
    {
        const Field &f = FIELDS[i];
        Op &op = ops[i];
        if (!lookup(f.key, op.val, sizeof(op.val), ctx))
            continue; // Not on the form: unchanged

        if (op.val[0] == '\0')
        {
            // Passwords are never shown, so a blank one means "keep".
            op.kind = (f.type == F_SECRET) ? OP_NONE : OP_ERASE;
            if (op.kind == OP_ERASE)
                apply_default(f, &next);
            continue;
        }
        op.kind = OP_SET;
        if (!apply_value(f, &next, op.val))
        {
            snprintf(err, err_len, "Invalid value for %s", f.label);
            result = ESP_ERR_INVALID_ARG;
        }
    }

    // 2. Rules that span fields.
    if (result == ESP_OK)
    {
        size_t pass_i = (size_t)(find_field("wifi_pass") - FIELDS);
        size_t mqtt_pass_i = (size_t)(find_field("mqtt_pass") - FIELDS);

        // A new network with a blank password is an open network, not "keep the
        // old network's password".
        if (strcmp(next.wifi_ssid, cur->wifi_ssid) != 0 && ops[pass_i].kind == OP_NONE)
        {
            ops[pass_i].kind = OP_SET;
            ops[pass_i].val[0] = '\0';
            next.wifi_pass[0] = '\0';
        }
        // Clearing the MQTT username also drops a saved MQTT password.
        if (next.mqtt_user[0] == '\0' && ops[mqtt_pass_i].kind == OP_NONE && cur->mqtt_user[0] != '\0')
        {
            ops[mqtt_pass_i].kind = OP_ERASE;
            apply_default(FIELDS[mqtt_pass_i], &next);
        }

        if (next.wifi_ssid[0] == '\0')
        {
            snprintf(err, err_len, "A Wi-Fi network name (SSID) is required");
            result = ESP_ERR_INVALID_ARG;
        }
        else if (!sr_valid_static_ip_set(next.static_ip, next.static_gw, next.static_nm, next.static_dns))
        {
            snprintf(err, err_len,
                     "Static IP needs a valid IP, gateway (in the same subnet) and netmask, or all empty for DHCP");
            result = ESP_ERR_INVALID_ARG;
        }
    }

    // 3. Store. Everything was validated first, so only a flash error can stop
    //    part-way; it is reported to the phone instead of rebooting.
    if (result == ESP_OK)
    {
        nvs_handle_t h;
        result = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
        if (result == ESP_OK)
        {
            for (size_t i = 0; i < FIELD_COUNT && result == ESP_OK; i++)
                if (ops[i].kind != OP_NONE)
                    result = write_op(h, FIELDS[i], ops[i]);
            if (result == ESP_OK)
                result = nvs_commit(h);
            nvs_close(h);
        }
        if (result != ESP_OK)
        {
            ESP_LOGE(TAG, "Saving settings failed: %s", esp_err_to_name(result));
            snprintf(err, err_len, "Saving settings failed (%s)", esp_err_to_name(result));
        }
    }

    if (result == ESP_OK && network_changed)
        *network_changed = strcmp(next.wifi_ssid, cur->wifi_ssid) != 0 ||
                           strcmp(next.wifi_pass, cur->wifi_pass) != 0;

    free(ops);
    return result;
}
