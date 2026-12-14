#include "ha_task.h"
#include "wifi_mgr.h"
#include "battery_fg.h"
#include "battery_state.h"
#include "boot_profile.h"
#include "wake_trace.h"
#include "power_log.h"
#include "led_status.h"
#include "spell_feedback.h"
#include "queues.h"
#include "data_types.h"
#include "gesture_task.h"
#include "wand_stats.h"
#include "wifi_policy.h"
#include "wand_settings.h"
#include "crash_report.h"
#include "crash_summary.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "mqtt_client.h"
#include "nvs.h"
#include "sdkconfig.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <inttypes.h>

// =========================================================================
// Task & MQTT Configuration
// =========================================================================
static const char *TAG = "ha_task";
#define HA_TASK_CORE             0
#define HA_TASK_PRIORITY         5
#define HA_TASK_STACK            (6 * 1024)

#define MQTT_CONNECTED_BIT       BIT0
#define MQTT_DISCOVERY_NEEDED    BIT1  // Connected: publish discovery if it changed
#define MQTT_SLEEP_REQ_BIT       BIT2
#define MQTT_SLEEP_DONE_BIT      BIT3
#define MQTT_PUBLISHED_BIT       BIT4
#define MQTT_DISCOVERY_FORCE     BIT5  // Home Assistant restarted: publish discovery regardless
#define DIAG_DIRTY_BIT           BIT6  // Something worth reporting changed

// Device identity. The device ID and name are wand settings (setup portal);
// the ID keys the topics, the MQTT client ID and the entity unique IDs.
#define DEVICE_MANUF             "PeartCraft"
#define DEVICE_MODEL             "Magic Wand v2 (OMGS3)"

#define TOPIC_HA_BIRTH           "homeassistant/status"
#define TOPIC_MAX                80

// Per-device topics wand/<device_id>/..., built once at start.
static char s_topic_spell[TOPIC_MAX];
static char s_topic_battery[TOPIC_MAX];
static char s_topic_status[TOPIC_MAX];
static char s_topic_diag[TOPIC_MAX];
static char s_topic_cmd[TOPIC_MAX];
static char s_topic_boot_profile[TOPIC_MAX];
static char s_topic_wake_trace[TOPIC_MAX];
static char s_topic_power[TOPIC_MAX];

// Command payloads (Home Assistant button entities publish these to wand/<id>/cmd)
#define CMD_CALIBRATE            "calibrate"
#define CMD_WIFI_SETUP           "wifi_setup"

// Battery and diagnostics are sent on connect, after spells, on notable Wi-Fi
// events and when USB power comes or goes; this period is only the fallback
// while continuously awake. On USB power it is shorter so "Time to full" and
// "Battery state" keep up while charging (the wand doesn't sleep on USB).
#define STATUS_PERIOD_MS         (5 * 60 * 1000)
#define STATUS_PERIOD_USB_MS     (60 * 1000)
// USB power has no interrupt, so it is polled (cheap on USB; the 60 s poll on
// battery matches wifi_mgr's).
#define USB_POLL_MS              5000
#define USB_POLL_BATTERY_MS      (60 * 1000)
// Bursts of Wi-Fi events (a roam, a repair) collapse into one diagnostics publish.
#define DIAG_MIN_INTERVAL_MS     2000

#define HA_NVS_NAMESPACE         "wand_ha"
#define HA_NVS_DISC_HASH         "disc_hash"
#define HA_NVS_DISC_ID           "disc_id"   // Device ID the retained discovery was published for

static esp_mqtt_client_handle_t s_mqtt_client = NULL;
static EventGroupHandle_t s_mqtt_events = NULL;
static volatile int s_last_qos1_msg_id = -1;

// USB power as last seen by ha_task, and when it was connected.
static bool s_usb_power = false;
static int64_t s_usb_since_us = 0;

// Wakes ha_task out of its queue wait. The task blocks on g_gesture_queue, so a
// GESTURE_NONE "sentinel" event is the cheapest wakeup that needs no polling.
static void ha_wake(void)
{
    if (!g_gesture_queue)
        return;
    GestureEvent sentinel = {};
    sentinel.gesture = GESTURE_NONE;
    xQueueSend(g_gesture_queue, &sentinel, 0); // Full queue: the task is awake anyway
}

// =========================================================================
// Home Assistant MQTT Discovery
// =========================================================================
// Discovery is retained on the broker, so it is only re-sent when its content
// changes (hash kept in NVS, e.g. after a firmware update) or when Home Assistant
// announces a restart. Most wakes then publish nothing but state.

// "device" block shared by every entity (built from the settings at start).
static char s_device_block[256];

static void build_identity(void)
{
    const wand_settings_t *cfg = wand_settings_get();
    snprintf(s_topic_spell, sizeof(s_topic_spell), "wand/%s/spell", cfg->device_id);
    snprintf(s_topic_battery, sizeof(s_topic_battery), "wand/%s/battery", cfg->device_id);
    snprintf(s_topic_status, sizeof(s_topic_status), "wand/%s/status", cfg->device_id);
    snprintf(s_topic_diag, sizeof(s_topic_diag), "wand/%s/diag", cfg->device_id);
    snprintf(s_topic_cmd, sizeof(s_topic_cmd), "wand/%s/cmd", cfg->device_id);
    snprintf(s_topic_boot_profile, sizeof(s_topic_boot_profile), "wand/%s/boot_profile", cfg->device_id);
    snprintf(s_topic_wake_trace, sizeof(s_topic_wake_trace), "wand/%s/wake_trace", cfg->device_id);
    snprintf(s_topic_power, sizeof(s_topic_power), "wand/%s/power", cfg->device_id);
    // device_name passed sr_valid_text (no quotes/backslashes), so it is JSON-safe.
    // sw_version is the running firmware (version.txt), so HA shows updates.
    snprintf(s_device_block, sizeof(s_device_block),
             "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"%s\",\"manufacturer\":\"" DEVICE_MANUF "\","
             "\"model\":\"" DEVICE_MODEL "\",\"sw_version\":\"%s\"}",
             cfg->device_id, cfg->device_name, esp_app_get_description()->version);
}

// One diagnostic entity read out of the wand/<id>/diag JSON.
typedef struct
{
    const char *component;   // "sensor" or "binary_sensor"
    const char *key;         // JSON key in the diag payload, and unique-ID suffix
    const char *name;
    const char *unit;        // NULL if none
    const char *dev_class;   // NULL if none
    const char *state_class; // NULL if none
    const char *icon;        // NULL if none
    bool primary;            // shown with the device's sensors, not under Diagnostic
    bool hidden;             // created disabled; enable it in Home Assistant when needed
} diag_entity_t;

static const diag_entity_t DIAG_ENTITIES[] = {
    // Wi-Fi
    {"sensor", "rssi", "WiFi RSSI", "dBm", "signal_strength", "measurement", NULL},
    {"sensor", "wifi_state", "WiFi state", NULL, NULL, NULL, "mdi:wifi-cog"},
    {"sensor", "bssid", "WiFi access point", NULL, NULL, NULL, "mdi:access-point"},
    {"sensor", "channel", "WiFi channel", NULL, NULL, NULL, "mdi:wifi"},
    {"sensor", "ip", "IP address", NULL, NULL, NULL, "mdi:ip-network"},
    {"sensor", "connect_ms", "WiFi connect time", "ms", "duration", "measurement", NULL},
    {"sensor", "reconnects", "WiFi reconnects", NULL, NULL, "total_increasing", "mdi:wifi-refresh"},
    {"sensor", "roams", "WiFi roams", NULL, NULL, "total_increasing", "mdi:wifi-arrow-left-right"},
    {"sensor", "wifi_restarts", "WiFi driver restarts", NULL, NULL, "total_increasing", "mdi:restart-alert"},
    {"sensor", "last_disc", "WiFi last disconnect", NULL, NULL, NULL, "mdi:wifi-off"},
    {"binary_sensor", "rebooted_for_repair", "Rebooted to repair WiFi", NULL, "problem", NULL, NULL},
    // Power
    {"sensor", "voltage", "Battery voltage", "V", "voltage", "measurement", NULL},
    {"sensor", "battery_state", "Battery state", NULL, NULL, NULL, "mdi:battery-charging", true},
    {"sensor", "time_to_full", "Time to full", "min", "duration", "measurement", "mdi:battery-clock", true},
    {"sensor", "charge_rate", "Battery charge/drain rate", "%/h", NULL, "measurement", "mdi:battery-sync", false, true},
    {"binary_sensor", "charging", "USB power", NULL, "plug", NULL, NULL},
    // System
    {"sensor", "uptime_s", "Uptime", "s", "duration", "measurement", NULL},
    {"sensor", "boots", "Boots", NULL, NULL, "total_increasing", "mdi:power"},
    {"sensor", "wakes", "Wakes", NULL, NULL, "total_increasing", "mdi:sleep-off"},
    {"sensor", "reset_reason", "Last reset reason", NULL, NULL, NULL, "mdi:restart"},
    {"sensor", "last_crash", "Last crash", NULL, NULL, NULL, "mdi:bug"},
    {"sensor", "min_free_heap", "Minimum free heap", "B", "data_size", "measurement", NULL},
    {"sensor", "led_driver", "LED driver", NULL, NULL, NULL, "mdi:led-on"},
    // IMU and spells
    {"sensor", "imu", "IMU", NULL, NULL, NULL, "mdi:axis-arrow-info"},
    {"sensor", "imu_accuracy", "IMU accuracy", NULL, NULL, "measurement", "mdi:axis-arrow"},
    {"sensor", "imu_errors", "IMU report timeouts", NULL, NULL, "total_increasing", "mdi:alert"},
    {"sensor", "cal_result", "IMU calibration", NULL, NULL, NULL, "mdi:compass-outline"},
    {"sensor", "spells_cast", "Spells cast", NULL, NULL, "total_increasing", "mdi:auto-fix"},
    {"sensor", "spells_rejected", "Spells rejected", NULL, NULL, "total_increasing", "mdi:close-circle-outline"},
};

typedef struct
{
    const char *key;
    const char *name;
    const char *payload;
    const char *icon;
} button_entity_t;

static const button_entity_t BUTTONS[] = {
    {"calibrate", "Calibrate IMU", CMD_CALIBRATE, "mdi:compass-outline"},
    {"wifi_setup", "Start WiFi setup", CMD_WIFI_SETUP, "mdi:wifi-cog"},
};

typedef void (*discovery_sink_t)(const char *topic, const char *payload, void *ctx);

// Builds every discovery message for device ID `id` and hands each to sink
// (hash, publish, or remove for a previous ID).
static void build_discovery(const char *id, discovery_sink_t sink, void *ctx)
{
    static char topic[128];
    static char payload[1024];
    char base[TOPIC_MAX];
    snprintf(base, sizeof(base), "wand/%s", id);

    // Spell event entity: an HA "event" fires automations even when the same spell repeats.
    // Its event types are every spell the firmware knows (data_types.h).
    char event_types[256];
    size_t et = 0;
    for (int g = GESTURE_NONE + 1; g < GESTURE_COUNT; g++)
    {
        const int n = snprintf(event_types + et, sizeof(event_types) - et, "%s\"%s\"",
                               et ? "," : "", gesture_type_to_string((GestureType)g));
        if (n < 0 || (size_t)n >= sizeof(event_types) - et)
            break; // Can't happen with the current spell names; never overflow if it ever does
        et += (size_t)n;
    }
    snprintf(topic, sizeof(topic), "homeassistant/event/%s/spell/config", id);
    snprintf(payload, sizeof(payload),
             "{\"name\":\"Spell\",\"state_topic\":\"%s/spell\","
             "\"json_attributes_topic\":\"%s/spell\","
             "\"event_types\":[%s],"
             "\"unique_id\":\"%s_spell\",\"icon\":\"mdi:auto-fix\",%s}",
             base, base, event_types, id, s_device_block);
    sink(topic, payload, ctx);

    // Battery percentage has its own retained topic (the main battery entity).
    snprintf(topic, sizeof(topic), "homeassistant/sensor/%s/battery/config", id);
    snprintf(payload, sizeof(payload),
             "{\"name\":\"Battery\",\"state_topic\":\"%s/battery\","
             "\"unit_of_measurement\":\"%%\",\"device_class\":\"battery\","
             "\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\","
             "\"unique_id\":\"%s_battery\",%s}",
             base, id, s_device_block);
    sink(topic, payload, ctx);

    for (size_t i = 0; i < sizeof(DIAG_ENTITIES) / sizeof(DIAG_ENTITIES[0]); i++)
    {
        const diag_entity_t *e = &DIAG_ENTITIES[i];
        bool binary = strcmp(e->component, "binary_sensor") == 0;
        char tmpl[96];
        if (binary)
            snprintf(tmpl, sizeof(tmpl), "{{ 'ON' if value_json.%s else 'OFF' }}", e->key);
        else
            snprintf(tmpl, sizeof(tmpl), "{{ value_json.%s }}", e->key);

        char extra[256] = "";
        size_t off = 0;
        if (e->unit)
            off += snprintf(extra + off, sizeof(extra) - off, "\"unit_of_measurement\":\"%s\",", e->unit);
        if (e->dev_class)
            off += snprintf(extra + off, sizeof(extra) - off, "\"device_class\":\"%s\",", e->dev_class);
        if (e->state_class)
            off += snprintf(extra + off, sizeof(extra) - off, "\"state_class\":\"%s\",", e->state_class);
        if (e->icon)
            off += snprintf(extra + off, sizeof(extra) - off, "\"icon\":\"%s\",", e->icon);
        if (!e->primary)
            off += snprintf(extra + off, sizeof(extra) - off, "\"entity_category\":\"diagnostic\",");
        if (e->hidden)
            off += snprintf(extra + off, sizeof(extra) - off, "\"enabled_by_default\":false,");

        snprintf(topic, sizeof(topic), "homeassistant/%s/%s/%s/config", e->component, id, e->key);
        snprintf(payload, sizeof(payload),
                 "{\"name\":\"%s\",\"state_topic\":\"%s/diag\",\"value_template\":\"%s\","
                 "%s\"unique_id\":\"%s_%s\",%s}",
                 e->name, base, tmpl, extra, id, e->key, s_device_block);
        sink(topic, payload, ctx);
    }

    // Buttons. QoS 1 + the wand's persistent MQTT session means a press while the
    // wand sleeps is delivered when it next wakes. Never retained, so a press
    // runs once.
    for (size_t i = 0; i < sizeof(BUTTONS) / sizeof(BUTTONS[0]); i++)
    {
        const button_entity_t *b = &BUTTONS[i];
        snprintf(topic, sizeof(topic), "homeassistant/button/%s/%s/config", id, b->key);
        snprintf(payload, sizeof(payload),
                 "{\"name\":\"%s\",\"command_topic\":\"%s/cmd\",\"payload_press\":\"%s\","
                 "\"qos\":1,\"retain\":false,\"entity_category\":\"config\",\"icon\":\"%s\","
                 "\"unique_id\":\"%s_%s\",%s}",
                 b->name, base, b->payload, b->icon, id, b->key, s_device_block);
        sink(topic, payload, ctx);
    }
}

// FNV-1a over every topic and payload: detects any change to the discovery set.
static void fnv1a(uint32_t *h, const char *s)
{
    for (; *s; s++)
        *h = (*h ^ (uint8_t)*s) * 16777619u;
}

static void hash_sink(const char *topic, const char *payload, void *ctx)
{
    uint32_t *h = (uint32_t *)ctx;
    fnv1a(h, topic);
    fnv1a(h, payload);
}

static void publish_sink(const char *topic, const char *payload, void *ctx)
{
    (void)ctx;
    esp_mqtt_client_publish(s_mqtt_client, topic, payload, 0, 1, true);
}

// An empty retained message deletes a retained topic, and for a discovery
// topic it also deletes the Home Assistant entity.
static void remove_sink(const char *topic, const char *payload, void *ctx)
{
    (void)payload;
    (void)ctx;
    esp_mqtt_client_publish(s_mqtt_client, topic, "", 0, 1, true);
}

// After the device ID was changed in the setup portal, removes the entities and
// retained state published under the old ID so Home Assistant isn't left with
// a stale copy of the wand.
static void remove_old_identity(const char *old_id)
{
    ESP_LOGI(TAG, "Device ID changed from '%s'; removing its Home Assistant entities", old_id);
    build_discovery(old_id, remove_sink, NULL);
    static const char *const STATE[] = {"battery", "diag", "status"};
    char topic[TOPIC_MAX];
    for (size_t i = 0; i < sizeof(STATE) / sizeof(STATE[0]); i++)
    {
        snprintf(topic, sizeof(topic), "wand/%s/%s", old_id, STATE[i]);
        esp_mqtt_client_publish(s_mqtt_client, topic, "", 0, 1, true);
    }
}

static void publish_discovery_if_needed(bool force)
{
    if (!s_mqtt_client)
        return;
    const char *id = wand_settings_get()->device_id;

    uint32_t stored_hash = 0;
    char stored_id[33] = "";
    nvs_handle_t nvs;
    if (nvs_open(HA_NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK)
    {
        size_t len = sizeof(stored_id);
        nvs_get_u32(nvs, HA_NVS_DISC_HASH, &stored_hash);
        if (nvs_get_str(nvs, HA_NVS_DISC_ID, stored_id, &len) != ESP_OK)
            stored_id[0] = '\0';
        nvs_close(nvs);
    }

    uint32_t hash = 2166136261u;
    build_discovery(id, hash_sink, &hash);
    if (!force && hash == stored_hash)
    {
        ESP_LOGD(TAG, "Discovery unchanged; not re-sent");
        return;
    }

    if (stored_id[0] && strcmp(stored_id, id) != 0)
        remove_old_identity(stored_id);

    build_discovery(id, publish_sink, NULL);
    if (nvs_open(HA_NVS_NAMESPACE, NVS_READWRITE, &nvs) == ESP_OK)
    {
        if (nvs_set_u32(nvs, HA_NVS_DISC_HASH, hash) == ESP_OK && nvs_set_str(nvs, HA_NVS_DISC_ID, id) == ESP_OK)
            nvs_commit(nvs);
        nvs_close(nvs);
    }
    ESP_LOGI(TAG, "Published Home Assistant discovery (%s)", force ? "HA restarted" : "content changed");
}

// =========================================================================
// State publishing
// =========================================================================
static int publish_battery(void)
{
    int battery = battery_fg_read_percent();
    if (battery < 0)
        return -1; // No fuel gauge (bench board)

    char buf[12];
    snprintf(buf, sizeof(buf), "%d", battery);
    xEventGroupClearBits(s_mqtt_events, MQTT_PUBLISHED_BIT);
    int msg_id = esp_mqtt_client_publish(s_mqtt_client, s_topic_battery, buf, 0, 1, true);
    if (msg_id > 0)
        s_last_qos1_msg_id = msg_id;

    return msg_id;
}

// One retained JSON document feeds every diagnostic entity, so a refresh costs
// one MQTT message, and Home Assistant shows the last values while the wand sleeps.
static int publish_diag(void)
{
    wifi_mgr_stats_t w;
    wifi_mgr_get_stats(&w);
    wand_stats_t st;
    wand_stats_get(&st);
    gesture_diag_t g;
    gesture_task_get_diag(&g);

    float volts = battery_fg_read_voltage();
    float crate = battery_fg_read_charge_rate();
    int percent = battery_fg_read_percent();
    uint32_t usb_secs = s_usb_power ? (uint32_t)((esp_timer_get_time() - s_usb_since_us) / 1000000LL) : 0;
    battery_state_t bstate = battery_state_classify(s_usb_power, percent, crate, usb_secs);
    int ttf = battery_time_to_full_min(bstate, percent, crate);
    char ttf_str[12];
    if (ttf >= 0)
        snprintf(ttf_str, sizeof(ttf_str), "%d", ttf);
    else
        snprintf(ttf_str, sizeof(ttf_str), "null");
    char volts_str[12], crate_str[12];
    if (volts > 0.0f)
        snprintf(volts_str, sizeof(volts_str), "%.3f", volts);
    else
        snprintf(volts_str, sizeof(volts_str), "null");
    if (!isnan(crate))
        snprintf(crate_str, sizeof(crate_str), "%.1f", crate);
    else
        snprintf(crate_str, sizeof(crate_str), "null");

    uint32_t restarts = w.repairs[WP_RUNG_WIFI_RESTART] + w.repairs[WP_RUNG_DRIVER_REINIT] +
                        w.repairs[WP_RUNG_REBOOT];
    char imu_acc[12];
    if (g.imu_accuracy >= 0)
        snprintf(imu_acc, sizeof(imu_acc), "%d", g.imu_accuracy);
    else
        snprintf(imu_acc, sizeof(imu_acc), "null");

    static char payload[1024 + CRASH_SUMMARY_MAX];
    snprintf(payload, sizeof(payload),
             "{\"rssi\":%d,\"wifi_state\":\"%s\",\"bssid\":\"%02x:%02x:%02x:%02x:%02x:%02x\","
             "\"channel\":%u,\"ip\":\"%s\",\"connect_ms\":%" PRIu32 ",\"reconnects\":%" PRIu32 ","
             "\"roams\":%" PRIu32 ",\"wifi_restarts\":%" PRIu32 ",\"last_disc\":\"%s\","
             "\"rebooted_for_repair\":%s,"
             "\"voltage\":%s,\"charge_rate\":%s,\"charging\":%s,"
             "\"battery_state\":\"%s\",\"time_to_full\":%s,"
             "\"uptime_s\":%" PRIu32 ",\"boots\":%" PRIu32 ",\"wakes\":%" PRIu32 ","
             "\"reset_reason\":\"%s\",\"last_crash\":\"%s\",\"min_free_heap\":%" PRIu32 ",\"led_driver\":\"%s\","
             "\"imu\":\"%s\",\"imu_accuracy\":%s,\"imu_errors\":%" PRIu32 ",\"cal_result\":\"%s\","
             "\"spells_cast\":%" PRIu32 ",\"spells_rejected\":%" PRIu32 "}",
             (int)w.rssi, w.state ? w.state : "unknown",
             w.bssid[0], w.bssid[1], w.bssid[2], w.bssid[3], w.bssid[4], w.bssid[5],
             (unsigned)w.channel, w.ip, w.connect_ms_last, w.reconnects,
             w.roams, restarts, w.last_disc_reason_str ? w.last_disc_reason_str : "none",
             w.rebooted_for_repair ? "true" : "false",
             volts_str, crate_str, s_usb_power ? "true" : "false",
             battery_state_name(bstate), ttf_str,
             (uint32_t)(esp_timer_get_time() / 1000000LL), st.boots, st.wakes,
             wand_stats_reset_reason_str(), crash_report_summary(), (uint32_t)esp_get_minimum_free_heap_size(),
             led_status_hw_state(),
             g.imu_state, imu_acc, g.imu_timeouts, wand_stats_cal_result_str(st.cal_result),
             st.spells_cast, st.spells_rejected);

    xEventGroupClearBits(s_mqtt_events, MQTT_PUBLISHED_BIT);
    int msg_id = esp_mqtt_client_publish(s_mqtt_client, s_topic_diag, payload, 0, 1, true);
    if (msg_id > 0)
        s_last_qos1_msg_id = msg_id;
    return msg_id;
}

// Battery + diagnostics. Returns the last QoS 1 message id (for the sleep flush).
static int publish_status(void)
{
    if (!s_mqtt_client || !(xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT))
        return -1;
    xEventGroupClearBits(s_mqtt_events, DIAG_DIRTY_BIT);
    publish_battery();
    return publish_diag();
}

static int ha_send_gesture(const GestureEvent *ev)
{
    if (!ev || ev->gesture == GESTURE_NONE || ev->gesture >= GESTURE_COUNT)
        return -1;

    // The spell may have been drawn while MQTT was still reconnecting after a wake.
    if (!(xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT))
    {
        ESP_LOGI(TAG, "Waiting briefly for MQTT connection before sending spell...");
        xEventGroupWaitBits(s_mqtt_events, MQTT_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(2500));
    }

    if (!s_mqtt_client || !(xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT))
    {
        ESP_LOGW(TAG, "MQTT offline; unable to dispatch spell '%s'",
                 gesture_type_to_string(ev->gesture));
        spell_feedback_unreachable();
        return -1;
    }

    const char *spell_name = gesture_type_to_string(ev->gesture);
    int battery = battery_fg_read_percent();
    int rssi = wifi_mgr_get_rssi();

    char payload[192];
    if (battery >= 0)
    {
        snprintf(payload, sizeof(payload),
                 "{\"event_type\":\"%s\",\"confidence\":%.3f,\"margin\":%.3f,\"battery\":%d,\"rssi\":%d}",
                 spell_name, ev->confidence, ev->margin, battery, rssi);
    }
    else
    {
        snprintf(payload, sizeof(payload),
                 "{\"event_type\":\"%s\",\"confidence\":%.3f,\"margin\":%.3f,\"rssi\":%d}",
                 spell_name, ev->confidence, ev->margin, rssi);
    }

    xEventGroupClearBits(s_mqtt_events, MQTT_PUBLISHED_BIT);
    int msg_id = esp_mqtt_client_publish(s_mqtt_client, s_topic_spell, payload, 0, 1, false);
    if (msg_id >= 0)
    {
        if (msg_id > 0)
            s_last_qos1_msg_id = msg_id;
        ESP_LOGI(TAG, "Dispatched HA spell event: %s (conf=%.2f, margin=%.2f)",
                 spell_name, ev->confidence, ev->margin);
        wand_stats_spell_cast(); // The spell's effect already played (inference_task)
    }
    else
    {
        ESP_LOGW(TAG, "Failed to publish spell event '%s'", spell_name);
        spell_feedback_unreachable();
    }
    return msg_id;
}

// =========================================================================
// MQTT Event Handler (runs in the MQTT client task)
// =========================================================================
static bool topic_is(const esp_mqtt_event_handle_t event, const char *topic)
{
    return event->topic_len == (int)strlen(topic) && strncmp(event->topic, topic, event->topic_len) == 0;
}

static bool data_is(const esp_mqtt_event_handle_t event, const char *text)
{
    return event->data_len == (int)strlen(text) && strncmp(event->data, text, event->data_len) == 0;
}

static void handle_command(const esp_mqtt_event_handle_t event)
{
    // Both actions only set a request flag / post an event, so they are safe here.
    if (data_is(event, CMD_CALIBRATE))
    {
        ESP_LOGI(TAG, "Home Assistant: calibrate IMU");
        gesture_task_request_calibration();
    }
    else if (data_is(event, CMD_WIFI_SETUP))
    {
        ESP_LOGI(TAG, "Home Assistant: open Wi-Fi setup portal");
        wifi_mgr_request_portal();
    }
#if CONFIG_WAND_SLEEP_TEST
    else if (event->data_len > 10 && event->data_len < 40 && strncmp(event->data, "sleep_test", 10) == 0)
    {
        // "sleep_test <seconds> [quiet] [motion]" (boot_profile.h); not shown in Home Assistant.
        char arg[40];
        memcpy(arg, event->data, event->data_len);
        arg[event->data_len] = '\0';
        unsigned secs = 0;
        if (sscanf(arg + 10, "%u", &secs) == 1 && secs >= 1 && secs <= 3600)
        {
            const bool quiet = strstr(arg, "quiet") != NULL;
            const bool motion = strstr(arg, "motion") != NULL;
            ESP_LOGI(TAG, "Sleep test: %u s%s%s", secs, quiet ? ", quiet" : "", motion ? ", motion wake on" : "");
            gesture_task_request_sleep_test(secs, quiet, motion);
        }
        else
        {
            ESP_LOGW(TAG, "Bad sleep_test command '%s'", arg);
        }
    }
#endif
    else
    {
        ESP_LOGW(TAG, "Unknown command '%.*s'", event->data_len, event->data);
    }
}

static void mqtt_event_handler(void *handler_args,
                               esp_event_base_t base,
                               int32_t event_id,
                               void *event_data)
{
    (void)handler_args;
    (void)base;
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch (event_id)
    {
    case MQTT_EVENT_CONNECTED:
        boot_profile_mark(BP_MQTT_UP);
        ESP_LOGI(TAG, "MQTT connected (session %s)", event->session_present ? "resumed" : "new");
        xEventGroupSetBits(s_mqtt_events, MQTT_CONNECTED_BIT | MQTT_DISCOVERY_NEEDED | DIAG_DIRTY_BIT);
        esp_mqtt_client_publish(s_mqtt_client, s_topic_status, "online", 0, 1, true);
        // Subscriptions survive in a resumed session; re-subscribing is harmless and
        // covers a broker that lost the session.
        esp_mqtt_client_subscribe(s_mqtt_client, TOPIC_HA_BIRTH, 0);
        esp_mqtt_client_subscribe(s_mqtt_client, s_topic_cmd, 1);
        ha_wake();
        break;

    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "MQTT disconnected");
        xEventGroupClearBits(s_mqtt_events, MQTT_CONNECTED_BIT);
        break;

    case MQTT_EVENT_PUBLISHED:
        if (event->msg_id == s_last_qos1_msg_id)
            xEventGroupSetBits(s_mqtt_events, MQTT_PUBLISHED_BIT);
        break;

    case MQTT_EVENT_DATA:
        if (topic_is(event, TOPIC_HA_BIRTH) && data_is(event, "online"))
        {
            ESP_LOGI(TAG, "Home Assistant restarted -> re-sending discovery");
            xEventGroupSetBits(s_mqtt_events, MQTT_DISCOVERY_FORCE | DIAG_DIRTY_BIT);
            ha_wake();
        }
        else if (topic_is(event, s_topic_cmd))
        {
            handle_command(event);
        }
        break;

    case MQTT_EVENT_ERROR:
        ESP_LOGW(TAG, "MQTT_EVENT_ERROR");
        break;

    default:
        break;
    }
}

static void mqtt_init(void)
{
    const wand_settings_t *ws = wand_settings_get();
    ESP_LOGI(TAG, "Initializing MQTT client -> %s (auth=%s, id=%s)",
             ws->mqtt_uri, ws->mqtt_user[0] ? "yes" : "anonymous", ws->device_id);

    esp_mqtt_client_config_t cfg = {};
    cfg.broker.address.uri = ws->mqtt_uri;
    // Fixed client ID + persistent session: the broker keeps the command
    // subscription and queues QoS 1 button presses while the wand sleeps.
    cfg.credentials.client_id = ws->device_id;
    cfg.session.disable_clean_session = true;
    cfg.session.keepalive = 120; // Longer keepalive reduces radio wakeups
    cfg.session.last_will.topic = s_topic_status;
    cfg.session.last_will.msg = "offline";
    cfg.session.last_will.qos = 1;
    cfg.session.last_will.retain = true;

    if (ws->mqtt_user[0] != '\0')
    {
        cfg.credentials.username = ws->mqtt_user;
        cfg.credentials.authentication.password = ws->mqtt_pass;
    }

    s_mqtt_client = esp_mqtt_client_init(&cfg);
    configASSERT(s_mqtt_client != NULL);

    // Handler registered before start so the first CONNECTED event is not missed
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(s_mqtt_client, MQTT_EVENT_ANY, mqtt_event_handler, NULL));
    ESP_ERROR_CHECK(esp_mqtt_client_start(s_mqtt_client));
}

static void perform_sleep_shutdown_in_owner_task(void)
{
    if (s_mqtt_client)
    {
        // Send any spells still queued, then a final status, before the radio goes off
        GestureEvent ev;
        while (xQueueReceive(g_gesture_queue, &ev, 0) == pdTRUE)
        {
            int msg_id = ha_send_gesture(&ev);
            if (msg_id > 0)
                xEventGroupWaitBits(s_mqtt_events, MQTT_PUBLISHED_BIT, pdTRUE, pdTRUE, pdMS_TO_TICKS(400));
        }

        if (xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT)
        {
            int msg_id = publish_status();
            if (msg_id > 0)
                xEventGroupWaitBits(s_mqtt_events, MQTT_PUBLISHED_BIT, pdTRUE, pdTRUE, pdMS_TO_TICKS(400));
        }

        esp_mqtt_client_disconnect(s_mqtt_client);
        esp_mqtt_client_stop(s_mqtt_client);
    }

    xEventGroupSetBits(s_mqtt_events, MQTT_SLEEP_DONE_BIT);
}

// =========================================================================
// Main HA Task
// =========================================================================
// Event-driven: blocks on g_gesture_queue until a spell, a wakeup sentinel
// (MQTT connect, HA restart, diagnostics change, sleep request) or the next
// fallback status time, so it adds no periodic wakeups to light sleep.
// Polls USB power. Returns true when it was plugged in or unplugged since the
// last call, and remembers when it was connected (for battery_state_classify()).
static bool update_usb_power(void)
{
    bool usb = battery_fg_is_vbus_present();
    if (usb == s_usb_power)
        return false;
    s_usb_power = usb;
    if (usb)
        s_usb_since_us = esp_timer_get_time();
    return true;
}

static void ha_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Entering ha_task; waiting for Wi-Fi IP...");
    battery_fg_init();

    while (!wifi_mgr_wait_connected(pdMS_TO_TICKS(500)))
    {
        if (xEventGroupGetBits(s_mqtt_events) & MQTT_SLEEP_REQ_BIT)
        {
            xEventGroupSetBits(s_mqtt_events, MQTT_SLEEP_DONE_BIT);
            vTaskDelete(NULL);
            return;
        }
    }

    s_usb_power = battery_fg_is_vbus_present();
    s_usb_since_us = esp_timer_get_time();
    mqtt_init();

    GestureEvent ev;
    TickType_t last_status_tick = xTaskGetTickCount();
    TickType_t last_diag_tick = 0;
    bool diag_ever = false;

    for (;;)
    {
        if (update_usb_power())
            xEventGroupSetBits(s_mqtt_events, DIAG_DIRTY_BIT); // Battery state changed
        const TickType_t period = pdMS_TO_TICKS(s_usb_power ? STATUS_PERIOD_USB_MS : STATUS_PERIOD_MS);

        EventBits_t bits = xEventGroupGetBits(s_mqtt_events);
        if (bits & MQTT_SLEEP_REQ_BIT)
        {
            perform_sleep_shutdown_in_owner_task();
            // Halt until deep sleep resets the chip (an aborted sleep restarts it).
            for (;;)
                vTaskDelay(pdMS_TO_TICKS(1000));
        }

        TickType_t now = xTaskGetTickCount();
        TickType_t wait = period;

        if (bits & MQTT_CONNECTED_BIT)
        {
            if (bits & (MQTT_DISCOVERY_NEEDED | MQTT_DISCOVERY_FORCE))
            {
                xEventGroupClearBits(s_mqtt_events, MQTT_DISCOVERY_NEEDED | MQTT_DISCOVERY_FORCE);
                publish_discovery_if_needed((bits & MQTT_DISCOVERY_FORCE) != 0);
            }

            static char boot_report[640];
            if (boot_profile_take_report(boot_report, sizeof(boot_report)))
                esp_mqtt_client_publish(s_mqtt_client, s_topic_boot_profile, boot_report, 0, 1, true);

            // Wake trace (wake_trace.h): ~17 KB in PSRAM, once after a pickup in development builds.
            if (char *wake_trace = wake_trace_take_report())
            {
                esp_mqtt_client_publish(s_mqtt_client, s_topic_wake_trace, wake_trace, 0, 1, true);
                heap_caps_free(wake_trace);
            }

            // Power log (power_log.h): new records come at boot, so about once per wake.
            // Typically ~2.5 KB; at most ~4 KB (24 sleep records, every number at full length).
            static char power_report[5120];
            if (power_log_changed())
            {
                const size_t n = power_log_json(power_report, sizeof(power_report));
                if (n)
                    esp_mqtt_client_publish(s_mqtt_client, s_topic_power, power_report, (int)n, 1, true);
            }

            bool period_due = (now - last_status_tick) >= period;
            bool diag_due = (bits & DIAG_DIRTY_BIT) &&
                            (!diag_ever || (now - last_diag_tick) >= pdMS_TO_TICKS(DIAG_MIN_INTERVAL_MS));
            if (period_due || diag_due)
            {
                publish_status();
                last_status_tick = last_diag_tick = now;
                diag_ever = true;
            }
            else if (bits & DIAG_DIRTY_BIT)
            {
                wait = pdMS_TO_TICKS(DIAG_MIN_INTERVAL_MS) - (now - last_diag_tick);
            }

            TickType_t elapsed = xTaskGetTickCount() - last_status_tick;
            TickType_t to_period = elapsed < period ? period - elapsed : 0;
            if (to_period < wait)
                wait = to_period;

            TickType_t usb_poll = pdMS_TO_TICKS(s_usb_power ? USB_POLL_MS : USB_POLL_BATTERY_MS);
            if (usb_poll < wait)
                wait = usb_poll;
        }
        else
        {
            wait = portMAX_DELAY; // MQTT connect posts a wakeup
        }

        if (xQueueReceive(g_gesture_queue, &ev, wait) == pdTRUE && ev.gesture != GESTURE_NONE)
        {
            ha_send_gesture(&ev);
            xEventGroupSetBits(s_mqtt_events, DIAG_DIRTY_BIT); // Battery + spell counter
        }
    }
}

void ha_task_notify_diag_changed(void)
{
    if (!s_mqtt_events)
        return;
    xEventGroupSetBits(s_mqtt_events, DIAG_DIRTY_BIT);
    ha_wake();
}

bool ha_task_is_connected(void)
{
    return s_mqtt_events && (xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT);
}

void ha_task_prepare_sleep(TickType_t timeout_ticks)
{
    if (!s_mqtt_events)
        return;

    // Shutdown runs in ha_task (it owns the MQTT client); wait for its QoS 1 flush.
    xEventGroupClearBits(s_mqtt_events, MQTT_SLEEP_DONE_BIT);
    xEventGroupSetBits(s_mqtt_events, MQTT_SLEEP_REQ_BIT);
    ha_wake();
    xEventGroupWaitBits(s_mqtt_events, MQTT_SLEEP_DONE_BIT, pdFALSE, pdTRUE, timeout_ticks);
}

void ha_task_start(void)
{
    s_mqtt_events = xEventGroupCreate();
    configASSERT(s_mqtt_events != NULL);
    build_identity();

    // Roams, repairs and portal changes refresh the diagnostics.
    wifi_mgr_set_change_callback(ha_task_notify_diag_changed);

    xTaskCreatePinnedToCore(ha_task, TAG, HA_TASK_STACK, NULL, HA_TASK_PRIORITY, NULL, HA_TASK_CORE);
}
