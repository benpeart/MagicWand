#include "ha_task.h"
#include "wifi_mgr.h"
#include "battery_fg.h"
#include "led_status.h"
#include "queues.h"
#include "data_types.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "mqtt_client.h"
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
#define MQTT_DISCOVERY_NEEDED    BIT1
#define MQTT_SLEEP_REQ_BIT       BIT2
#define MQTT_SLEEP_DONE_BIT      BIT3
#define MQTT_PUBLISHED_BIT       BIT4

// Device identity
#define DEVICE_ID                "magic_wand_001"
#define DEVICE_NAME              "Magic Wand"
#define DEVICE_MANUF             "Ben"
#define DEVICE_MODEL             "Gesture Wand v2 (OMGS3)"
#define DEVICE_SW                "2.1.0"

// Topics
#define TOPIC_SPELL_EVENT        "wand/spell"
#define TOPIC_BATTERY            "wand/battery"
#define TOPIC_RSSI               "wand/rssi"
#define TOPIC_AVAILABILITY       "wand/status"
#define TOPIC_HA_BIRTH           "homeassistant/status"

// Home Assistant MQTT Discovery topics
#define DISCOVERY_SPELL_EVENT    "homeassistant/event/" DEVICE_ID "/spell/config"
#define DISCOVERY_BATTERY        "homeassistant/sensor/" DEVICE_ID "/battery/config"
#define DISCOVERY_RSSI           "homeassistant/sensor/" DEVICE_ID "/rssi/config"

// Power-optimized status interval (5 minutes max while continuously awake;
// battery & RSSI are also sent once on wake and piggybacked with spells)
#define STATUS_PERIOD_MS         (5 * 60 * 1000)
#define LOW_BATTERY_THRESH_PCT   15

static esp_mqtt_client_handle_t s_mqtt_client = NULL;
static EventGroupHandle_t s_mqtt_events = NULL;
static volatile int s_last_qos1_msg_id = -1;

// =========================================================================
// Battery Reader (OMGS3 MAX17048G+T10 I2C Fuel Gauge on IO8/IO9)
// =========================================================================
static int read_battery_percent(void)
{
    int pct = battery_fg_read_percent();
    if (pct < 0)
    {
        // Fuel gauge unavailable (e.g., bench testing without OMGS3); report -1 so callers can handle gracefully
        return -1;
    }
    return pct;
}

// =========================================================================
// MQTT Discovery Publishing (Uses HA `event` entity for repeat-safe spells)
// =========================================================================
static void publish_discovery(void)
{
    if (!s_mqtt_client)
        return;

    // Large static buffer off task stack (accommodates full 10-spell event_types array)
    static char payload[1536];

    static const char *DEVICE_BLOCK =
        "\"device\":{"
        "\"identifiers\":[\"" DEVICE_ID "\"],"
        "\"name\":\"" DEVICE_NAME "\","
        "\"manufacturer\":\"" DEVICE_MANUF "\","
        "\"model\":\"" DEVICE_MODEL "\","
        "\"sw_version\":\"" DEVICE_SW "\""
        "}";

    // 1. Spell Event entity (triggers HA automations even when the same spell is cast twice)
    snprintf(payload, sizeof(payload),
             "{"
             "\"name\":\"Spell\","
             "\"state_topic\":\"%s\","
             "\"json_attributes_topic\":\"%s\","
             "\"event_types\":["
             "\"lumos\",\"nox\",\"avada_kedavra\",\"arresto_momentum\","
             "\"aparecium\",\"expecto_patronum\",\"wingardium_leviosa\","
             "\"expelliarmus\",\"riddikulus\",\"morsmorde\""
             "],"
             "\"unique_id\":\"" DEVICE_ID "_spell\","
             "\"icon\":\"mdi:auto-fix\","
             "%s"
             "}",
             TOPIC_SPELL_EVENT, TOPIC_SPELL_EVENT, DEVICE_BLOCK);
    esp_mqtt_client_publish(s_mqtt_client, DISCOVERY_SPELL_EVENT, payload, 0, 1, true);

    // 2. Battery sensor
    snprintf(payload, sizeof(payload),
             "{"
             "\"name\":\"Battery\","
             "\"state_topic\":\"%s\","
             "\"unit_of_measurement\":\"%%\","
             "\"device_class\":\"battery\","
             "\"state_class\":\"measurement\","
             "\"entity_category\":\"diagnostic\","
             "\"unique_id\":\"" DEVICE_ID "_battery\","
             "%s"
             "}",
             TOPIC_BATTERY, DEVICE_BLOCK);
    esp_mqtt_client_publish(s_mqtt_client, DISCOVERY_BATTERY, payload, 0, 1, true);

    // 3. Wi-Fi RSSI sensor
    snprintf(payload, sizeof(payload),
             "{"
             "\"name\":\"WiFi RSSI\","
             "\"state_topic\":\"%s\","
             "\"unit_of_measurement\":\"dBm\","
             "\"device_class\":\"signal_strength\","
             "\"state_class\":\"measurement\","
             "\"entity_category\":\"diagnostic\","
             "\"unique_id\":\"" DEVICE_ID "_rssi\","
             "%s"
             "}",
             TOPIC_RSSI, DEVICE_BLOCK);
    esp_mqtt_client_publish(s_mqtt_client, DISCOVERY_RSSI, payload, 0, 1, true);

    ESP_LOGI(TAG, "Published Home Assistant MQTT Discovery payloads");
}

static int publish_status(void)
{
    if (!s_mqtt_client || !(xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT))
        return -1;

    int battery = read_battery_percent();
    int rssi = wifi_mgr_get_rssi();
    int msg_id = -1;

    char buf[16];
    if (battery >= 0)
    {
        snprintf(buf, sizeof(buf), "%d", battery);
        xEventGroupClearBits(s_mqtt_events, MQTT_PUBLISHED_BIT);
        msg_id = esp_mqtt_client_publish(s_mqtt_client, TOPIC_BATTERY, buf, 0, 1, true);
        if (msg_id > 0)
            s_last_qos1_msg_id = msg_id;

        if (battery <= LOW_BATTERY_THRESH_PCT && !battery_fg_is_vbus_present())
        {
            led_status_flash(WAND_LED_LOW_BATTERY, 900);
        }
    }

    snprintf(buf, sizeof(buf), "%d", rssi);
    esp_mqtt_client_publish(s_mqtt_client, TOPIC_RSSI, buf, 0, 0, false);

    return msg_id;
}

static int ha_send_gesture(const GestureEvent *ev)
{
    if (!ev || ev->gesture == GESTURE_NONE || ev->gesture >= GESTURE_COUNT)
        return -1;

    // Wait briefly if MQTT is still finishing fast wake reconnect while spell was drawn
    if (!(xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT))
    {
        ESP_LOGI(TAG, "Waiting briefly for MQTT connection before sending spell...");
        xEventGroupWaitBits(s_mqtt_events, MQTT_CONNECTED_BIT, pdFALSE, pdTRUE, pdMS_TO_TICKS(2500));
    }

    if (!s_mqtt_client || !(xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT))
    {
        ESP_LOGW(TAG, "MQTT offline; unable to dispatch spell '%s'",
                 gesture_type_to_string(ev->gesture));
        led_status_flash(WAND_LED_SPELL_REJECT, 500);
        return -1;
    }

    const char *spell_name = gesture_type_to_string(ev->gesture);
    int battery = read_battery_percent();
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
    int msg_id = esp_mqtt_client_publish(s_mqtt_client, TOPIC_SPELL_EVENT, payload, 0, 1, false);
    if (msg_id >= 0)
    {
        if (msg_id > 0)
            s_last_qos1_msg_id = msg_id;
        ESP_LOGI(TAG, "Dispatched HA spell event: %s (conf=%.2f, margin=%.2f)",
                 spell_name, ev->confidence, ev->margin);
        led_status_flash(WAND_LED_SPELL_OK, 500);
    }
    else
    {
        ESP_LOGW(TAG, "Failed to publish spell event '%s'", spell_name);
        led_status_flash(WAND_LED_SPELL_REJECT, 500);
    }
    return msg_id;
}

// =========================================================================
// MQTT Event Handler
// =========================================================================
static void mqtt_event_handler(void *handler_args,
                               esp_event_base_t base,
                               int32_t event_id,
                               void *event_data)
{
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch (event_id)
    {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT connected");
        xEventGroupSetBits(s_mqtt_events, MQTT_CONNECTED_BIT | MQTT_DISCOVERY_NEEDED);
        esp_mqtt_client_publish(s_mqtt_client, TOPIC_AVAILABILITY, "online", 0, 1, true);
        esp_mqtt_client_subscribe(s_mqtt_client, TOPIC_HA_BIRTH, 0);
        break;

    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "MQTT disconnected");
        xEventGroupClearBits(s_mqtt_events, MQTT_CONNECTED_BIT);
        break;

    case MQTT_EVENT_PUBLISHED:
        if (event->msg_id == s_last_qos1_msg_id)
        {
            xEventGroupSetBits(s_mqtt_events, MQTT_PUBLISHED_BIT);
        }
        break;

    case MQTT_EVENT_DATA:
        // Re-publish discovery automatically whenever Home Assistant restarts
        if (event->topic_len == (int)strlen(TOPIC_HA_BIRTH) &&
            strncmp(event->topic, TOPIC_HA_BIRTH, event->topic_len) == 0 &&
            event->data_len >= 6 &&
            strncmp(event->data, "online", 6) == 0)
        {
            ESP_LOGI(TAG, "Home Assistant birth message received -> scheduling discovery republish");
            xEventGroupSetBits(s_mqtt_events, MQTT_DISCOVERY_NEEDED);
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
    static char broker_uri[128];
    static char mqtt_user[64];
    static char mqtt_pass[64];

    wifi_mgr_get_mqtt_uri(broker_uri, sizeof(broker_uri));
    wifi_mgr_get_mqtt_credentials(mqtt_user, sizeof(mqtt_user), mqtt_pass, sizeof(mqtt_pass));
    ESP_LOGI(TAG, "Initializing MQTT client -> %s (auth=%s)",
             broker_uri, mqtt_user[0] ? "yes" : "anonymous");

    esp_mqtt_client_config_t cfg = {};
    cfg.broker.address.uri = broker_uri;
    cfg.session.keepalive = 120; // Longer keepalive reduces radio wakeups
    cfg.session.last_will.topic = TOPIC_AVAILABILITY;
    cfg.session.last_will.msg = "offline";
    cfg.session.last_will.qos = 1;
    cfg.session.last_will.retain = true;

    if (mqtt_user[0] != '\0')
    {
        cfg.credentials.username = mqtt_user;
        cfg.credentials.authentication.password = mqtt_pass;
    }

    s_mqtt_client = esp_mqtt_client_init(&cfg);
    configASSERT(s_mqtt_client != NULL);

    // Register event handler BEFORE starting client (fixes boot-loop double-start bug)
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(
        s_mqtt_client,
        MQTT_EVENT_ANY,
        mqtt_event_handler,
        NULL));

    ESP_ERROR_CHECK(esp_mqtt_client_start(s_mqtt_client));
}

static void perform_sleep_shutdown_in_owner_task(void)
{
    if (s_mqtt_client)
    {
        // Drain any queued spell events on the owning Core 0 task
        GestureEvent ev;
        while (xQueueReceive(g_gesture_queue, &ev, 0) == pdTRUE)
        {
            int msg_id = ha_send_gesture(&ev);
            if (msg_id > 0)
            {
                xEventGroupWaitBits(s_mqtt_events, MQTT_PUBLISHED_BIT, pdTRUE, pdTRUE, pdMS_TO_TICKS(400));
            }
        }

        if (xEventGroupGetBits(s_mqtt_events) & MQTT_CONNECTED_BIT)
        {
            int msg_id = publish_status();
            if (msg_id > 0)
            {
                xEventGroupWaitBits(s_mqtt_events, MQTT_PUBLISHED_BIT, pdTRUE, pdTRUE, pdMS_TO_TICKS(400));
            }
        }

        esp_mqtt_client_disconnect(s_mqtt_client);
        esp_mqtt_client_stop(s_mqtt_client);
    }

    xEventGroupSetBits(s_mqtt_events, MQTT_SLEEP_DONE_BIT);
}

// =========================================================================
// Main HA Task
// =========================================================================
static void ha_task(void *arg)
{
    ESP_LOGI(TAG, "Entering ha_task; initializing fuel gauge & waiting for Wi-Fi IP...");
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

    mqtt_init();

    GestureEvent ev;
    TickType_t last_status_tick = xTaskGetTickCount();

    for (;;)
    {
        EventBits_t bits = xEventGroupGetBits(s_mqtt_events);
        if (bits & MQTT_SLEEP_REQ_BIT)
        {
            perform_sleep_shutdown_in_owner_task();
            // Sleep shutdown completed; halt until MCU resets out of deep sleep
            // (or if sleep is aborted, gesture_task will call esp_restart() / resume).
            for (;;)
                vTaskDelay(pdMS_TO_TICKS(1000));
        }

        // Publish discovery + wake status once connected (and on HA restarts)
        if ((bits & MQTT_CONNECTED_BIT) && (bits & MQTT_DISCOVERY_NEEDED))
        {
            xEventGroupClearBits(s_mqtt_events, MQTT_DISCOVERY_NEEDED);
            publish_discovery();
            publish_status();
            last_status_tick = xTaskGetTickCount();
        }

        // Low-frequency fallback telemetry (every 5 minutes max while continuously awake)
        if ((xTaskGetTickCount() - last_status_tick) >= pdMS_TO_TICKS(STATUS_PERIOD_MS))
        {
            publish_status();
            last_status_tick = xTaskGetTickCount();
        }

        // Wait for recognized spells from inference_task
        if (xQueueReceive(g_gesture_queue, &ev, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            ha_send_gesture(&ev);
            // Piggyback battery/RSSI update cleanly
            publish_status();
            last_status_tick = xTaskGetTickCount();
        }
    }
}

void ha_task_prepare_sleep(TickType_t timeout_ticks)
{
    if (!s_mqtt_events)
        return;

    // Request shutdown on Core 0 owner task and wait for QoS-1 flush + clean disconnect
    xEventGroupClearBits(s_mqtt_events, MQTT_SLEEP_DONE_BIT);
    xEventGroupSetBits(s_mqtt_events, MQTT_SLEEP_REQ_BIT);
    xEventGroupWaitBits(s_mqtt_events, MQTT_SLEEP_DONE_BIT, pdFALSE, pdTRUE, timeout_ticks);
}

void ha_task_start(void)
{
    s_mqtt_events = xEventGroupCreate();
    configASSERT(s_mqtt_events != NULL);

    xTaskCreatePinnedToCore(
        ha_task,
        TAG,
        HA_TASK_STACK,
        NULL,
        HA_TASK_PRIORITY,
        NULL,
        HA_TASK_CORE);
}
