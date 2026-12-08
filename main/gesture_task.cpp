#define LOG_LOCAL_LEVEL ESP_LOG_INFO

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_log.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <math.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "BNO08x.hpp"
#include "queues.h"
#include "data_types.h"
#include "gesture_normalize.h"
#include "gesture_task.h"
#include "led_status.h"
#include "haptic.h"
#include "battery_fg.h"
#include "battery_guard.h"
#include "ota_update.h"
#include "wifi_mgr.h"
#include "ha_task.h"
#include "imu_cal_guide.h"
#include "wand_stats.h"
#include "wand_settings.h"

// =========================================================================
// Task & Timing Configuration
// =========================================================================
static const char *TAG = "gesture_task";
#define GESTURE_TASK_CORE       1
#define GESTURE_TASK_PRIORITY   4 // Lower than BNO08x internal tasks (5, 6, 7)
#define GESTURE_TASK_STACK      (10 * 1024)

_Static_assert(configTICK_RATE_HZ == 1000, "CONFIG_FREERTOS_HZ must be 1000 Hz for accurate timing");

#define SAMPLE_PERIOD_US        (1000000 / IMU_RATE_HZ) // 10,000 us @ 100 Hz

// Combined orientation-invariant motion energy thresholds
#define MOVING_START_THRESH     1.0f
#define MOVING_STOP_THRESH      0.45f
#define SMOOTH_ALPHA            0.25f

// Segmentation & software-only arming parameters
#define SETTLE_STILL_MS         250   // Handheld pause after pickup before arming IDLE
#define STILLNESS_END_MS        280   // Stillness duration that ends an active spell
#define MIN_GESTURE_MS          200   // Allows crisp Lumos / Nox / Expelliarmus flicks
#define MAX_GESTURE_MS          GESTURE_MS
#define COOLDOWN_STILL_MS       200

// Aiming-cone pitch gate (degrees relative to horizontal world plane)
#define AIM_PITCH_MIN_DEG      (-45.0f)
#define AIM_PITCH_MAX_DEG      (+65.0f)

// Deep Sleep Wake & Hold Pins (read from esp32_BNO08x Kconfig / sdkconfig.defaults)
#ifndef WAND_BNO_HINTN_GPIO
#ifdef CONFIG_ESP32_BNO08X_GPIO_HINT
#define WAND_BNO_HINTN_GPIO     static_cast<gpio_num_t>(CONFIG_ESP32_BNO08X_GPIO_HINT)
#else
#define WAND_BNO_HINTN_GPIO     GPIO_NUM_NC
#endif
#endif

#ifdef CONFIG_ESP32_BNO08X_GPIO_CS
#define WAND_BNO_CS_GPIO        static_cast<gpio_num_t>(CONFIG_ESP32_BNO08X_GPIO_CS)
#else
#define WAND_BNO_CS_GPIO        GPIO_NUM_NC
#endif

#ifdef CONFIG_ESP32_BNO08X_GPIO_RST
#define WAND_BNO_RST_GPIO       static_cast<gpio_num_t>(CONFIG_ESP32_BNO08X_GPIO_RST)
#else
#define WAND_BNO_RST_GPIO       GPIO_NUM_NC
#endif

#ifdef CONFIG_ESP32_BNO08X_GPIO_WAKE
#define WAND_BNO_WAKE_GPIO      static_cast<gpio_num_t>(CONFIG_ESP32_BNO08X_GPIO_WAKE)
#else
#define WAND_BNO_WAKE_GPIO      GPIO_NUM_NC
#endif

#define DEEP_SLEEP_ON_TABLE_MS  45000 // Enter deep sleep after 45 s continuously ON_TABLE

// Low-battery check while awake: two low readings this far apart shut the wand
// down, so a brief voltage dip under Wi-Fi load is not enough.
#define BATTERY_CHECK_PERIOD_US (60LL * 1000000LL)
#define BATTERY_LOW_READINGS    2
#define LOW_BATTERY_NOTICE_MS   1000 // Low-battery LED blink before shutting down

// =========================================================================
// BNO08x Instance & Static Buffers
// =========================================================================
static BNO08x imu;

// Ring capacity holds max capture (300 + 21 + 16 = 337 @ 100 Hz) + headroom
#define RING_CAPACITY           448
static RawImuSample ring_buffer[RING_CAPACITY];
static int ring_head = 0;
static int ring_count = 0;

static RawImuSample capture_scratch[RING_CAPACITY];

static volatile bool s_allow_deep_sleep = false;
static volatile bool s_calibration_requested = false;

// Diagnostics read by ha_task from another core: single aligned words, no lock needed.
static volatile uint8_t s_last_accuracy = (uint8_t)BNO08xAccuracy::UNDEFINED;
static volatile uint32_t s_imu_timeouts = 0;

enum ImuState : uint8_t
{
    IMU_STARTING,  // Before init finishes or the first valid quaternion
    IMU_OK,        // Valid reports are arriving
    IMU_STALLED,   // The last wait for a report timed out; clears on the next valid one
    IMU_NOT_FOUND, // initialize() failed; gesture_task never started
};
static volatile uint8_t s_imu_state = IMU_STARTING;

// =========================================================================
// Ring Buffer Helpers
// =========================================================================
static inline void ring_push_sample(const RawImuSample *s)
{
    ring_buffer[ring_head] = *s;
    ring_head = (ring_head + 1) % RING_CAPACITY;
    if (ring_count < RING_CAPACITY)
        ring_count++;
}

static inline RawImuSample ring_get_sample_at(int idx)
{
    idx %= RING_CAPACITY;
    if (idx < 0)
        idx += RING_CAPACITY;
    return ring_buffer[idx];
}

static int ring_copy_contiguous(int start_idx, int count, RawImuSample *dst)
{
    if (count <= 0 || count > RING_CAPACITY || count > ring_count)
        return 0;

    for (int i = 0; i < count; i++)
        dst[i] = ring_get_sample_at(start_idx + i);
    return count;
}

// =========================================================================
// BNO08x Report Setup & CEVA/Hillcrest Calibration Routine
// =========================================================================
static void set_reports(void)
{
    // 100 Hz * 3 motion reports (~300 rps) + event-driven on-change stability classifier (5 Hz max)
    if (!imu.rpt.rv_game.enable(SAMPLE_PERIOD_US))
        ESP_LOGE(TAG, "Game Rotation Vector: FAILED");

    if (!imu.rpt.linear_accelerometer.enable(SAMPLE_PERIOD_US))
        ESP_LOGE(TAG, "Linear Accelerometer: FAILED");

    if (!imu.rpt.cal_gyro.enable(SAMPLE_PERIOD_US))
        ESP_LOGE(TAG, "Calibrated Gyroscope: FAILED");

    sh2_SensorConfig_t stab_cfg = BNO08xPrivateTypes::default_sensor_cfg;
    stab_cfg.changeSensitivityEnabled = true;
    stab_cfg.changeSensitivity = 0U;
    if (!imu.rpt.stability_classifier.enable(200000UL, stab_cfg))
        ESP_LOGE(TAG, "Stability Classifier: FAILED");
}

static bool accuracy_ok(BNO08xAccuracy a)
{
    return a == BNO08xAccuracy::MED || a == BNO08xAccuracy::HIGH;
}

static uint8_t accuracy_min(BNO08xAccuracy a, BNO08xAccuracy b, BNO08xAccuracy c)
{
    uint8_t m = (uint8_t)a;
    if ((uint8_t)b < m) m = (uint8_t)b;
    if ((uint8_t)c < m) m = (uint8_t)c;
    return m > (uint8_t)BNO08xAccuracy::HIGH ? 0 : m;
}

// Guided accelerometer + gyroscope calibration of the assembled wand
// (CEVA/Hillcrest Doc 1000-4044). Started from Home Assistant ("Calibrate IMU")
// or automatically until one has succeeded (the "calibration prompt" setting).
// The user holds the wand still in 4-6 clearly different orientations (a short
// LED flash + buzz confirms each), then lays it flat and still for 3 s.
// imu_cal_guide decides when the procedure was really followed; only then is the
// calibration saved to the BNO085's flash. Dynamic calibration is switched off
// again afterwards, as CEVA recommends for normal running.
static void run_guided_calibration(void)
{
    ESP_LOGW(TAG, "=== IMU calibration: hold the wand still in 4-6 different orientations "
                  "(~1 s each, wait for the flash), then lay it flat for 3 s ===");
    wand_stats_set_calibration(WAND_CAL_RUNNING, 0);
    wifi_mgr_set_app_busy(true); // No roaming scans while sampling
    led_status_set_overlay(WAND_LED_CALIBRATING);

    wand_cal_result_t result = WAND_CAL_FAILED_TIMEOUT;
    uint8_t final_accuracy = 0;

    if (!imu.dynamic_calibration_enable(BNO08xCalSel::accelerometer | BNO08xCalSel::gyro))
    {
        ESP_LOGE(TAG, "Failed to enable accel+gyro dynamic calibration");
        result = WAND_CAL_FAILED_SAVE;
    }
    else
    {
        cal_guide_t guide;
        cal_guide_start(&guide, (uint32_t)(esp_timer_get_time() / 1000));
        cal_event_t ev = CAL_EVT_NONE;

        while (ev != CAL_EVT_DONE && ev != CAL_EVT_FAILED)
        {
            vTaskDelay(pdMS_TO_TICKS(50));
            if (!imu.rpt.rv_game.has_new_data())
                continue;

            bno08x_quat_t rv = imu.rpt.rv_game.get_quat();
            bno08x_accel_t acc = imu.rpt.linear_accelerometer.get();
            bno08x_gyro_t gyr = imu.rpt.cal_gyro.get();
            bno08x_stability_classifier_t stab = imu.rpt.stability_classifier.get();

            float up[3];
            cal_up_from_quat(rv.real, rv.i, rv.j, rv.k, up);
            float gyro_mag = sqrtf(gyr.x * gyr.x + gyr.y * gyr.y + gyr.z * gyr.z);
            float acc_mag = sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);
            bool at_rest = stab.stability == BNO08xStability::ON_TABLE ||
                           stab.stability == BNO08xStability::STATIONARY;
            bool acc_ok = accuracy_ok(rv.accuracy) && accuracy_ok(gyr.accuracy) && accuracy_ok(acc.accuracy);
            final_accuracy = accuracy_min(rv.accuracy, gyr.accuracy, acc.accuracy);

            ev = cal_guide_update(&guide, (uint32_t)(esp_timer_get_time() / 1000), up,
                                  cal_is_still(gyro_mag, acc_mag), at_rest, acc_ok);
            switch (ev)
            {
            case CAL_EVT_POSE_CAPTURED:
                ESP_LOGI(TAG, "Calibration pose %u captured", (unsigned)guide.pose_count);
                led_status_flash(WAND_LED_SPELL_OK, 250);
                haptic_pulse(CONFIG_WAND_HAPTIC_PULSE_MS);
                break;
            case CAL_EVT_POSES_DONE:
                ESP_LOGI(TAG, "Calibration poses done; lay the wand flat and still");
                led_status_set_overlay(WAND_LED_CALIBRATING_REST); // Steady purple after the flash
                led_status_flash(WAND_LED_SPELL_OK, 600);
                haptic_pulse(CONFIG_WAND_HAPTIC_PULSE_MS * 3);
                break;
            default:
                break;
            }
        }

        if (ev == CAL_EVT_DONE)
        {
            if (imu.dynamic_calibration_save())
            {
                result = WAND_CAL_OK;
                ESP_LOGI(TAG, "IMU calibration saved to BNO085 flash (accuracy %u/3)", (unsigned)final_accuracy);
            }
            else
            {
                result = WAND_CAL_FAILED_SAVE;
                ESP_LOGE(TAG, "BNO085 dynamic_calibration_save() failed");
            }
        }
        else
        {
            result = (guide.failure == CAL_FAIL_ACCURACY) ? WAND_CAL_FAILED_ACCURACY : WAND_CAL_FAILED_TIMEOUT;
            ESP_LOGW(TAG, "IMU calibration failed (%s); keeping the previous calibration",
                     wand_stats_cal_result_str(result));
        }
    }

    imu.dynamic_calibration_autosave_disable();
    imu.dynamic_calibration_disable(BNO08xCalSel::all);

    led_status_set_overlay(WAND_LED_OFF);
    led_status_flash(result == WAND_CAL_OK ? WAND_LED_SPELL_OK : WAND_LED_SPELL_REJECT, 800);
    if (result == WAND_CAL_OK)
        haptic_pulse(CONFIG_WAND_HAPTIC_PULSE_MS * 3);
    wand_stats_set_calibration(result, final_accuracy);
    wifi_mgr_set_app_busy(false);
    ha_task_notify_diag_changed();
}

// =========================================================================
// Deep Sleep GPIO Hold / Release Helpers (OMGS3 RTC GPIOs)
// =========================================================================
// BNO085 SPI data/clock pins (also latched in deep sleep so no BNO input floats)
#define WAND_BNO_SCLK_GPIO      static_cast<gpio_num_t>(CONFIG_ESP32_BNO08X_GPIO_SCL)
#define WAND_BNO_MOSI_GPIO      static_cast<gpio_num_t>(CONFIG_ESP32_BNO08X_GPIO_DI)
#define WAND_BNO_MISO_GPIO      static_cast<gpio_num_t>(CONFIG_ESP32_BNO08X_GPIO_SDA)

// Undoes latch_bno_pins_for_deep_sleep() after waking. Latched pins ignore every
// write, so this must run before the SPI bus and BNO driver are re-initialized,
// or the IMU would be unreachable.
static void release_bno_deep_sleep_holds(void)
{
    gpio_hold_dis(WAND_BNO_SCLK_GPIO);
    gpio_hold_dis(WAND_BNO_MOSI_GPIO);
    gpio_hold_dis(WAND_BNO_MISO_GPIO);
    if (WAND_BNO_CS_GPIO != GPIO_NUM_NC)
        gpio_hold_dis(WAND_BNO_CS_GPIO);
    if (WAND_BNO_RST_GPIO != GPIO_NUM_NC)
        gpio_hold_dis(WAND_BNO_RST_GPIO);
    if (WAND_BNO_WAKE_GPIO != GPIO_NUM_NC)
        gpio_hold_dis(WAND_BNO_WAKE_GPIO);
    if (WAND_BNO_HINTN_GPIO != GPIO_NUM_NC && rtc_gpio_is_valid_gpio(WAND_BNO_HINTN_GPIO))
        rtc_gpio_deinit(WAND_BNO_HINTN_GPIO);
}

static void latch_bno_pins_for_deep_sleep(void)
{
    // Hold CS HIGH, RST HIGH, and PS0/WAKE HIGH through deep sleep so the BNO085
    // neither resets, selects SPI accidentally, nor sees a floating WAKE line.
    // Note: CS is already idle HIGH on the SPI bus; gpio_hold_en() freezes it
    // cleanly at HIGH without detaching the peripheral.
    if (WAND_BNO_CS_GPIO != GPIO_NUM_NC)
    {
        gpio_hold_en(WAND_BNO_CS_GPIO);
    }
    if (WAND_BNO_RST_GPIO != GPIO_NUM_NC)
    {
        gpio_set_level(WAND_BNO_RST_GPIO, 1);
        gpio_hold_en(WAND_BNO_RST_GPIO);
    }
    if (WAND_BNO_WAKE_GPIO != GPIO_NUM_NC)
    {
        gpio_set_level(WAND_BNO_WAKE_GPIO, 1);
        gpio_hold_en(WAND_BNO_WAKE_GPIO);
    }

    // Hold SCLK HIGH (CPOL=1 idle level) and MOSI HIGH, and keep a weak pull-up on
    // MISO, so none of the BNO085's SPI inputs float mid-rail and draw shoot-through
    // current during deep sleep (matters most on the custom PCB, which has no
    // breakout pull-ups). Setting the level before gpio_config() makes the pin
    // switch from the SPI signal to a plain GPIO output without a glitch.
    gpio_config_t out_cfg = {};
    out_cfg.pin_bit_mask = (1ULL << WAND_BNO_SCLK_GPIO) | (1ULL << WAND_BNO_MOSI_GPIO);
    out_cfg.mode = GPIO_MODE_OUTPUT;
    gpio_set_level(WAND_BNO_SCLK_GPIO, 1);
    gpio_set_level(WAND_BNO_MOSI_GPIO, 1);
    gpio_config(&out_cfg);
    gpio_set_level(WAND_BNO_SCLK_GPIO, 1);
    gpio_set_level(WAND_BNO_MOSI_GPIO, 1);
    gpio_hold_en(WAND_BNO_SCLK_GPIO);
    gpio_hold_en(WAND_BNO_MOSI_GPIO);

    gpio_config_t in_cfg = {};
    in_cfg.pin_bit_mask = 1ULL << WAND_BNO_MISO_GPIO;
    in_cfg.mode = GPIO_MODE_INPUT;
    in_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&in_cfg);
    gpio_hold_en(WAND_BNO_MISO_GPIO);
}

// =========================================================================
// Deep Sleep Entry (ON_TABLE inactivity)
// =========================================================================
static void enter_deep_sleep(void)
{
    if (WAND_BNO_HINTN_GPIO == GPIO_NUM_NC)
    {
        ESP_LOGD(TAG, "Deep sleep skipped: WAND_BNO_HINTN_GPIO is GPIO_NUM_NC");
        return;
    }

    // Never sleep while the user is actively configuring Wi-Fi via SoftAP portal
    if (wifi_mgr_is_portal_active())
    {
        ESP_LOGD(TAG, "Deep sleep deferred while Wi-Fi provisioning portal is active");
        return;
    }

    // Nor during a firmware upload, while a new firmware is still unconfirmed
    // (a reset then would roll it back), or on USB power while the web pages
    // are offered on the home network (so the wand can be reached).
    if (ota_update_blocks_sleep() || wifi_mgr_web_keeps_awake())
    {
        ESP_LOGD(TAG, "Deep sleep deferred (firmware update or web access on USB power)");
        return;
    }

    ESP_LOGI(TAG, "Wand ON_TABLE for %d s -> entering wake-on-motion deep sleep (HINTN=GPIO %d, WAKE=GPIO %d)",
             DEEP_SLEEP_ON_TABLE_MS / 1000, (int)WAND_BNO_HINTN_GPIO, (int)WAND_BNO_WAKE_GPIO);

    // 1. Flush pending HA events on Core 0, then save the known-AP table and stop Wi-Fi cleanly
    ha_task_prepare_sleep(pdMS_TO_TICKS(1500));
    wifi_mgr_prepare_deep_sleep();

    // 2. Cut the status LED (LP5813 EN LOW / prototype gates LOW), the haptic gate,
    //    and OMGS3 onboard RGB_PWR IO34/IO35, with per-pin holds; force the
    //    MAX17048 fuel gauge into hibernate (3 uA) for the duration of deep sleep.
    led_status_power_off();
    haptic_power_off();
    battery_fg_prepare_deep_sleep();

    // 3. Put BNO085 into SH-2 Sleep with accel-only STABILITY_DETECTOR (~0.13 mA total!),
    //    drain pending SHTP packets until HINTN settles HIGH, and suspend the HINTN ISR.
    if (!imu.enter_wake_on_motion_sleep(BNO08xWakeSource::STABILITY_DETECTOR, 500UL, 100000UL))
    {
        ESP_LOGW(TAG, "BNO085 wake-on-motion sleep aborted (motion during settle); restarting cleanly to resume networking");
        esp_restart();
        return;
    }

    // 4. Latch BNO085 RTC control pins (CS, RST, PS0/WAKE) HIGH and enable global
    //    digital GPIO deep-sleep hold so non-RTC pins (OMGS3 IO34/IO35, tip LEDs)
    //    remain latched across deep sleep.
    latch_bno_pins_for_deep_sleep();
    gpio_deep_sleep_hold_en();

    // 5. Arm EXT0 active-LOW wakeup on HINTN (GPIO 14 = RTC_GPIO14) FIRST so the
    //    pin is switched to the RTC IO mux before configuring RTC pull resistors.
    ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(WAND_BNO_HINTN_GPIO, 0));
    if (rtc_gpio_is_valid_gpio(WAND_BNO_HINTN_GPIO))
    {
        ESP_ERROR_CHECK(rtc_gpio_pulldown_dis(WAND_BNO_HINTN_GPIO));
        ESP_ERROR_CHECK(rtc_gpio_pullup_en(WAND_BNO_HINTN_GPIO));
    }

    // 6. Also wake periodically to check the battery, in case the wand lies
    //    untouched until the cell runs low (battery_guard_early_boot()).
    battery_guard_arm(BATTERY_GUARD_SLEEP_MOTION);

    esp_deep_sleep_start();
}

// =========================================================================
// Low-Battery Shutdown
// =========================================================================
// Like enter_deep_sleep(), but the BNO08x sleeps with no wake sensor and only
// the battery-check timer wakes the ESP32-S3, to look for USB power. The wand
// stays off until USB power is connected, so the cell is never run flat.
static void enter_low_battery_shutdown(bool imu_running)
{
    ESP_LOGW(TAG, "Battery critically low (%d%%, %.2f V) -> shutting down until USB power is connected",
             battery_fg_read_percent(), battery_fg_read_voltage());

    // Tell whoever is holding it, then stop networking (both are no-ops at boot,
    // before Wi-Fi and Home Assistant have started).
    led_status_flash(WAND_LED_LOW_BATTERY, LOW_BATTERY_NOTICE_MS);
    vTaskDelay(pdMS_TO_TICKS(LOW_BATTERY_NOTICE_MS));
    ha_task_prepare_sleep(pdMS_TO_TICKS(1500));
    wifi_mgr_prepare_deep_sleep();

    led_status_power_off();
    haptic_power_off();
    battery_fg_prepare_deep_sleep();

    // SH-2 sleep with every sensor off: the IMU's lowest-power state.
    if (imu_running)
    {
        imu.disable_all_reports();
        if (!imu.sleep())
            ESP_LOGW(TAG, "BNO08x sleep command failed; shutting down anyway");
        vTaskDelay(pdMS_TO_TICKS(50)); // Let the hub finish answering before its pins are latched
    }

    latch_bno_pins_for_deep_sleep();
    gpio_deep_sleep_hold_en();
    battery_guard_arm(BATTERY_GUARD_SLEEP_SHUTDOWN);
    esp_deep_sleep_start();
}

// =========================================================================
// Gesture Capture Processing Helper
// =========================================================================
static void process_and_emit_gesture(int samples_since_trigger, int64_t now, int64_t gesture_start_ts)
{
    int total_samples = PRE_TRIGGER_SAMPLES + samples_since_trigger + 1;
    if (total_samples > RING_CAPACITY)
        total_samples = RING_CAPACITY;
    if (total_samples > ring_count)
        total_samples = ring_count;

    int start_idx = ring_head - total_samples;
    start_idx %= RING_CAPACITY;
    if (start_idx < 0)
        start_idx += RING_CAPACITY;

    int copied = ring_copy_contiguous(start_idx, total_samples, capture_scratch);
    int onset_hint = copied - 1 - samples_since_trigger;
    if (onset_hint < 0)
        onset_hint = 0;

    GestureWindow *win = gesture_window_acquire(pdMS_TO_TICKS(50));
    if (!win)
    {
        ESP_LOGW(TAG, "No free GestureWindow slots (downstream busy); dropping capture");
        led_status_flash(WAND_LED_SPELL_REJECT, 450);
        return;
    }

    int n = normalize_raw_gesture(capture_scratch, copied, onset_hint, win);
    if (n == INFERENCE_WINDOW_SAMPLES)
    {
        if (xQueueSend(g_fusion_queue, &win, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            uint32_t total_ms = (uint32_t)((now - gesture_start_ts) / 1000LL);
            ESP_LOGI(TAG, "Emitted %d-pt 2D gesture (raw=%d, active=%u ms, total=%u ms, arc=%.2f rad, rms=%.2f rad)",
                     n, copied, (unsigned)win->duration_ms, (unsigned)total_ms,
                     win->total_arc_rad, win->rms_scale_rad);
        }
        else
        {
            ESP_LOGW(TAG, "g_fusion_queue send failed; releasing window");
            gesture_window_release(win);
        }
    }
    else
    {
        ESP_LOGI(TAG, "Gesture rejected by normalizer (arc < %.2f rad or degenerate, raw=%d)",
                 MIN_GESTURE_ARC_RAD, copied);
        gesture_window_release(win);
        led_status_flash(WAND_LED_SPELL_REJECT, 450);
        wand_stats_spell_rejected();
    }
}

// =========================================================================
// Gesture State Machine
// =========================================================================
enum class GestureState
{
    SETTLING,   // Just picked up from table or booted; waiting for brief handheld pause
    IDLE,       // Armed and ready for spell motion
    ACTIVE,     // Motion detected inside aiming cone; collecting samples
    COMPLETING, // Max duration hit while still moving; collecting brief tail
    COOLDOWN    // Waiting for brief stillness after emission before re-arming
};

static void gesture_task(void *arg)
{
    ESP_LOGI(TAG, "Entering gesture_task (IMU=%d Hz, output=%d arc-length samples x %d ch)",
             IMU_RATE_HZ, INFERENCE_WINDOW_SAMPLES, GESTURE_FEATURE_CHANNELS);

    GestureState state = GestureState::SETTLING;
    int64_t settle_still_start_ts = 0;
    int64_t gesture_start_ts = 0;
    int64_t stillness_start_ts = 0;
    int64_t cooldown_still_start_ts = 0;
    int64_t gesture_complete_deadline = 0;
    int64_t on_table_since_ts = 0;
    float smoothed_motion_energy = 0.0f;

    int samples_since_trigger = 0;
    bool imu_ready = false;
    BNO08xStability last_stability = BNO08xStability::UNDEFINED;

    int64_t next_battery_check_ts = esp_timer_get_time() + BATTERY_CHECK_PERIOD_US;
    int low_battery_readings = 0;

    led_status_set(WAND_LED_WAKING);

    for (;;)
    {
        // Low-battery shutdown, checked before waiting for IMU data so a stalled
        // IMU can't prevent it. Never in the middle of a spell or a firmware update.
        const int64_t loop_ts = esp_timer_get_time();
        if (loop_ts >= next_battery_check_ts)
        {
            next_battery_check_ts = loop_ts + BATTERY_CHECK_PERIOD_US;
            low_battery_readings = battery_guard_is_critical() ? low_battery_readings + 1 : 0;
            if (low_battery_readings >= BATTERY_LOW_READINGS && state != GestureState::ACTIVE &&
                state != GestureState::COMPLETING && !ota_update_blocks_sleep())
            {
                enter_low_battery_shutdown(true);
            }
        }

        // Event-driven wakeup from BNO08x driver (avoids polling drift and enables tickless light sleep)
        if (!imu.data_available())
        {
            ESP_LOGW(TAG, "IMU data_available() timeout; waiting for reports...");
            s_imu_timeouts = s_imu_timeouts + 1;
            s_imu_state = IMU_STALLED;
            continue;
        }

        int64_t now = esp_timer_get_time();

        // Calibration starts only once the wand is armed in the hand (IDLE, not on
        // the table), so a request made while it lies on the table waits for the user.
        if (s_calibration_requested && state == GestureState::IDLE &&
            last_stability != BNO08xStability::ON_TABLE)
        {
            s_calibration_requested = false;
            run_guided_calibration();
            state = GestureState::SETTLING;
            settle_still_start_ts = 0;
            continue;
        }

        // Gate specifically on fresh Game Rotation Vector to prevent stale-quaternion skew
        if (!imu.rpt.rv_game.has_new_data())
            continue;

        bno08x_quat_t game_rv = imu.rpt.rv_game.get_quat();
        bno08x_accel_t lin_accel = imu.rpt.linear_accelerometer.get();
        bno08x_gyro_t gyro = imu.rpt.cal_gyro.get();

        // Guard against invalid startup quaternion
        float quat_norm2 = game_rv.real * game_rv.real + game_rv.i * game_rv.i +
                           game_rv.j * game_rv.j + game_rv.k * game_rv.k;
        if (!isfinite(quat_norm2) || quat_norm2 < 0.25f)
            continue;

        s_last_accuracy = (uint8_t)game_rv.accuracy;
        s_imu_state = IMU_OK;

        if (!imu_ready)
        {
            imu_ready = true;
            ESP_LOGI(TAG, "BNO08x quaternion valid (accuracy=%s), waiting for pickup settle",
                     BNO08xAccuracy_to_str(game_rv.accuracy));
        }

        RawImuSample s = {};
        s.timestamp_us = now;
        s.ax = lin_accel.x;
        s.ay = lin_accel.y;
        s.az = lin_accel.z;
        s.gx = gyro.x;
        s.gy = gyro.y;
        s.gz = gyro.z;
        s.qw = game_rv.real;
        s.qx = game_rv.i;
        s.qy = game_rv.j;
        s.qz = game_rv.k;

        ring_push_sample(&s);

        // Track BNO085 stability classifier for pickup gating and ON_TABLE deep sleep
        bno08x_stability_classifier_t stab = imu.rpt.stability_classifier.get();
        if (stab.stability != last_stability)
        {
            ESP_LOGI(TAG, "Stability: %s -> %s",
                     BNO08xStability_to_str(last_stability),
                     BNO08xStability_to_str(stab.stability));

            if (last_stability == BNO08xStability::ON_TABLE &&
                stab.stability != BNO08xStability::ON_TABLE)
            {
                ESP_LOGI(TAG, "Wand picked up -> SETTLING");
                wifi_mgr_notify_pickup(); // May re-open the setup portal or cut a Wi-Fi backoff short
                if (state == GestureState::ACTIVE || state == GestureState::COMPLETING)
                    wifi_mgr_set_app_busy(false);
                state = GestureState::SETTLING;
                settle_still_start_ts = 0;
                on_table_since_ts = 0;
                led_status_set(WAND_LED_WAKING);
            }
            last_stability = stab.stability;
        }

        if (stab.stability == BNO08xStability::ON_TABLE)
        {
            if (on_table_since_ts == 0)
                on_table_since_ts = now;
            else if (s_allow_deep_sleep &&
                     (now - on_table_since_ts) >= (int64_t)DEEP_SLEEP_ON_TABLE_MS * 1000LL)
            {
                enter_deep_sleep();
                on_table_since_ts = now;
            }
        }
        else
        {
            on_table_since_ts = 0;
        }

        // Combined orientation-invariant motion energy
        float raw_energy = compute_motion_energy(s.ax, s.ay, s.az, s.gx, s.gy, s.gz);
        smoothed_motion_energy = (1.0f - SMOOTH_ALPHA) * smoothed_motion_energy + SMOOTH_ALPHA * raw_energy;

        const bool motion_above_start = (smoothed_motion_energy > MOVING_START_THRESH);
        const bool motion_below_stop  = (smoothed_motion_energy < MOVING_STOP_THRESH);

        // =====================================================================
        // State Machine
        // =====================================================================
        switch (state)
        {
        case GestureState::SETTLING:
        {
            if (motion_below_stop && stab.stability != BNO08xStability::ON_TABLE)
            {
                if (settle_still_start_ts == 0)
                    settle_still_start_ts = now;
                else if ((now - settle_still_start_ts) >= (int64_t)SETTLE_STILL_MS * 1000LL &&
                         ring_count >= PRE_TRIGGER_SAMPLES)
                {
                    ESP_LOGI(TAG, "Settled -> IDLE (armed)");
                    state = GestureState::IDLE;
                    led_status_set(WAND_LED_ARMED);
                }
            }
            else
            {
                settle_still_start_ts = 0;
                if (stab.stability == BNO08xStability::ON_TABLE)
                    led_status_set(WAND_LED_OFF);
            }
            break;
        }

        case GestureState::IDLE:
        {
            if (stab.stability == BNO08xStability::ON_TABLE)
            {
                led_status_set(WAND_LED_OFF);
                break;
            }

            if (motion_above_start && ring_count >= PRE_TRIGGER_SAMPLES)
            {
                float pitch_deg = compute_wand_pitch_deg(s.qw, s.qx, s.qy, s.qz);
                if (pitch_deg < AIM_PITCH_MIN_DEG || pitch_deg > AIM_PITCH_MAX_DEG)
                {
                    ESP_LOGD(TAG, "Motion ignored outside aiming cone (pitch=%.1f deg)", pitch_deg);
                    break;
                }

                ESP_LOGI(TAG, "IDLE -> ACTIVE (energy=%.2f, pitch=%.1f deg)",
                         smoothed_motion_energy, pitch_deg);
                state = GestureState::ACTIVE;
                wifi_mgr_set_app_busy(true); // Defer roaming scans until the spell is done
                gesture_start_ts = now;
                stillness_start_ts = 0;
                samples_since_trigger = 0;
                led_status_set(WAND_LED_ACTIVE);
            }
            break;
        }

        case GestureState::ACTIVE:
        {
            samples_since_trigger++;

            if (motion_below_stop)
            {
                if (stillness_start_ts == 0)
                    stillness_start_ts = now;
            }
            else
            {
                stillness_start_ts = 0;
            }

            const bool stillness_exceeded =
                (stillness_start_ts != 0) &&
                ((now - stillness_start_ts) >= (int64_t)STILLNESS_END_MS * 1000LL);

            const uint32_t elapsed_ms = (uint32_t)((now - gesture_start_ts) / 1000LL);
            const bool time_exceeded = (elapsed_ms >= MAX_GESTURE_MS);
            const bool buffer_limit_reached =
                (PRE_TRIGGER_SAMPLES + samples_since_trigger + POST_PADDING_SAMPLES >= RING_CAPACITY - 8);

            if (stillness_exceeded || time_exceeded || buffer_limit_reached)
            {
                int64_t active_end_ts = (stillness_start_ts != 0) ? stillness_start_ts : now;
                uint32_t active_ms = (active_end_ts > gesture_start_ts)
                                         ? (uint32_t)((active_end_ts - gesture_start_ts) / 1000LL)
                                         : 0;

                if (active_ms < MIN_GESTURE_MS)
                {
                    ESP_LOGI(TAG, "Gesture rejected: too short (active=%u ms < %d ms)",
                             (unsigned)active_ms, MIN_GESTURE_MS);
                    state = GestureState::IDLE;
                    wifi_mgr_set_app_busy(false);
                    led_status_set(WAND_LED_ARMED);
                }
                else if (stillness_exceeded)
                {
                    process_and_emit_gesture(samples_since_trigger, now, gesture_start_ts);
                    wifi_mgr_set_app_busy(false);
                    state = GestureState::COOLDOWN;
                    cooldown_still_start_ts = now;
                    led_status_set(WAND_LED_ARMED);
                }
                else
                {
                    ESP_LOGI(TAG, "ACTIVE -> COMPLETING (max duration / buffer limit)");
                    state = GestureState::COMPLETING;
                    gesture_complete_deadline = now + (int64_t)POST_PADDING_MS * 1000LL;
                }
            }
            break;
        }

        case GestureState::COMPLETING:
        {
            samples_since_trigger++;
            int total_samples = PRE_TRIGGER_SAMPLES + samples_since_trigger + 1;
            const bool buffer_full = (total_samples >= RING_CAPACITY - 2);

            if (now >= gesture_complete_deadline || buffer_full)
            {
                process_and_emit_gesture(samples_since_trigger, now, gesture_start_ts);
                wifi_mgr_set_app_busy(false);
                state = GestureState::COOLDOWN;
                cooldown_still_start_ts = 0;
                led_status_set(WAND_LED_ARMED);
            }
            break;
        }

        case GestureState::COOLDOWN:
        {
            if (motion_below_stop)
            {
                if (cooldown_still_start_ts == 0)
                    cooldown_still_start_ts = now;
                else if ((now - cooldown_still_start_ts) >= (int64_t)COOLDOWN_STILL_MS * 1000LL)
                {
                    ESP_LOGD(TAG, "COOLDOWN -> IDLE");
                    state = GestureState::IDLE;
                }
            }
            else
            {
                cooldown_still_start_ts = 0;
            }
            break;
        }
        }
    }
}

void gesture_task_set_allow_deep_sleep(bool allow)
{
    s_allow_deep_sleep = allow;
}

void gesture_task_request_calibration(void)
{
    s_calibration_requested = true;
}

void gesture_task_get_diag(gesture_diag_t *out)
{
    if (!out)
        return;
    uint8_t acc = s_last_accuracy;
    out->imu_accuracy = (acc <= (uint8_t)BNO08xAccuracy::HIGH) ? (int8_t)acc : (int8_t)-1;
    out->imu_timeouts = s_imu_timeouts;
    switch (s_imu_state)
    {
    case IMU_OK:
        out->imu_state = "ok";
        break;
    case IMU_STALLED:
        out->imu_state = "stalled";
        break;
    case IMU_NOT_FOUND:
        out->imu_state = "not_found";
        break;
    default:
        out->imu_state = "starting";
        break;
    }
}

void gesture_task_start(void)
{
    // Release any deep-sleep GPIO holds on CS, RST, WAKE, and HINTN before initializing SPI/GPIO
    release_bno_deep_sleep_holds();

    esp_sleep_wakeup_cause_t wake_cause = esp_sleep_get_wakeup_cause();
    if (wake_cause == ESP_SLEEP_WAKEUP_EXT0)
    {
        ESP_LOGI(TAG, "Woke from deep sleep via BNO085 wake-on-motion (HINTN GPIO %d)", (int)WAND_BNO_HINTN_GPIO);
    }

    ESP_LOGI(TAG, "Initializing BNO08x IMU (DI=%d, SDA=%d, SCL=%d, CS=%d, WAKE=%d, RST=%d, HINT=%d)...",
             CONFIG_ESP32_BNO08X_GPIO_DI, CONFIG_ESP32_BNO08X_GPIO_SDA, CONFIG_ESP32_BNO08X_GPIO_SCL,
             CONFIG_ESP32_BNO08X_GPIO_CS, CONFIG_ESP32_BNO08X_GPIO_WAKE, CONFIG_ESP32_BNO08X_GPIO_RST,
             CONFIG_ESP32_BNO08X_GPIO_HINT);

    const bool imu_ok = imu.initialize();

    // A wand that boots (or wakes) on a nearly empty battery shuts down before
    // Wi-Fi starts. Checked even without an IMU, so the cell is still protected.
    if (battery_guard_is_critical())
        enter_low_battery_shutdown(imu_ok);

    if (!imu_ok)
    {
        ESP_LOGE(TAG, "BNO08x initialization failed!");
        s_imu_state = IMU_NOT_FOUND;
        return;
    }

    // Per CEVA/Hillcrest guidance: disable runtime dynamic calibration & autosave.
    // Saved DCD loads automatically from BNO085 flash, and stationary gyro bias
    // still updates automatically when the wand rests.
    imu.dynamic_calibration_autosave_disable();
    imu.dynamic_calibration_disable(BNO08xCalSel::all);

    imu.disable_all_reports();
    set_reports();

    // Until a guided calibration has succeeded, run it on the first pickup after a
    // power-on/reset (not after every deep-sleep wake, which would be a nuisance).
    wand_stats_t stats;
    wand_stats_get(&stats);
    if (wand_settings_get()->cal_prompt && !stats.cal_ok_ever && wake_cause == ESP_SLEEP_WAKEUP_UNDEFINED)
    {
        ESP_LOGW(TAG, "IMU has never been calibrated; calibration starts when the wand is picked up and held still");
        s_calibration_requested = true;
    }

    xTaskCreatePinnedToCore(
        gesture_task,
        TAG,
        GESTURE_TASK_STACK,
        NULL,
        GESTURE_TASK_PRIORITY,
        NULL,
        GESTURE_TASK_CORE);

    ESP_LOGI(TAG, "gesture_task started on Core %d", GESTURE_TASK_CORE);
}
