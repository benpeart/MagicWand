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
#include "wifi_mgr.h"
#include "ha_task.h"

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

// One-time assembled-wand calibration following CEVA/Hillcrest Doc 1000-4044:
//   - Calibrates accelerometer + gyroscope only (Game Rotation Vector ignores mag).
//   - User holds wand steady in 4-6 orientations (~1s each), then sets it flat
//     for 2-3s until accuracy reaches MED or HIGH.
//   - Persists DCD to BNO085 internal flash via dynamic_calibration_save() and
//     disables dynamic calibration for normal runtime.
static void run_one_time_calibration(void)
{
    ESP_LOGW(TAG, "=== Starting CEVA/Hillcrest One-Time Calibration (Accel + Gyro) ===");
    ESP_LOGW(TAG, "Hold wand steady in 4-6 orientations (~1s each), then rest flat for 3s.");
    led_status_set(WAND_LED_CALIBRATING);

    // Enable accelerometer + gyroscope dynamic calibration in a single bitmask call
    if (!imu.dynamic_calibration_enable(BNO08xCalSel::accelerometer | BNO08xCalSel::gyro))
    {
        ESP_LOGE(TAG, "Failed to enable accel+gyro dynamic calibration!");
        led_status_flash(WAND_LED_SPELL_REJECT, 800);
        return;
    }

    const int64_t start_us = esp_timer_get_time();
    const int64_t timeout_us = 30000000LL; // 30 s max
    int64_t stable_high_since = 0;
    bool converged = false;

    while ((esp_timer_get_time() - start_us) < timeout_us)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (!imu.rpt.rv_game.has_new_data())
            continue;

        bno08x_quat_t rv = imu.rpt.rv_game.get_quat();
        bno08x_accel_t acc = imu.rpt.linear_accelerometer.get();
        bno08x_gyro_t gyr = imu.rpt.cal_gyro.get();
        bno08x_stability_classifier_t stab = imu.rpt.stability_classifier.get();

        // Check individual gyro/accel accuracy AND fused GRV accuracy
        bool acc_ok = (rv.accuracy == BNO08xAccuracy::MED || rv.accuracy == BNO08xAccuracy::HIGH) &&
                      (gyr.accuracy == BNO08xAccuracy::MED || gyr.accuracy == BNO08xAccuracy::HIGH) &&
                      (acc.accuracy == BNO08xAccuracy::MED || acc.accuracy == BNO08xAccuracy::HIGH);
        bool at_rest = (stab.stability == BNO08xStability::ON_TABLE || stab.stability == BNO08xStability::STATIONARY);

        if (acc_ok && at_rest)
        {
            if (stable_high_since == 0)
                stable_high_since = esp_timer_get_time();
            else if ((esp_timer_get_time() - stable_high_since) >= 2500000LL)
            {
                converged = true;
                break;
            }
        }
        else
        {
            stable_high_since = 0;
        }
    }

    if (converged)
    {
        ESP_LOGI(TAG, "Calibration converged! Saving DCD to BNO085 flash...");
        if (imu.dynamic_calibration_save())
        {
            ESP_LOGI(TAG, "BNO085 dynamic_calibration_save() succeeded.");
            led_status_flash(WAND_LED_SPELL_OK, 800);
        }
        else
        {
            ESP_LOGE(TAG, "BNO085 dynamic_calibration_save() FAILED!");
            led_status_flash(WAND_LED_SPELL_REJECT, 800);
        }
    }
    else
    {
        ESP_LOGW(TAG, "Calibration timed out before full convergence; keeping existing DCD.");
        led_status_flash(WAND_LED_SPELL_REJECT, 800);
    }

    // Per CEVA/Hillcrest guidance: disable dynamic calibration & autosave during active runtime
    imu.dynamic_calibration_autosave_disable();
    imu.dynamic_calibration_disable(BNO08xCalSel::all);
    ESP_LOGI(TAG, "Dynamic calibration disabled for normal runtime.");
}

// =========================================================================
// Deep Sleep GPIO Hold / Release Helpers (OMGS3 RTC GPIOs)
// =========================================================================
static void release_bno_deep_sleep_holds(void)
{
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

    ESP_LOGI(TAG, "Wand ON_TABLE for %d s -> entering wake-on-motion deep sleep (HINTN=GPIO %d, WAKE=GPIO %d)",
             DEEP_SLEEP_ON_TABLE_MS / 1000, (int)WAND_BNO_HINTN_GPIO, (int)WAND_BNO_WAKE_GPIO);

    // 1. Flush pending HA events on Core 0 and disconnect Wi-Fi cleanly (caches BSSID/channel to RTC)
    ha_task_prepare_sleep(pdMS_TO_TICKS(1500));
    wifi_mgr_prepare_deep_sleep();

    // 2. Cut LED power rails (external tip LED + OMGS3 onboard RGB_PWR IO34/IO35) and enable per-pin holds
    led_status_power_off();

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

    led_status_set(WAND_LED_WAKING);

    for (;;)
    {
        // Event-driven wakeup from BNO08x driver (avoids polling drift and enables tickless light sleep)
        if (!imu.data_available())
        {
            ESP_LOGW(TAG, "IMU data_available() timeout; waiting for reports...");
            continue;
        }

        int64_t now = esp_timer_get_time();

        // Handle explicit one-time calibration request while not mid-spell
        if (s_calibration_requested && (state == GestureState::IDLE || state == GestureState::SETTLING))
        {
            s_calibration_requested = false;
            run_one_time_calibration();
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
                    led_status_set(WAND_LED_ARMED);
                }
                else if (stillness_exceeded)
                {
                    process_and_emit_gesture(samples_since_trigger, now, gesture_start_ts);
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

    if (!imu.initialize())
    {
        ESP_LOGE(TAG, "BNO08x initialization failed!");
        return;
    }

    // Per CEVA/Hillcrest guidance: disable runtime dynamic calibration & autosave.
    // Saved DCD loads automatically from BNO085 flash, and stationary gyro bias
    // still updates automatically when the wand rests.
    imu.dynamic_calibration_autosave_disable();
    imu.dynamic_calibration_disable(BNO08xCalSel::all);

    imu.disable_all_reports();
    set_reports();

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
