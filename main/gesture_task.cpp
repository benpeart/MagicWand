#define LOG_LOCAL_LEVEL ESP_LOG_INFO

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>
#include <esp_attr.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_log.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>
#include <math.h>
#include <string.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "bno08x_sh2.h"
#include "queues.h"
#include "data_types.h"
#include "gesture_normalize.h"
#include "wake_trace.h"
#include "gesture_task.h"
#include "led_status.h"
#include "haptic.h"
#include "spell_feedback.h"
#include "battery_fg.h"
#include "battery_guard.h"
#include "ota_update.h"
#include "wifi_mgr.h"
#include "ha_task.h"
#include "imu_cal_guide.h"
#include "wand_stats.h"
#include "wand_settings.h"
#include "boot_profile.h"
#include "power_log.h"
#include "raw_stream.h"

// =========================================================================
// Task & Timing Configuration
// =========================================================================
static const char *TAG = "gesture_task";
#define GESTURE_TASK_CORE       1
#define GESTURE_TASK_PRIORITY   4 // Lower than the BNO08x driver's service task
#define IMU_TASK_PRIORITY       5 // BNO08x driver service task (delivers reports)
#define IMU_REPORT_TIMEOUT_MS   3000 // No game rotation vector for this long: IMU stalled
#define GESTURE_TASK_STACK      (10 * 1024)

_Static_assert(configTICK_RATE_HZ == 1000, "CONFIG_FREERTOS_HZ must be 1000 Hz for accurate timing");

#define SAMPLE_PERIOD_US        (1000000 / IMU_RATE_HZ) // 10,000 us @ 100 Hz

// Combined orientation-invariant motion energy thresholds
#define MOVING_START_THRESH     1.0f
#define MOVING_STOP_THRESH      0.45f
#define SMOOTH_ALPHA            0.25f

// Segmentation & software-only arming parameters
// "Still" (energy below MOVING_STOP_THRESH for STILL_MS) arms the wand after a
// pickup, and ends a spell, which arms it for the next one. Back-to-back spells
// need just that one pause. The longest pause inside a good cast so far was
// 130 ms (docs/spell_detection_design.md §7).
#define STILL_MS                180
// Within a spell, "still" is relative: below STOP_REL x the spell's peak energy
// (or MOVING_STOP_THRESH, if higher). Easing the wand back slowly after a fast
// spell is still next to it, so the spell ends there instead of running into
// MAX_GESTURE_MS and being cut off.
#define STOP_REL                0.15f
#define MIN_GESTURE_MS          200   // Shorter motions are taps and twitches, not spells
#define MAX_GESTURE_MS          GESTURE_MS

// Aiming-cone pitch gate (degrees relative to horizontal world plane). It is
// checked where the motion began (the last still reading), not where the energy
// crosses MOVING_START_THRESH mid-swing, so moving the wand into position from
// outside the cone isn't a spell.
#define AIM_PITCH_MIN_DEG      (-45.0f)
#define AIM_PITCH_MAX_DEG      (+65.0f)

// The wand arms only when held still within these pitch limits ("ready"), so
// after a spell that ends outside them, bringing the wand back is just the way
// back. These two rules handle positioning moves (docs/spell_detection_design.md
// §7); tools/tune_detection.py --search rules tunes the limits on recorded sessions.
#define READY_PITCH_MIN_DEG    AIM_PITCH_MIN_DEG
#define READY_PITCH_MAX_DEG    AIM_PITCH_MAX_DEG

// BNO085 pins (main/Kconfig.projbuild, "IMU (BNO085) pins")
#define WAND_BNO_SCLK_GPIO      static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_SCLK)
#define WAND_BNO_MOSI_GPIO      static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_MOSI)
#define WAND_BNO_MISO_GPIO      static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_MISO)
#define WAND_BNO_CS_GPIO        static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_CS)
#define WAND_BNO_HINTN_GPIO     static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_HINTN)
#define WAND_BNO_RST_GPIO       static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_RST)
#define WAND_BNO_WAKE_GPIO      static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_WAKE)

// Enter deep sleep after 15 s continuously ON_TABLE. In hand the wand never
// sleeps, and once put down it usually stays down for minutes to hours, so a
// longer wait buys little. It was 45 s until 2.4.8: the power log showed that
// wait was ~45 of the ~55 s of a typical pickup (hardware_design.md §7).
#define DEEP_SLEEP_ON_TABLE_MS  15000

// Low-battery check while awake: two low readings this far apart shut the wand
// down, so a brief voltage dip under Wi-Fi load is not enough.
#define BATTERY_CHECK_PERIOD_US (60LL * 1000000LL)
#define BATTERY_LOW_READINGS    2
#define LOW_BATTERY_NOTICE_MS   1000 // Red blinks before a low-battery shutdown

// =========================================================================
// Latest BNO08x Reports
// =========================================================================
// SH-2 accuracy (status bits 0-1): 0 unreliable, 1 low, 2 medium, 3 high
#define IMU_ACCURACY_MED        2
#define IMU_ACCURACY_HIGH       3
#define IMU_ACCURACY_UNDEFINED  0xFF

// SH-2 stability classifier values, plus UNDEFINED before the first report
enum class ImuStability : uint8_t
{
    UNKNOWN = 0,
    ON_TABLE = 1,
    STATIONARY = 2,
    STABLE = 3,
    MOTION = 4,
    UNDEFINED = 0xFF,
};

struct ImuQuat
{
    float real, i, j, k;
    uint8_t accuracy;
};

struct ImuVec3
{
    float x, y, z;
    uint8_t accuracy;
};

// Written by the driver's service task (on_imu_report), read by gesture_task.
struct ImuLatest
{
    ImuQuat rv_game;   // Game Rotation Vector (no magnetometer)
    ImuVec3 lin_accel; // Linear acceleration, m/s^2
    ImuVec3 gyro;      // Calibrated gyroscope, rad/s
    ImuStability stability;
    uint32_t rv_seq;   // Counts game rotation vectors received
    int64_t rv_ts_us;  // When the BNO08x sampled the game rotation vector (0 = unknown)
    uint8_t rv_report_seq; // Its report sequence number
};

static ImuLatest s_imu = {
    {1.0f, 0.0f, 0.0f, 0.0f, IMU_ACCURACY_UNDEFINED},
    {0.0f, 0.0f, 0.0f, IMU_ACCURACY_UNDEFINED},
    {0.0f, 0.0f, 0.0f, IMU_ACCURACY_UNDEFINED},
    ImuStability::UNDEFINED,
    0,
    0,
    0,
};
static portMUX_TYPE s_imu_mux = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t s_gesture_task_handle = NULL;

static const char *imu_accuracy_str(uint8_t a)
{
    switch (a)
    {
    case 0: return "UNRELIABLE";
    case 1: return "LOW";
    case 2: return "MED";
    case 3: return "HIGH";
    default: return "UNDEFINED";
    }
}

// The BNO085 classes the wand as off the table (in hand). Until its first
// classification after a boot (UNKNOWN / UNDEFINED) the wand may well be lying
// on the table, so it must not arm then.
static bool stability_in_hand(ImuStability s)
{
    return s == ImuStability::STATIONARY || s == ImuStability::STABLE || s == ImuStability::MOTION;
}

static const char *imu_stability_str(ImuStability s)
{
    switch (s)
    {
    case ImuStability::UNKNOWN: return "UNKNOWN";
    case ImuStability::ON_TABLE: return "ON_TABLE";
    case ImuStability::STATIONARY: return "STATIONARY";
    case ImuStability::STABLE: return "STABLE";
    case ImuStability::MOTION: return "MOTION";
    default: return "UNDEFINED";
    }
}

// Runs on the driver's service task with the driver's lock held: copy and return.
static void on_imu_report(const sh2_SensorValue_t *v, void *arg)
{
    const uint8_t accuracy = v->status & 0x03;
    bool new_rv = false;

    taskENTER_CRITICAL(&s_imu_mux);
    switch (v->sensorId)
    {
    case SH2_GAME_ROTATION_VECTOR:
        s_imu.rv_game = {v->un.gameRotationVector.real, v->un.gameRotationVector.i,
                         v->un.gameRotationVector.j, v->un.gameRotationVector.k, accuracy};
        s_imu.rv_seq++;
        s_imu.rv_ts_us = (int64_t)v->timestamp;
        s_imu.rv_report_seq = v->sequence;
        new_rv = true;
        break;
    case SH2_LINEAR_ACCELERATION:
        s_imu.lin_accel = {v->un.linearAcceleration.x, v->un.linearAcceleration.y,
                           v->un.linearAcceleration.z, accuracy};
        break;
    case SH2_GYROSCOPE_CALIBRATED:
        s_imu.gyro = {v->un.gyroscope.x, v->un.gyroscope.y, v->un.gyroscope.z, accuracy};
        break;
    case SH2_STABILITY_CLASSIFIER:
        s_imu.stability = static_cast<ImuStability>(v->un.stabilityClassifier.classification);
        break;
    default:
        break;
    }
    taskEXIT_CRITICAL(&s_imu_mux);

    TaskHandle_t task = s_gesture_task_handle;
    if (new_rv && task != NULL)
        xTaskNotifyGive(task);
}

// Copies the latest reports. Returns true if a game rotation vector arrived
// since *last_seq (which is then updated).
static bool imu_snapshot(ImuLatest *out, uint32_t *last_seq)
{
    taskENTER_CRITICAL(&s_imu_mux);
    *out = s_imu;
    taskEXIT_CRITICAL(&s_imu_mux);
    const bool fresh = out->rv_seq != *last_seq;
    *last_seq = out->rv_seq;
    return fresh;
}

// Holds the longest capture (300 + 21 + 16 = 337 @ 100 Hz) plus the raw pre-roll.
// In PSRAM (~25 KB): internal RAM is kept for Wi-Fi, TLS and task stacks. Only
// tasks touch it, 100 times a second, which PSRAM handles easily.
#define RING_CAPACITY           RAW_CAPTURE_SAMPLES
EXT_RAM_BSS_ATTR static RawImuSample ring_buffer[RING_CAPACITY];
static int ring_head = 0;
static int ring_count = 0;

static volatile bool s_calibration_requested = false;

// Sleep test (boot_profile.h): seconds until the timer wake, 0 = none requested.
static volatile uint32_t s_sleep_test_s = 0;
static volatile bool s_sleep_test_quiet = false;
static volatile bool s_sleep_test_motion = false;

// Diagnostics read by ha_task from another core: single aligned words, no lock needed.
static volatile uint8_t s_last_accuracy = IMU_ACCURACY_UNDEFINED;
static volatile uint32_t s_imu_timeouts = 0;

enum ImuState : uint8_t
{
    IMU_STARTING,  // Before init finishes or the first valid quaternion
    IMU_OK,        // Valid reports are arriving
    IMU_STALLED,   // The last wait for a report timed out; clears on the next valid one
    IMU_NOT_FOUND, // bno08x_init() failed; gesture_task never started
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
// The driver re-sends these (and the calibration settings) itself if the BNO085 resets.
static void set_reports(void)
{
    // 100 Hz * 3 motion reports (~300 rps) + event-driven on-change stability classifier (5 Hz max)
    if (bno08x_enable_sensor(SH2_GAME_ROTATION_VECTOR, SAMPLE_PERIOD_US) != ESP_OK)
        ESP_LOGE(TAG, "Game Rotation Vector: FAILED");

    if (bno08x_enable_sensor(SH2_LINEAR_ACCELERATION, SAMPLE_PERIOD_US) != ESP_OK)
        ESP_LOGE(TAG, "Linear Accelerometer: FAILED");

    if (bno08x_enable_sensor(SH2_GYROSCOPE_CALIBRATED, SAMPLE_PERIOD_US) != ESP_OK)
        ESP_LOGE(TAG, "Calibrated Gyroscope: FAILED");

    sh2_SensorConfig_t stab_cfg = {};
    stab_cfg.changeSensitivityEnabled = true;
    stab_cfg.changeSensitivity = 0U;
    stab_cfg.reportInterval_us = 200000UL;
    if (bno08x_set_sensor_config(SH2_STABILITY_CLASSIFIER, &stab_cfg) != ESP_OK)
        ESP_LOGE(TAG, "Stability Classifier: FAILED");
}

// Per CEVA/Hillcrest guidance: no runtime dynamic calibration or autosave.
// Saved DCD loads automatically from BNO085 flash, and stationary gyro bias
// still updates automatically when the wand rests.
static void disable_dynamic_calibration(void)
{
    if (bno08x_set_dcd_autosave(false) != ESP_OK)
        ESP_LOGW(TAG, "Failed to disable BNO085 calibration autosave");
    if (bno08x_set_cal_config(0) != ESP_OK)
        ESP_LOGW(TAG, "Failed to disable BNO085 dynamic calibration");
}

static bool accuracy_ok(uint8_t a)
{
    return a == IMU_ACCURACY_MED || a == IMU_ACCURACY_HIGH;
}

static uint8_t accuracy_min(uint8_t a, uint8_t b, uint8_t c)
{
    uint8_t m = a;
    if (b < m) m = b;
    if (c < m) m = c;
    return m > IMU_ACCURACY_HIGH ? 0 : m;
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

    if (bno08x_set_cal_config(SH2_CAL_ACCEL | SH2_CAL_GYRO) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to enable accel+gyro dynamic calibration");
        result = WAND_CAL_FAILED_SAVE;
    }
    else
    {
        cal_guide_t guide;
        cal_guide_start(&guide, (uint32_t)(esp_timer_get_time() / 1000));
        cal_event_t ev = CAL_EVT_NONE;
        uint32_t last_seq = 0;
        ImuLatest latest;

        while (ev != CAL_EVT_DONE && ev != CAL_EVT_FAILED)
        {
            vTaskDelay(pdMS_TO_TICKS(50));
            if (!imu_snapshot(&latest, &last_seq))
                continue;

            const ImuQuat &rv = latest.rv_game;
            const ImuVec3 &acc = latest.lin_accel;
            const ImuVec3 &gyr = latest.gyro;

            float up[3];
            cal_up_from_quat(rv.real, rv.i, rv.j, rv.k, up);
            float gyro_mag = sqrtf(gyr.x * gyr.x + gyr.y * gyr.y + gyr.z * gyr.z);
            float acc_mag = sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z);
            bool at_rest = latest.stability == ImuStability::ON_TABLE ||
                           latest.stability == ImuStability::STATIONARY;
            bool acc_ok = accuracy_ok(rv.accuracy) && accuracy_ok(gyr.accuracy) && accuracy_ok(acc.accuracy);
            final_accuracy = accuracy_min(rv.accuracy, gyr.accuracy, acc.accuracy);

            ev = cal_guide_update(&guide, (uint32_t)(esp_timer_get_time() / 1000), up,
                                  cal_is_still(gyro_mag, acc_mag), at_rest, acc_ok);
            switch (ev)
            {
            case CAL_EVT_POSE_CAPTURED:
                ESP_LOGI(TAG, "Calibration pose %u captured", (unsigned)guide.pose_count);
                led_status_flash(WAND_LED_SUCCESS, 250);
                haptic_pulse(CONFIG_WAND_HAPTIC_PULSE_MS);
                break;
            case CAL_EVT_POSES_DONE:
                ESP_LOGI(TAG, "Calibration poses done; lay the wand flat and still");
                led_status_set_overlay(WAND_LED_CALIBRATING_REST); // Steady purple after the flash
                led_status_flash(WAND_LED_SUCCESS, 600);
                haptic_pulse(CONFIG_WAND_HAPTIC_PULSE_MS * 3);
                break;
            default:
                break;
            }
        }

        if (ev == CAL_EVT_DONE)
        {
            if (bno08x_save_dcd() == ESP_OK)
            {
                result = WAND_CAL_OK;
                ESP_LOGI(TAG, "IMU calibration saved to BNO085 flash (accuracy %u/3)", (unsigned)final_accuracy);
            }
            else
            {
                result = WAND_CAL_FAILED_SAVE;
                ESP_LOGE(TAG, "Saving the BNO085 calibration failed");
            }
        }
        else
        {
            result = (guide.failure == CAL_FAIL_ACCURACY) ? WAND_CAL_FAILED_ACCURACY : WAND_CAL_FAILED_TIMEOUT;
            ESP_LOGW(TAG, "IMU calibration failed (%s); keeping the previous calibration",
                     wand_stats_cal_result_str(result));
        }
    }

    disable_dynamic_calibration();

    led_status_set_overlay(WAND_LED_OFF);
    led_status_flash(result == WAND_CAL_OK ? WAND_LED_SUCCESS : WAND_LED_ERROR, 800);
    if (result == WAND_CAL_OK)
        haptic_pulse(CONFIG_WAND_HAPTIC_PULSE_MS * 3);
    wand_stats_set_calibration(result, final_accuracy);
    wifi_mgr_set_app_busy(false);
    ha_task_notify_diag_changed();
}

// =========================================================================
// Deep Sleep GPIO Hold Helpers (OMGS3 RTC GPIOs)
// =========================================================================
// With the driver running, bno08x_hold_pins_for_deep_sleep() parks and holds
// the BNO085's pins, and bno08x_init() releases them on the next boot. This
// does the same for a shutdown when the driver never started.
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
// test_timer_s > 0: a sleep test (boot_profile.h). The wand also wakes on a timer
// after that many seconds, and sleeps even on USB power with the web pages on.
static void enter_deep_sleep(uint32_t test_timer_s = 0, bool quiet = false, bool test_motion = false)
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
    if (ota_update_blocks_sleep() || (test_timer_s == 0 && (wifi_mgr_web_keeps_awake() || raw_stream_active())))
    {
        ESP_LOGD(TAG, "Deep sleep deferred (firmware update or web access on USB power)");
        return;
    }

    ESP_LOGI(TAG, "Wand ON_TABLE for %d s -> entering wake-on-motion deep sleep (HINTN=GPIO %d, WAKE=GPIO %d)",
             DEEP_SLEEP_ON_TABLE_MS / 1000, (int)WAND_BNO_HINTN_GPIO, (int)WAND_BNO_WAKE_GPIO);

    // 1. Flush pending HA events on Core 0, then save the known-AP table and stop Wi-Fi cleanly
    ha_task_prepare_sleep(pdMS_TO_TICKS(1500));
    wand_stats_flush(); // The wake counter (kept in RAM while awake)
    wifi_mgr_prepare_deep_sleep();

    // 2. Cut the status LED (LP5813 EN LOW / prototype gates LOW), the haptic gate,
    //    and OMGS3 onboard RGB_PWR IO34/IO35, with per-pin holds; force the
    //    MAX17048 fuel gauge into hibernate (3 uA) for the duration of deep sleep.
    led_status_power_off();
    haptic_power_off();
    battery_fg_prepare_deep_sleep();

    // 3. Put BNO085 into SH-2 Sleep with accel-only STABILITY_DETECTOR (~0.13 mA total!)
    //    and every other sensor off. The driver waits for the detector's first report
    //    (a wand still moving is refused) and drains queued reports so HINTN is HIGH.
    bno08x_wake_config_t wake = {};
    wake.sensor = SH2_STABILITY_DETECTOR;
    wake.interval_us = 100000UL;
    // The detector's first report ("entered stable") comes 0.5 to over 2.5 s
    // after it is enabled. If it comes after the ESP32-S3 is asleep, it pulls
    // HINTN low and wakes it at once. The wait ends as soon as it arrives.
    wake.stable_wait_ms = 5000UL;
    wake.disable_other_sensors = true;
    esp_err_t err = bno08x_sleep_until_motion(&wake);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "BNO085 wake-on-motion sleep aborted (%s: moved during settle?); restarting cleanly to resume networking",
                 esp_err_to_name(err));
        esp_restart();
        return;
    }

    // 4. Park and hold the BNO085's pins (CS, RST, PS0/WAKE high; SCLK/MOSI high;
    //    MISO pulled up), and enable the global digital GPIO deep-sleep hold so
    //    non-RTC pins (OMGS3 IO34/IO35, tip LEDs) remain latched across deep sleep.
    bno08x_hold_pins_for_deep_sleep();
    gpio_deep_sleep_hold_en();

    // 5. Arm EXT0 active-LOW wakeup on HINTN (GPIO 14 = RTC_GPIO14) FIRST so the
    //    pin is switched to the RTC IO mux before configuring RTC pull resistors.
    //    A sleep test wakes on its timer only, unless test_motion: then motion
    //    can wake it too, as in a real sleep (a wake before the timer is a
    //    motion wake, real or false).
    const bool motion_wake = !test_timer_s || test_motion;
    if (motion_wake)
        ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(WAND_BNO_HINTN_GPIO, 0));
    if (motion_wake && rtc_gpio_is_valid_gpio(WAND_BNO_HINTN_GPIO))
    {
        ESP_ERROR_CHECK(rtc_gpio_pulldown_dis(WAND_BNO_HINTN_GPIO));
        ESP_ERROR_CHECK(rtc_gpio_pullup_en(WAND_BNO_HINTN_GPIO));
    }

    // 6. Also wake periodically to check the battery, in case the wand lies
    //    untouched until the cell runs low (battery_guard_early_boot()).
    battery_guard_arm(BATTERY_GUARD_SLEEP_MOTION);
    if (test_timer_s)
        esp_sleep_enable_timer_wakeup((uint64_t)test_timer_s * 1000000ULL); // replaces the battery-check timer

    boot_profile_before_sleep(test_timer_s, quiet);
    power_log_sleep(test_timer_s ? PL_SLEEP_TEST : PL_SLEEP_MOTION);
    esp_deep_sleep_disable_rom_logging(); // Next wake only: the ROM's boot messages slow it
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
    led_status_flash(WAND_LED_ERROR, LOW_BATTERY_NOTICE_MS);
    vTaskDelay(pdMS_TO_TICKS(LOW_BATTERY_NOTICE_MS));
    ha_task_prepare_sleep(pdMS_TO_TICKS(1500));
    wand_stats_flush(); // The wake counter (kept in RAM while awake)
    wifi_mgr_prepare_deep_sleep();

    led_status_power_off();
    haptic_power_off();
    battery_fg_prepare_deep_sleep();

    // SH-2 sleep with every sensor off: the IMU's lowest-power state.
    if (imu_running)
    {
        bno08x_disable_all_sensors();
        bno08x_lock();
        const int rc = sh2_devSleep();
        bno08x_unlock();
        if (rc != SH2_OK)
            ESP_LOGW(TAG, "BNO08x sleep command failed; shutting down anyway");
        vTaskDelay(pdMS_TO_TICKS(50)); // Let the hub finish answering before its pins are latched
        bno08x_hold_pins_for_deep_sleep();
    }
    else
    {
        latch_bno_pins_for_deep_sleep();
    }
    gpio_deep_sleep_hold_en();
    battery_guard_arm(BATTERY_GUARD_SLEEP_SHUTDOWN);
    boot_profile_before_sleep(0, false);
    power_log_sleep(PL_SLEEP_SHUTDOWN);
    esp_deep_sleep_disable_rom_logging(); // Next wake only: the ROM's boot messages slow it
    esp_deep_sleep_start();
}

// =========================================================================
// Gesture Capture Processing Helper
// =========================================================================
// Sends one capture downstream: the raw readings from RAW_PREROLL_MS before the
// trigger to now, and (unless too_short) the normalized spell. Rejected
// captures go too, marked: the capture server keeps them, the recognizer
// drops them (they were not casts, so in everyday use nothing shows; with the
// status lights on they blink red). cut_off: the spell hit the time (or
// buffer) limit, so its end may be missing.
static void process_and_emit_gesture(int samples_since_trigger, int64_t now, int64_t gesture_start_ts,
                                     bool too_short, bool cut_off)
{
    // What the normalizer gets: PRE_TRIGGER_SAMPLES before the trigger to now.
    int norm_count = PRE_TRIGGER_SAMPLES + samples_since_trigger + 1;
    if (norm_count > ring_count)
        norm_count = ring_count;
    // What the raw capture holds: RAW_PREROLL_SAMPLES before the trigger to now.
    int raw_count = norm_count - PRE_TRIGGER_SAMPLES + RAW_PREROLL_SAMPLES;
    if (raw_count < norm_count)
        raw_count = norm_count;
    if (raw_count > ring_count)
        raw_count = ring_count;

    GestureWindow *win = gesture_window_acquire(pdMS_TO_TICKS(50));
    if (!win)
    {
        ESP_LOGW(TAG, "No free GestureWindow slots (downstream busy); dropping capture");
        spell_feedback_capture_rejected();
        return;
    }

    int start_idx = (ring_head - raw_count) % RING_CAPACITY;
    if (start_idx < 0)
        start_idx += RING_CAPACITY;
    const int copied = ring_copy_contiguous(start_idx, raw_count, win->raw);
    int onset = copied - 1 - samples_since_trigger;
    if (onset < 0)
        onset = 0;
    win->raw_count = (uint16_t)copied;
    win->norm_start = (uint16_t)(copied - norm_count);
    win->norm_count = (uint16_t)norm_count;
    win->onset_idx = (uint16_t)onset;
    win->timestamp_us = now;
    win->cut_off = cut_off ? 1 : 0;
    win->duration_ms = 0;
    win->total_arc_rad = 0.0f;
    win->rms_scale_rad = 0.0f;
    memset(win->samples, 0, sizeof(win->samples));

    int n = 0;
    if (too_short)
    {
        win->status = CAPTURE_TOO_SHORT;
        spell_feedback_capture_rejected();
    }
    else
    {
        n = normalize_raw_gesture(win->raw + win->norm_start, norm_count, onset - win->norm_start, win);
        win->status = (n == INFERENCE_WINDOW_SAMPLES) ? CAPTURE_OK : CAPTURE_ARC_TOO_SMALL;
    }

    if (win->status == CAPTURE_OK)
    {
        uint32_t total_ms = (uint32_t)((now - gesture_start_ts) / 1000LL);
        ESP_LOGI(TAG, "Emitted %d-pt 2D gesture (raw=%d, active=%u ms, total=%u ms, arc=%.2f rad, rms=%.2f rad)",
                 n, norm_count, (unsigned)win->duration_ms, (unsigned)total_ms,
                 win->total_arc_rad, win->rms_scale_rad);
    }
    else if (win->status == CAPTURE_ARC_TOO_SMALL)
    {
        ESP_LOGI(TAG, "Gesture rejected by normalizer (arc < %.2f rad or degenerate, raw=%d)",
                 MIN_GESTURE_ARC_RAD, norm_count);
        spell_feedback_capture_rejected();
        wand_stats_spell_rejected();
    }

    if (xQueueSend(g_fusion_queue, &win, pdMS_TO_TICKS(50)) != pdTRUE)
    {
        ESP_LOGW(TAG, "g_fusion_queue send failed; releasing window");
        gesture_window_release(win);
    }
}

// The settings that shape a capture, as JSON members (wifi_capture_task sends
// them with each capture, so the PC knows what produced its data).
size_t gesture_capture_settings_json(char *buf, size_t len)
{
    const int n = snprintf(buf, len,
        "\"imu_rate_hz\":%d,\"pre_trigger_ms\":%d,\"raw_preroll_ms\":%d,\"max_gesture_ms\":%d,"
        "\"post_padding_ms\":%d,\"min_gesture_ms\":%d,\"still_ms\":%d,\"stop_rel\":%.3f,"
        "\"moving_start_thresh\":%.3f,\"moving_stop_thresh\":%.3f,\"smooth_alpha\":%.3f,"
        "\"aim_pitch_min_deg\":%.1f,\"aim_pitch_max_deg\":%.1f,\"aim_at_onset\":1,"
        "\"ready_pitch_min_deg\":%.1f,\"ready_pitch_max_deg\":%.1f,"
        "\"motion_accel_ref_mps2\":%.3f,\"motion_gyro_ref_radps\":%.3f,"
        "\"trim_margin_ms\":%d,\"trim_energy_thresh\":%.3f,\"min_gesture_arc_rad\":%.3f,"
        "\"tip_rms_floor_rad\":%.3f,\"shaft_axis\":[%.3f,%.3f,%.3f],\"samples\":%d",
        IMU_RATE_HZ, PRE_TRIGGER_MS, RAW_PREROLL_MS, MAX_GESTURE_MS, POST_PADDING_MS, MIN_GESTURE_MS,
        STILL_MS, (double)STOP_REL, (double)MOVING_START_THRESH, (double)MOVING_STOP_THRESH, (double)SMOOTH_ALPHA,
        (double)AIM_PITCH_MIN_DEG, (double)AIM_PITCH_MAX_DEG, (double)READY_PITCH_MIN_DEG,
        (double)READY_PITCH_MAX_DEG, (double)MOTION_ACCEL_REF_MPS2,
        (double)MOTION_GYRO_REF_RADPS, TRIM_MARGIN_MS, (double)TRIM_ENERGY_THRESH,
        (double)MIN_GESTURE_ARC_RAD, (double)TIP_RMS_FLOOR_RAD, (double)WAND_SHAFT_AXIS_X,
        (double)WAND_SHAFT_AXIS_Y, (double)WAND_SHAFT_AXIS_Z, INFERENCE_WINDOW_SAMPLES);
    return (n > 0 && (size_t)n < len) ? (size_t)n : 0;
}

// =========================================================================
// Gesture State Machine
// =========================================================================
enum class GestureState
{
    SETTLING,   // Just picked up from table or booted; waiting to be held still, ready
    IDLE,       // Armed and ready for spell motion
    ACTIVE,     // Motion that began inside the aiming cone; collecting samples
    COMPLETING, // Max duration hit while still moving; collecting brief tail
    COOLDOWN    // After a spell that ended outside the ready limits or was cut off mid-motion
                // (length limit), or while a spell's effect plays (its vibration shakes the
                // IMU): waiting to be held still, ready, to re-arm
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
    int64_t armable_still_start_ts = 0; // boot profile: settle timing that ignores ON_TABLE
    // The motion energy's two parts, smoothed alike. After a wake by motion the
    // linear acceleration is wrong until the BNO085's gravity estimate has
    // caught up with the pickup (1-4 m/s^2 for seconds with the hand still), so
    // until it has once settled, the detector (arming included) judges motion
    // by the rotation part alone.
    float smoothed_accel_part = 0.0f, smoothed_gyro_part = 0.0f;
    bool accel_trusted = strcmp(boot_profile_cause(), "motion") != 0;
    int64_t accel_settle_ts = 0;
    // Boot profile: when each part alone first stayed still (0 = not still, -1 = marked).
    int64_t bp_accel_still_ts = 0, bp_gyro_still_ts = 0;
    bool first_report = true;
    float smoothed_motion_energy = 0.0f;
    float still_pitch_deg = 0.0f; // Pitch at the last still reading: where a motion began
    float spell_peak_energy = 0.0f; // Highest smoothed energy since the spell started

    int samples_since_trigger = 0;
    bool imu_ready = false;
    ImuStability last_stability = ImuStability::UNDEFINED;
    uint32_t last_rv_seq = 0;
    ImuLatest latest;

    int64_t next_battery_check_ts = esp_timer_get_time() + BATTERY_CHECK_PERIOD_US;
    int low_battery_readings = 0;

    led_status_set(WAND_LED_WAKING);
    wake_trace_begin();

    for (;;)
    {
        // Low-battery shutdown, checked before waiting for IMU data so a stalled
        // IMU can't prevent it. Never in the middle of a spell or a firmware update.
        const int64_t loop_ts = esp_timer_get_time();
        if (loop_ts >= next_battery_check_ts)
        {
            next_battery_check_ts = loop_ts + BATTERY_CHECK_PERIOD_US;
            low_battery_readings = battery_guard_is_critical() ? low_battery_readings + 1 : 0;
            led_status_set_low_battery(battery_guard_is_low());
            if (low_battery_readings >= BATTERY_LOW_READINGS && state != GestureState::ACTIVE &&
                state != GestureState::COMPLETING && !ota_update_blocks_sleep())
            {
                enter_low_battery_shutdown(true);
            }
        }

        // Event-driven: on_imu_report() notifies on every game rotation vector
        // (avoids polling drift and lets the CPU light-sleep between samples)
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(IMU_REPORT_TIMEOUT_MS)) == 0)
        {
            ESP_LOGW(TAG, "No IMU report for %d ms; waiting for reports...", IMU_REPORT_TIMEOUT_MS);
            s_imu_timeouts = s_imu_timeouts + 1;
            s_imu_state = IMU_STALLED;
            continue;
        }

        if (first_report)
        {
            first_report = false;
            boot_profile_mark(BP_FIRST_REPORT);
        }

        if (s_sleep_test_s)
        {
            const uint32_t secs = s_sleep_test_s;
            s_sleep_test_s = 0;
            ESP_LOGI(TAG, "Sleep test: deep sleep with a %u s timer wake", (unsigned)secs);
            enter_deep_sleep(secs, s_sleep_test_quiet, s_sleep_test_motion);
            continue; // Sleep was refused (e.g. firmware update pending)
        }

        int64_t now = esp_timer_get_time();

        // Power log: the time since the last report went to the state the wand was in.
        power_log_account(last_stability == ImuStability::ON_TABLE ? PL_TABLE
                          : state == GestureState::SETTLING        ? PL_HAND
                          : (state == GestureState::ACTIVE || state == GestureState::COMPLETING) ? PL_CAST
                                                                   : PL_ARMED,
                          wifi_mgr_is_connected(), raw_stream_active());

        // Calibration starts only once the wand is armed in the hand (IDLE, not on
        // the table), so a request made while it lies on the table waits for the user.
        if (s_calibration_requested && state == GestureState::IDLE &&
            last_stability != ImuStability::ON_TABLE)
        {
            s_calibration_requested = false;
            run_guided_calibration();
            state = GestureState::SETTLING;
            settle_still_start_ts = 0;
            continue;
        }

        // Gate specifically on fresh Game Rotation Vector to prevent stale-quaternion skew
        if (!imu_snapshot(&latest, &last_rv_seq))
            continue;

        const ImuQuat &game_rv = latest.rv_game;
        const ImuVec3 &lin_accel = latest.lin_accel;
        const ImuVec3 &gyro = latest.gyro;

        // Guard against invalid startup quaternion
        float quat_norm2 = game_rv.real * game_rv.real + game_rv.i * game_rv.i +
                           game_rv.j * game_rv.j + game_rv.k * game_rv.k;
        if (!isfinite(quat_norm2) || quat_norm2 < 0.25f)
            continue;

        s_last_accuracy = game_rv.accuracy;
        s_imu_state = IMU_OK;

        if (!imu_ready)
        {
            imu_ready = true;
            boot_profile_mark(BP_QUAT_VALID);
            ESP_LOGI(TAG, "BNO08x quaternion valid (accuracy=%s), waiting for pickup settle",
                     imu_accuracy_str(game_rv.accuracy));
        }

        RawImuSample s = {};
        // The BNO08x's own sample time: the task runs a variable time after it
        // (light sleep, other work), which would add jitter to the timing.
        s.timestamp_us = latest.rv_ts_us > 0 ? latest.rv_ts_us : now;
        s.accuracy = game_rv.accuracy;
        s.stability = static_cast<uint8_t>(latest.stability);
        s.seq = latest.rv_report_seq;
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
        if (wake_trace_add(&s, static_cast<uint8_t>(state)))
            ha_task_notify_diag_changed(); // ha_task sends the trace

        // Writing a firmware update to flash stalls the IMU readings, and what
        // does come through looks like motion: an untouched wand would arm and
        // cast a "spell". Ignore motion until the upload ends (a finished one
        // restarts the wand; after a failed one it re-arms like after a pickup).
        if (ota_update_receiving())
        {
            if (state != GestureState::SETTLING)
            {
                if (state == GestureState::ACTIVE || state == GestureState::COMPLETING)
                    wifi_mgr_set_app_busy(false);
                state = GestureState::SETTLING;
                led_status_set(WAND_LED_WAKING);
            }
            settle_still_start_ts = 0;
            on_table_since_ts = 0;
            continue;
        }

        // Track BNO085 stability classifier for pickup gating and ON_TABLE deep sleep
        const ImuStability stability = latest.stability;
        if (stability != ImuStability::UNDEFINED)
        {
            boot_profile_mark(BP_STAB_FIRST);
            boot_profile_set_first_class(imu_stability_str(stability));
        }
        if (stability != last_stability)
        {
            ESP_LOGI(TAG, "Stability: %s -> %s",
                     imu_stability_str(last_stability),
                     imu_stability_str(stability));

            if (last_stability == ImuStability::ON_TABLE &&
                stability != ImuStability::ON_TABLE)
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
            last_stability = stability;
        }

        if (stability == ImuStability::ON_TABLE)
        {
            if (on_table_since_ts == 0)
                on_table_since_ts = now;
            else if ((now - on_table_since_ts) >= (int64_t)DEEP_SLEEP_ON_TABLE_MS * 1000LL)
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

        {
            const float a2 = s.ax * s.ax + s.ay * s.ay + s.az * s.az;
            const float g2 = s.gx * s.gx + s.gy * s.gy + s.gz * s.gz;
            const float a_part = (isfinite(a2) && a2 > 0.0f) ? sqrtf(a2) / MOTION_ACCEL_REF_MPS2 : 0.0f;
            const float g_part = (isfinite(g2) && g2 > 0.0f) ? sqrtf(g2) / MOTION_GYRO_REF_RADPS : 0.0f;
            smoothed_accel_part = (1.0f - SMOOTH_ALPHA) * smoothed_accel_part + SMOOTH_ALPHA * a_part;
            smoothed_gyro_part = (1.0f - SMOOTH_ALPHA) * smoothed_gyro_part + SMOOTH_ALPHA * g_part;
        }
        if (!accel_trusted)
        {
            if (smoothed_accel_part >= MOVING_STOP_THRESH)
                accel_settle_ts = 0;
            else if (accel_settle_ts == 0)
                accel_settle_ts = now;
            else if ((now - accel_settle_ts) >= (int64_t)STILL_MS * 1000LL)
            {
                accel_trusted = true;
                ESP_LOGI(TAG, "Linear acceleration settled after the wake: detector uses it again");
            }
        }
        // What the detector judges motion by.
        const float detect_energy = accel_trusted ? smoothed_motion_energy : smoothed_gyro_part;

        // Boot profile: which part of the energy keeps a just-woken wand from
        // counting as still, the rotation or the linear acceleration.
        if (bp_accel_still_ts >= 0 || bp_gyro_still_ts >= 0)
        {
            struct { float e; int64_t *ts; bp_mark_t mark; } parts[] = {
                {smoothed_accel_part, &bp_accel_still_ts, BP_ACCEL_STILL},
                {smoothed_gyro_part, &bp_gyro_still_ts, BP_GYRO_STILL},
            };
            for (auto &p : parts)
            {
                if (*p.ts < 0)
                    continue;
                if (p.e >= MOVING_STOP_THRESH)
                    *p.ts = 0;
                else if (*p.ts == 0)
                    *p.ts = now;
                else if ((now - *p.ts) >= (int64_t)STILL_MS * 1000LL)
                {
                    boot_profile_mark(p.mark);
                    *p.ts = -1; // done for this boot
                }
            }
        }

        const bool motion_above_start = (detect_energy > MOVING_START_THRESH);
        const bool motion_below_stop  = (detect_energy < MOVING_STOP_THRESH);

        const float pitch_deg = compute_wand_pitch_deg(s.qw, s.qx, s.qy, s.qz);
        const bool ready_pitch = (pitch_deg >= READY_PITCH_MIN_DEG && pitch_deg <= READY_PITCH_MAX_DEG);
        if (motion_below_stop)
            still_pitch_deg = pitch_deg;

        // Boot profile: when the wand was first in hand, and first in hand
        // pointing forward, so a slow arm can be split into its causes.
        if (stability_in_hand(stability))
        {
            boot_profile_mark(BP_OFF_TABLE);
            if (ready_pitch)
                boot_profile_mark(BP_AIMED);
        }

        // Boot profile: when the wand could first have armed if it were in hand
        // (the same settle as SETTLING, without the ON_TABLE condition), so wake
        // time can be measured with the wand lying on a desk.
        if (armable_still_start_ts >= 0)
        {
            if (!motion_below_stop)
                armable_still_start_ts = 0;
            else if (armable_still_start_ts == 0)
                armable_still_start_ts = now;
            else if ((now - armable_still_start_ts) >= (int64_t)STILL_MS * 1000LL &&
                     ring_count >= PRE_TRIGGER_SAMPLES)
            {
                boot_profile_mark(BP_ARMABLE);
                ha_task_notify_diag_changed(); // ha_task sends the boot profile once MQTT is up
                armable_still_start_ts = -1; // done for this boot
            }
        }

        // =====================================================================
        // State Machine
        // =====================================================================
        switch (state)
        {
        case GestureState::SETTLING:
        {
            if (motion_below_stop && ready_pitch && stability_in_hand(stability))
            {
                if (settle_still_start_ts == 0)
                    settle_still_start_ts = now;
                else if ((now - settle_still_start_ts) >= (int64_t)STILL_MS * 1000LL &&
                         ring_count >= PRE_TRIGGER_SAMPLES)
                {
                    boot_profile_mark(BP_ARMED);
                    ha_task_notify_diag_changed(); // The boot profile of a pickup waits for this
                    ESP_LOGI(TAG, "Settled -> IDLE (armed)");
                    state = GestureState::IDLE;
                    led_status_set(WAND_LED_ARMED);
                }
            }
            else
            {
                settle_still_start_ts = 0;
                if (stability == ImuStability::ON_TABLE)
                    led_status_set(WAND_LED_OFF);
            }
            break;
        }

        case GestureState::IDLE:
        {
            if (stability == ImuStability::ON_TABLE)
            {
                led_status_set(WAND_LED_OFF);
                break;
            }

            if (spell_feedback_blocks_motion())
            {
                state = GestureState::COOLDOWN;
                cooldown_still_start_ts = 0;
                led_status_set(WAND_LED_WAKING);
                break;
            }

            if (motion_above_start && ring_count >= PRE_TRIGGER_SAMPLES)
            {
                if (still_pitch_deg < AIM_PITCH_MIN_DEG || still_pitch_deg > AIM_PITCH_MAX_DEG)
                {
                    ESP_LOGD(TAG, "Motion ignored: began outside aiming cone (pitch=%.1f deg)", still_pitch_deg);
                    break;
                }

                ESP_LOGI(TAG, "IDLE -> ACTIVE (energy=%.2f, pitch=%.1f deg, began at %.1f deg)",
                         detect_energy, pitch_deg, still_pitch_deg);
                state = GestureState::ACTIVE;
                wifi_mgr_set_app_busy(true); // Defer roaming scans until the spell is done
                gesture_start_ts = now;
                stillness_start_ts = 0;
                samples_since_trigger = 0;
                spell_peak_energy = detect_energy;
                led_status_set(WAND_LED_ACTIVE);
            }
            break;
        }

        case GestureState::ACTIVE:
        {
            samples_since_trigger++;
            spell_peak_energy = fmaxf(spell_peak_energy, detect_energy);

            if (detect_energy < fmaxf(MOVING_STOP_THRESH, STOP_REL * spell_peak_energy))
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
                ((now - stillness_start_ts) >= (int64_t)STILL_MS * 1000LL);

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
                    process_and_emit_gesture(samples_since_trigger, now, gesture_start_ts, true, false);
                    state = GestureState::IDLE;
                    wifi_mgr_set_app_busy(false);
                    led_status_set(WAND_LED_ARMED);
                }
                else if (stillness_exceeded)
                {
                    // The pause that ended this spell also arms the next one, if the
                    // wand is ready; otherwise it waits to be brought back.
                    process_and_emit_gesture(samples_since_trigger, now, gesture_start_ts, false, false);
                    wifi_mgr_set_app_busy(false);
                    if (ready_pitch)
                    {
                        state = GestureState::IDLE;
                        led_status_set(WAND_LED_ARMED);
                    }
                    else
                    {
                        state = GestureState::COOLDOWN;
                        cooldown_still_start_ts = 0;
                        led_status_set(WAND_LED_WAKING);
                    }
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
                process_and_emit_gesture(samples_since_trigger, now, gesture_start_ts, false, true);
                wifi_mgr_set_app_busy(false);
                state = GestureState::COOLDOWN;
                cooldown_still_start_ts = 0;
                led_status_set(WAND_LED_WAKING); // Not ready until it has been held still
            }
            break;
        }

        case GestureState::COOLDOWN:
        {
            if (motion_below_stop && ready_pitch)
            {
                if (cooldown_still_start_ts == 0)
                    cooldown_still_start_ts = now;
                else if ((now - cooldown_still_start_ts) >= (int64_t)STILL_MS * 1000LL &&
                         !spell_feedback_blocks_motion())
                {
                    ESP_LOGD(TAG, "COOLDOWN -> IDLE");
                    state = GestureState::IDLE;
                    led_status_set(WAND_LED_ARMED);
                }
            }
            else
            {
                cooldown_still_start_ts = 0;
            }
            break;
        }
        }

        // Development: the reading and what the detector made of it (raw_stream.h).
        raw_stream_push(&s, static_cast<uint8_t>(state), smoothed_motion_energy, now);
    }
}

void gesture_task_request_sleep_test(uint32_t seconds, bool quiet, bool motion)
{
    s_sleep_test_quiet = quiet;
    s_sleep_test_motion = motion;
    s_sleep_test_s = seconds;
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
    out->imu_accuracy = (acc <= IMU_ACCURACY_HIGH) ? (int8_t)acc : (int8_t)-1;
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

// gesture_imu_start() result, for gesture_task_start().
static esp_err_t s_imu_err = ESP_ERR_INVALID_STATE;

void gesture_imu_start(void)
{
    // EXT0 wake left HINTN on the RTC IO mux; return it to the GPIO matrix
    // (bno08x_init() releases the other pins' deep-sleep holds itself)
    if (rtc_gpio_is_valid_gpio(WAND_BNO_HINTN_GPIO))
        rtc_gpio_deinit(WAND_BNO_HINTN_GPIO);

    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0)
    {
        ESP_LOGI(TAG, "Woke from deep sleep via BNO085 wake-on-motion (HINTN GPIO %d)", (int)WAND_BNO_HINTN_GPIO);
    }

    ESP_LOGI(TAG, "Initializing BNO08x IMU (DI=%d, SDA=%d, SCL=%d, CS=%d, WAKE=%d, RST=%d, HINT=%d)...",
             CONFIG_WAND_BNO_PIN_MOSI, CONFIG_WAND_BNO_PIN_MISO, CONFIG_WAND_BNO_PIN_SCLK,
             CONFIG_WAND_BNO_PIN_CS, CONFIG_WAND_BNO_PIN_WAKE, CONFIG_WAND_BNO_PIN_RST,
             CONFIG_WAND_BNO_PIN_HINTN);

    bno08x_config_t imu_cfg = BNO08X_CONFIG_DEFAULT();
    imu_cfg.spi_host = SPI2_HOST;
    imu_cfg.pin_sclk = WAND_BNO_SCLK_GPIO;
    imu_cfg.pin_mosi = WAND_BNO_MOSI_GPIO;
    imu_cfg.pin_miso = WAND_BNO_MISO_GPIO;
    imu_cfg.pin_cs = WAND_BNO_CS_GPIO;
    imu_cfg.pin_hintn = WAND_BNO_HINTN_GPIO;
    imu_cfg.pin_rst = WAND_BNO_RST_GPIO;
    imu_cfg.pin_wake = WAND_BNO_WAKE_GPIO;
    imu_cfg.task_priority = IMU_TASK_PRIORITY;
    imu_cfg.task_core = GESTURE_TASK_CORE; // Core 1, away from Wi-Fi on core 0
    // After deep sleep the BNO085 is still running (asleep, watching for motion;
    // see enter_deep_sleep()), so take it over instead of resetting it: a reset
    // and reboot costs ~150 ms of wake time. The driver resets it if it doesn't answer.
    imu_cfg.resume = (esp_reset_reason() == ESP_RST_DEEPSLEEP);
    boot_profile_mark(BP_IMU_INIT_START);
    s_imu_err = bno08x_init(&imu_cfg, on_imu_report, NULL, NULL);
    if (s_imu_err != ESP_OK)
        return; // Reported (and the battery still checked) by gesture_task_start()
    boot_profile_mark(BP_IMU_INIT_DONE);

    disable_dynamic_calibration();
    set_reports();
    // A resumed BNO085 still has its wake-on-motion stability detector enabled.
    if (imu_cfg.resume && bno08x_disable_sensor(SH2_STABILITY_DETECTOR) != ESP_OK)
        ESP_LOGW(TAG, "Failed to disable the BNO085 wake-on-motion detector");
    boot_profile_mark(BP_REPORTS_ON);

    // How sensitive the wake on motion is (boot profile), once per restart: its
    // threshold and duration decide how much of a pickup it takes to wake.
    if (!imu_cfg.resume)
    {
        uint32_t words[4] = {};
        uint16_t n = 4;
        bno08x_lock();
        const int rc = sh2_getFrs(STABILITY_DETECTOR_CONFIG, words, &n);
        bno08x_unlock();
        boot_profile_set_wake_cfg(words, n, rc == SH2_OK ? 0 : rc);
    }
}

void gesture_task_start(void)
{
    const bool imu_ok = (s_imu_err == ESP_OK);

    // A wand that boots (or wakes) on a nearly empty battery shuts down before
    // Wi-Fi starts. Checked even without an IMU, so the cell is still protected.
    if (battery_guard_is_critical())
        enter_low_battery_shutdown(imu_ok);
    led_status_set_low_battery(battery_guard_is_low()); // The "not ready" yellow blinks

    if (!imu_ok)
    {
        ESP_LOGE(TAG, "BNO08x initialization failed: %s", esp_err_to_name(s_imu_err));
        s_imu_state = IMU_NOT_FOUND;
        return;
    }

    // Until a guided calibration has succeeded, run it on the first pickup after a
    // power-on/reset (not after every deep-sleep wake, which would be a nuisance).
    wand_stats_t stats;
    wand_stats_get(&stats);
    if (wand_settings_get()->cal_prompt && !stats.cal_ok_ever &&
        esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UNDEFINED)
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
        &s_gesture_task_handle,
        GESTURE_TASK_CORE);

    ESP_LOGI(TAG, "gesture_task started on Core %d", GESTURE_TASK_CORE);
}
