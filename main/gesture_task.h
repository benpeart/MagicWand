#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * gesture_task_start()
 *
 * Real-time BNO085 acquisition, software-only arming, segmentation, 2D tip
 * trajectory canonicalization/arc-length resampling, and deep-sleep manager.
 *
 * PIPELINE OVERVIEW:
 *   1. Configures BNO085 at 100 Hz (Game Rotation Vector, Linear Accel,
 *      Calibrated Gyro) plus Stability Classifier at 20 Hz (~320 rps total).
 *      Dynamic calibration is kept DISABLED during runtime per CEVA/Hillcrest
 *      Doc 1000-4044; stationary gyro bias updates automatically at rest.
 *   2. Gates motion detection with a software-only arming pipeline:
 *        - SETTLING: after leaving ON_TABLE or waking from deep sleep, requires
 *          180 ms of handheld stillness inside the aiming cone, so lifting the
 *          wand never triggers a spell.
 *        - Aiming-cone filter: ignores motion that began with the wand pitch
 *          outside [-45 deg, +65 deg] from horizontal.
 *   3. Segments active spells using combined accel+gyro energy hysteresis
 *      (MIN_GESTURE_MS = 200 ms, zero-lag completion). 180 ms of stillness
 *      (relative to the spell's peak energy) ends a spell and arms the next one.
 *   4. Normalizes each capture into a 64-sample, 4-channel (x_norm, z_norm,
 *      dx, dz) arc-length resampled GestureWindow and passes its pointer
 *      zero-copy via g_fusion_queue.
 *   5. Enters ESP32-S3 deep sleep (waking on BNO085 HINTN motion interrupt)
 *      after sustained ON_TABLE inactivity.
 * -------------------------------------------------------------------------- */
void gesture_task_start(void);

/* --------------------------------------------------------------------------
 * gesture_imu_start()
 *
 * Starts the BNO085 (resuming it without a reset after deep sleep) and turns
 * its reports on. Call first in app_main, before NVS, the fuel gauge and the
 * queues, so the IMU's start-up overlaps theirs; gesture_task_start() then
 * finishes (battery check, calibration prompt, the task itself).
 * -------------------------------------------------------------------------- */
void gesture_imu_start(void);

// Sleep test (boot_profile.h): deep-sleep as if put down, with an extra timer
// wake after `seconds`, even on USB power. quiet: no logging on the next boot.
// motion: motion can wake it too, as in a real sleep (to catch false wakes).
void gesture_task_request_sleep_test(uint32_t seconds, bool quiet, bool motion);

// Requests the guided accelerometer + gyroscope calibration (Home Assistant
// "Calibrate IMU" button). It starts as soon as the wand is held still in the
// hand, and is saved to the BNO085's flash only if the user completed the poses
// and the sensor reached medium accuracy. The result is kept in wand_stats.
// See docs/setup_and_configuration.md for the user procedure.
void gesture_task_request_calibration(void);

// The segmentation and normalizer settings that shape a capture, written into
// buf as JSON object members (no braces). Returns the length, 0 if it did not fit.
size_t gesture_capture_settings_json(char *buf, size_t len);

// IMU health for Home Assistant diagnostics.
typedef struct
{
    // Whether the BNO085 is usable: "starting" (no valid report yet), "ok",
    // "stalled" (reports stopped arriving), "not_found" (init failed: missing,
    // miswired or dead). Shown in Home Assistant so a sensor fault is visible
    // without a serial cable.
    const char *imu_state;
    int8_t imu_accuracy;   // Game Rotation Vector accuracy 0-3 (unreliable..high), -1 unknown
    uint32_t imu_timeouts; // Times the BNO085 stopped delivering reports since boot
} gesture_diag_t;

void gesture_task_get_diag(gesture_diag_t *out);

#ifdef __cplusplus
}
#endif
