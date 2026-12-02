#pragma once

#include <stdbool.h>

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
 *          250 ms of handheld stillness so lifting the wand never triggers a spell.
 *        - Aiming-cone filter: ignores motion when wand pitch is outside
 *          [-45 deg, +65 deg] from horizontal.
 *   3. Segments active spells using combined accel+gyro energy hysteresis
 *      (MIN_GESTURE_MS = 200 ms, stillness stop = 280 ms, zero-lag completion).
 *   4. Normalizes each capture into a 64-sample, 4-channel (x_norm, z_norm,
 *      dx, dz) arc-length resampled GestureWindow and passes its pointer
 *      zero-copy via g_fusion_queue.
 *   5. Enters ESP32-S3 deep sleep (waking on BNO085 HINTN motion interrupt)
 *      after sustained ON_TABLE inactivity when deep sleep is enabled.
 * -------------------------------------------------------------------------- */
void gesture_task_start(void);

// Enable or disable automatic ON_TABLE deep sleep (disabled in training capture mode).
void gesture_task_set_allow_deep_sleep(bool allow);

// Triggers the one-time CEVA/Hillcrest accel+gyro DCD calibration routine on
// the next IDLE cycle (persists calibration to BNO085 internal flash).
void gesture_task_request_calibration(void);

#ifdef __cplusplus
}
#endif
