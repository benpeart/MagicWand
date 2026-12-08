#pragma once

// =========================================================================
// Guided BNO08x calibration (CEVA/Hillcrest Doc 1000-4044 procedure)
//
// What: tracks the user through the one-time accelerometer + gyroscope
// calibration: hold the wand still in several clearly different orientations,
// then lay it flat and still, and only then report success.
// Why: the sensor's own accuracy flag can already read "medium" from an earlier
// calibration, so trusting it alone let the old routine save new calibration
// data after the wand merely sat still. This guide requires the poses the
// accelerometer actually needs before the result is accepted.
// Pure logic (no ESP-IDF) so it is unit-tested on a PC
// (test/test_imu_cal_guide_host.c); gesture_task.cpp feeds it sensor data and
// drives the LED/haptic feedback from the events it returns.
// =========================================================================

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAL_MIN_POSES           4      // Distinct orientations required
#define CAL_MAX_POSES           6
#define CAL_POSE_HOLD_MS        1000   // Each pose held still this long
#define CAL_POSE_MIN_ANGLE_DEG  45.0f  // Poses must differ by at least this much
#define CAL_POSE_DRIFT_DEG      10.0f  // Moving more than this restarts the hold
#define CAL_REST_MS             3000   // Final flat rest (gyro zero-rate bias)
#define CAL_TIMEOUT_MS          120000 // Whole procedure (2 min: posing by hand takes a while)

// Stillness thresholds for a hand-held pose (hand tremor stays below these).
#define CAL_STILL_GYRO_RAD_S    0.12f
#define CAL_STILL_LIN_ACC_MS2   0.35f

typedef enum
{
    CAL_PHASE_POSES = 0,   // Collecting distinct still orientations
    CAL_PHASE_REST,        // All poses done; waiting for flat rest
    CAL_PHASE_DONE,        // Success: caller saves the calibration
    CAL_PHASE_FAILED,      // Timed out (see failure)
} cal_phase_t;

typedef enum
{
    CAL_FAIL_NONE = 0,
    CAL_FAIL_TIMEOUT,      // Not enough poses / never rested in time
    CAL_FAIL_ACCURACY,     // Procedure followed but the sensor never reached medium accuracy
} cal_failure_t;

typedef enum
{
    CAL_EVT_NONE = 0,
    CAL_EVT_POSE_CAPTURED, // A new orientation was accepted (give the user feedback)
    CAL_EVT_POSES_DONE,    // Enough orientations; now lay it flat
    CAL_EVT_DONE,          // Success
    CAL_EVT_FAILED,        // Failure (see guide.failure)
} cal_event_t;

typedef struct
{
    cal_phase_t phase;
    cal_failure_t failure;
    uint32_t start_ms;
    uint8_t pose_count;
    float poses[CAL_MAX_POSES][3]; // Gravity "up" direction of each accepted pose

    bool holding;                  // Currently inside a still window
    uint32_t hold_start_ms;
    float hold_up[3];

    bool resting;
    uint32_t rest_start_ms;
} cal_guide_t;

void cal_guide_start(cal_guide_t *g, uint32_t now_ms);

// Feeds one sensor sample.
//   up          : gravity "up" direction in the sensor frame (cal_up_from_quat)
//   still       : wand is being held still (cal_is_still)
//   at_rest     : wand is lying still on a surface (BNO stability ON_TABLE/STATIONARY)
//   accuracy_ok : rotation vector, gyro and accel accuracy all medium or better
cal_event_t cal_guide_update(cal_guide_t *g, uint32_t now_ms, const float up[3],
                             bool still, bool at_rest, bool accuracy_ok);

// Sensor-frame direction of world "up" for a Game Rotation Vector quaternion
// (which orientation the wand is in, independent of heading).
void cal_up_from_quat(float w, float x, float y, float z, float up[3]);

// Whether a hand-held wand counts as still for a pose.
bool cal_is_still(float gyro_rad_s, float lin_acc_ms2);

// Angle between two unit vectors, degrees.
float cal_angle_deg(const float a[3], const float b[3]);

#ifdef __cplusplus
}
#endif
