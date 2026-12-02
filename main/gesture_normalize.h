#pragma once

#include <stdint.h>
#include "data_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// Wand Physical Mounting Geometry (BNO085 Sensor Body Frame)
// =========================================================================
// On the Adafruit BNO085 breakout mounted in this wand:
//   +X silkscreen arrow points toward the handle (bottom),
//   +Y silkscreen arrow points right,
//   +Z silkscreen dot points out of the board.
// Therefore the unit vector pointing along the wand shaft toward the tip is -X.
#define WAND_SHAFT_AXIS_X (-1.0f)
#define WAND_SHAFT_AXIS_Y (0.0f)
#define WAND_SHAFT_AXIS_Z (0.0f)

// =========================================================================
// Motion Energy, Trimming & Arc-Length Normalization Parameters
// =========================================================================
// Combined orientation-invariant motion energy:
//   energy = ||a_lin|| / MOTION_ACCEL_REF + ||gyro|| / MOTION_GYRO_REF
#define MOTION_ACCEL_REF_MPS2   (2.0f)
#define MOTION_GYRO_REF_RADPS   (1.5f)

// Trim dead stillness around the active gesture before arc-length resampling
#define TRIM_MARGIN_MS          (40)
#define TRIM_ENERGY_THRESH      (0.50f)

// Minimum 2D angular travel (radians) required for a valid spell (~20 deg).
// Filters out casual bumps while accepting crisp Lumos / Nox / Expelliarmus flicks.
#define MIN_GESTURE_ARC_RAD     (0.35f)

// Soft RMS scale floor (radians) to prevent tiny jitters from scaling up to +/-1.0
#define TIP_RMS_FLOOR_RAD       (0.15f)

// Raw IMU sample captured in sensor body frame
typedef struct
{
    int64_t timestamp_us; // monotonic timestamp in microseconds
    float ax, ay, az;     // linear acceleration in sensor body frame (m/s^2)
    float gx, gy, gz;     // calibrated gyroscope in sensor body frame (rad/s)
    float qw, qx, qy, qz; // BNO08x Game Rotation Vector (body -> world unit quaternion)
} RawImuSample;

// Computes combined orientation-invariant motion energy from linear accel and gyro magnitudes.
float compute_motion_energy(float ax, float ay, float az, float gx, float gy, float gz);

// Computes current wand shaft pitch relative to horizontal world plane in degrees
// (+90 = straight up, 0 = level, -90 = straight down). Used by the aiming-cone filter.
float compute_wand_pitch_deg(float qw, float qx, float qy, float qz);

// Transforms a raw IMU capture into a 64-sample, 4-channel, arc-length resampled
// 2D tip trajectory (x_norm, z_norm, dx, dz) in the Wand-Aimed Gravity-Leveled
// canonical frame built from the mean aiming vector of the active gesture.
//
// Returns INFERENCE_WINDOW_SAMPLES (64) on success, or 0 if invalid / arc too short.
int normalize_raw_gesture(const RawImuSample *raw, int count, int onset_hint_idx, GestureWindow *out);

#ifdef __cplusplus
}
#endif
