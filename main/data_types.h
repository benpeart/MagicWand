#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// IMU & Capture Window Timing
// =========================================================================
// 100 Hz keeps total BNO085 SH2 traffic (~320 reports/sec) comfortably below
// the sensor's ~600 rps saturation point while capturing >99% of human wand
// motion bandwidth (<20 Hz).
#define IMU_RATE_HZ              100

#define PRE_TRIGGER_MS           200
#define PRE_TRIGGER_SAMPLES      (((IMU_RATE_HZ * PRE_TRIGGER_MS) / 1000) + 1)

#define GESTURE_MS               3000
#define GESTURE_SAMPLES          (((IMU_RATE_HZ * GESTURE_MS) / 1000) + 1)

#define POST_PADDING_MS          150
#define POST_PADDING_SAMPLES     (((IMU_RATE_HZ * POST_PADDING_MS) / 1000) + 1)

// =========================================================================
// Normalized ML Input Geometry: [1, 64, 1, 4]
// =========================================================================
// Arc-length resampled 2D tip trajectory in the Wand-Aimed Gravity-Leveled
// canonical frame. Invariant to static/dynamic shaft roll, compass yaw,
// wrist-vs-arm lever length, casting speed, and sweep vigor.
#define INFERENCE_WINDOW_SAMPLES 64
#define GESTURE_FEATURE_CHANNELS 4

typedef struct
{
    float x_norm; // Centered, isotropically scaled horizontal tip angle (caster right = +)
    float z_norm; // Centered, isotropically scaled vertical tip angle (caster up = +)
    float dx;     // Unit step tangent X along the arc-length resampled curve
    float dz;     // Unit step tangent Z along the arc-length resampled curve
} GestureSample;

// Complete normalized gesture window passed by pointer via g_fusion_queue
// (backed by a static ping-pong pool in queues.cpp to avoid large queue copies).
typedef struct
{
    int64_t timestamp_us;   // Capture completion timestamp (us since boot)
    uint32_t duration_ms;   // Active motion duration prior to arc-length resampling
    float total_arc_rad;    // Total 2D angular path length traced by wand tip (rad)
    float rms_scale_rad;    // Shared isotropic RMS scale divisor applied (rad)
    GestureSample samples[INFERENCE_WINDOW_SAMPLES];
} GestureWindow;

// =========================================================================
// Recognized Spell Classes (8 Core + 2 Optional + Negative/None)
// =========================================================================
// Ensure your TFLite model output indices match this enum ordering (index 0 = negative/none).
typedef enum
{
    GESTURE_NONE = 0,
    GESTURE_LUMOS,              // Straight vertical UP
    GESTURE_NOX,                // Straight vertical DOWN
    GESTURE_AVADA_KEDAVRA,      // Lightning bolt
    GESTURE_ARRESTO_MOMENTUM,   // Tall 'M'
    GESTURE_APARECIUM,          // Closed triangle
    GESTURE_EXPECTO_PATRONUM,   // CCW circle
    GESTURE_WINGARDIUM_LEVIOSA, // Smooth S-wave + upward flick
    GESTURE_EXPELLIARMUS,       // Crisp '┐' right-then-down corner
    GESTURE_RIDDIKULUS,         // Optional #9: horizontal flat trough
    GESTURE_MORSMORDE,          // Optional #10: vertical self-crossing teardrop loop
    GESTURE_COUNT
} GestureType;

static inline const char *gesture_type_to_string(GestureType g)
{
    switch (g)
    {
    case GESTURE_LUMOS:              return "lumos";
    case GESTURE_NOX:                return "nox";
    case GESTURE_AVADA_KEDAVRA:      return "avada_kedavra";
    case GESTURE_ARRESTO_MOMENTUM:   return "arresto_momentum";
    case GESTURE_APARECIUM:          return "aparecium";
    case GESTURE_EXPECTO_PATRONUM:   return "expecto_patronum";
    case GESTURE_WINGARDIUM_LEVIOSA: return "wingardium_leviosa";
    case GESTURE_EXPELLIARMUS:       return "expelliarmus";
    case GESTURE_RIDDIKULUS:         return "riddikulus";
    case GESTURE_MORSMORDE:          return "morsmorde";
    case GESTURE_NONE:
    default:                         return "none";
    }
}

typedef struct
{
    int64_t timestamp_us; // Timestamp of recognized gesture
    GestureType gesture;  // Recognized spell enum
    float confidence;     // Top-1 softmax probability [0.0 .. 1.0]
    float margin;         // Top-1 minus Top-2 probability margin
} GestureEvent;

#ifdef __cplusplus
}
#endif
