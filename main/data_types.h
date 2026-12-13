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

// Raw IMU history kept by gesture_task (4.48 s at 100 Hz): the longest spell
// (3 s + its tail) plus RAW_PREROLL_MS before the trigger.
#define RAW_CAPTURE_SAMPLES      448

// Each capture carries the raw readings from this long before the trigger to
// the end of the spell, so it can be segmented and normalized again on the PC
// (training data stays valid when the normalizer or thresholds change).
#define RAW_PREROLL_MS           1000
#define RAW_PREROLL_SAMPLES      ((IMU_RATE_HZ * RAW_PREROLL_MS) / 1000)

// One IMU reading, taken when a game rotation vector arrives (100 Hz).
typedef struct
{
    int64_t timestamp_us; // When the BNO08x sampled it (its report timestamp, esp_timer base)
    float ax, ay, az;     // linear acceleration in sensor body frame (m/s^2)
    float gx, gy, gz;     // calibrated gyroscope in sensor body frame (rad/s)
    float qw, qx, qy, qz; // BNO08x Game Rotation Vector (body -> world unit quaternion)
    uint8_t accuracy;     // Game rotation vector accuracy (0-3)
    uint8_t stability;    // BNO08x stability classifier (0 unknown, 1 on table, 2 stationary, 3 stable, 4 motion)
    uint8_t seq;          // Game rotation vector report sequence number (a gap = a lost report)
} RawImuSample;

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
// What the wand made of a capture. Rejected captures go downstream too, with
// their raw readings: the capture server keeps them, the recognizer drops them.
typedef enum
{
    CAPTURE_OK = 0,            // Normalized: samples[] is valid
    CAPTURE_TOO_SHORT = 1,     // Motion shorter than the minimum spell length
    CAPTURE_ARC_TOO_SMALL = 2, // The normalizer refused it (tip moved too little, or degenerate)
} CaptureStatus;

typedef struct
{
    int64_t timestamp_us;   // Capture completion timestamp (us since boot)
    uint32_t duration_ms;   // Active motion duration prior to arc-length resampling
    float total_arc_rad;    // Total 2D angular path length traced by wand tip (rad)
    float rms_scale_rad;    // Shared isotropic RMS scale divisor applied (rad)
    GestureSample samples[INFERENCE_WINDOW_SAMPLES];

    // The raw readings behind it: raw[0..raw_count) runs from RAW_PREROLL_MS
    // before the trigger to the end of the capture. The normalizer was given
    // raw[norm_start .. norm_start + norm_count) with onset hint onset_idx -
    // norm_start; onset_idx is the first sample above the start threshold.
    uint8_t status;         // CaptureStatus
    uint8_t cut_off;        // 1: hit MAX_GESTURE_MS (or the buffer limit), so the spell's end may be missing
    uint16_t raw_count;
    uint16_t norm_start;
    uint16_t norm_count;
    uint16_t onset_idx;
    RawImuSample raw[RAW_CAPTURE_SAMPLES];
} GestureWindow;

// =========================================================================
// Spells: the model's output classes
// =========================================================================
// Class 0 is "not a spell"; the rest follow "order" in collector/static/spells.json,
// which defines each spell's shape and is what training reads. The two lists must
// match (checked by test/test_spell_list_host.cpp). The spells were chosen so that
// handling motions and the other spells don't look like them
// (docs/spell_detection_design.md, Spell Vocabulary).
typedef enum
{
    GESTURE_NONE = 0,             // Not a spell: handling, positioning moves, other shapes
    GESTURE_EXPECTO_PATRONUM,     // Counter-clockwise circle
    GESTURE_AVADA_KEDAVRA,        // Lightning bolt, top to bottom, wide zigzags
    GESTURE_ARRESTO_MOMENTUM,     // Tall M, left to right
    GESTURE_ALOHOMORA,            // Clockwise circle, then straight down through it
    GESTURE_PETRIFICUS_TOTALUS,   // Small loop, across to the right, short stroke down
    GESTURE_SPECIALIS_REVELIO,    // Clockwise spiral from the centre outward
    GESTURE_COUNT
} GestureType;

// The spell's name as Home Assistant and the training data know it.
static inline const char *gesture_type_to_string(GestureType g)
{
    switch (g)
    {
    case GESTURE_EXPECTO_PATRONUM:   return "expecto_patronum";
    case GESTURE_AVADA_KEDAVRA:      return "avada_kedavra";
    case GESTURE_ARRESTO_MOMENTUM:   return "arresto_momentum";
    case GESTURE_ALOHOMORA:          return "alohomora";
    case GESTURE_PETRIFICUS_TOTALUS: return "petrificus_totalus";
    case GESTURE_SPECIALIS_REVELIO:  return "specialis_revelio";
    case GESTURE_NONE:
    case GESTURE_COUNT:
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
