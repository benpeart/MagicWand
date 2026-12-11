// The wand's spell normalizer (main/gesture_normalize.cpp) as a PC shared
// library, so training computes its features with the same code as the wand.
//
// What: wraps normalize_raw_gesture() in plain C functions that Python calls
// through ctypes (training/wand_capture.py). Why: captures keep their raw IMU
// readings; when the normalizer or its settings change, the features are
// recomputed from them instead of capturing everything again, and every
// capture is checked against the features the wand itself computed.
#include <stdio.h>
#include <string.h>

#include "data_types.h"
#include "gesture_normalize.h"

#ifdef _WIN32
#define WAND_EXPORT extern "C" __declspec(dllexport)
#else
#define WAND_EXPORT extern "C" __attribute__((visibility("default")))
#endif

static GestureWindow s_win;

// sizeof(RawImuSample), so the caller can check its copy of the layout.
WAND_EXPORT int wand_raw_sample_size(void)
{
    return (int)sizeof(RawImuSample);
}

// Normalizes raw[0..count) with the given onset hint, exactly as the wand does.
// features: INFERENCE_WINDOW_SAMPLES x GESTURE_FEATURE_CHANNELS floats (x_norm,
// z_norm, dx, dz per sample). meta: duration_ms, total_arc_rad, rms_scale_rad.
// Returns INFERENCE_WINDOW_SAMPLES on success, 0 if the normalizer rejects it.
WAND_EXPORT int wand_normalize(const RawImuSample *raw, int count, int onset_hint, float *features, float *meta)
{
    memset(&s_win, 0, sizeof(s_win));
    const int n = normalize_raw_gesture(raw, count, onset_hint, &s_win);
    if (n == INFERENCE_WINDOW_SAMPLES && features)
    {
        for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
        {
            features[i * 4 + 0] = s_win.samples[i].x_norm;
            features[i * 4 + 1] = s_win.samples[i].z_norm;
            features[i * 4 + 2] = s_win.samples[i].dx;
            features[i * 4 + 3] = s_win.samples[i].dz;
        }
    }
    if (meta)
    {
        meta[0] = (float)s_win.duration_ms;
        meta[1] = s_win.total_arc_rad;
        meta[2] = s_win.rms_scale_rad;
    }
    return n;
}

// The normalizer settings compiled into this library, as a JSON object (the
// same names as the "settings" a capture carries).
WAND_EXPORT const char *wand_normalizer_settings_json(void)
{
    static char buf[512];
    snprintf(buf, sizeof(buf),
             "{\"motion_accel_ref_mps2\":%.3f,\"motion_gyro_ref_radps\":%.3f,\"trim_margin_ms\":%d,"
             "\"trim_energy_thresh\":%.3f,\"min_gesture_arc_rad\":%.3f,\"tip_rms_floor_rad\":%.3f,"
             "\"shaft_axis\":[%.3f,%.3f,%.3f],\"samples\":%d}",
             (double)MOTION_ACCEL_REF_MPS2, (double)MOTION_GYRO_REF_RADPS, TRIM_MARGIN_MS,
             (double)TRIM_ENERGY_THRESH, (double)MIN_GESTURE_ARC_RAD, (double)TIP_RMS_FLOOR_RAD,
             (double)WAND_SHAFT_AXIS_X, (double)WAND_SHAFT_AXIS_Y, (double)WAND_SHAFT_AXIS_Z,
             INFERENCE_WINDOW_SAMPLES);
    return buf;
}
