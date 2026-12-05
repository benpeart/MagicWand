// Guided calibration state machine. See imu_cal_guide.h for why it exists.
#include "imu_cal_guide.h"

#include <math.h>
#include <string.h>

void cal_guide_start(cal_guide_t *g, uint32_t now_ms)
{
    memset(g, 0, sizeof(*g));
    g->phase = CAL_PHASE_POSES;
    g->start_ms = now_ms;
}

void cal_up_from_quat(float w, float x, float y, float z, float up[3])
{
    // Third row of the body->world rotation matrix = world Z expressed in the body frame.
    up[0] = 2.0f * (x * z - w * y);
    up[1] = 2.0f * (y * z + w * x);
    up[2] = 1.0f - 2.0f * (x * x + y * y);
    float n = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    if (n > 1e-6f)
    {
        up[0] /= n;
        up[1] /= n;
        up[2] /= n;
    }
}

bool cal_is_still(float gyro_rad_s, float lin_acc_ms2)
{
    return gyro_rad_s < CAL_STILL_GYRO_RAD_S && lin_acc_ms2 < CAL_STILL_LIN_ACC_MS2;
}

float cal_angle_deg(const float a[3], const float b[3])
{
    float d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    if (d > 1.0f)
        d = 1.0f;
    if (d < -1.0f)
        d = -1.0f;
    return acosf(d) * (180.0f / 3.14159265f);
}

// A pose only counts if it is clearly different from every pose already taken;
// the accelerometer needs gravity along different axes, not the same pose twice.
static bool is_new_pose(const cal_guide_t *g, const float up[3])
{
    for (int i = 0; i < g->pose_count; i++)
    {
        if (cal_angle_deg(g->poses[i], up) < CAL_POSE_MIN_ANGLE_DEG)
            return false;
    }
    return true;
}

static cal_event_t fail(cal_guide_t *g, cal_failure_t why)
{
    g->phase = CAL_PHASE_FAILED;
    g->failure = why;
    return CAL_EVT_FAILED;
}

cal_event_t cal_guide_update(cal_guide_t *g, uint32_t now_ms, const float up[3],
                             bool still, bool at_rest, bool accuracy_ok)
{
    if (g->phase == CAL_PHASE_DONE || g->phase == CAL_PHASE_FAILED)
        return CAL_EVT_NONE;

    if ((uint32_t)(now_ms - g->start_ms) >= CAL_TIMEOUT_MS)
    {
        // If the user did everything and only the sensor's confidence is lacking,
        // say so: the fix is different (more/better poses) from "you ran out of time".
        bool rested_long_enough = g->phase == CAL_PHASE_REST && g->resting &&
                                  (uint32_t)(now_ms - g->rest_start_ms) >= CAL_REST_MS;
        return fail(g, rested_long_enough ? CAL_FAIL_ACCURACY : CAL_FAIL_TIMEOUT);
    }

    if (g->phase == CAL_PHASE_POSES)
    {
        if (!still)
        {
            g->holding = false;
            return CAL_EVT_NONE;
        }
        if (!g->holding || cal_angle_deg(g->hold_up, up) > CAL_POSE_DRIFT_DEG)
        {
            // Start (or restart after drifting) a hold in this orientation
            g->holding = true;
            g->hold_start_ms = now_ms;
            memcpy(g->hold_up, up, sizeof(g->hold_up));
            return CAL_EVT_NONE;
        }
        if ((uint32_t)(now_ms - g->hold_start_ms) < CAL_POSE_HOLD_MS || !is_new_pose(g, g->hold_up))
            return CAL_EVT_NONE;

        memcpy(g->poses[g->pose_count++], g->hold_up, sizeof(g->hold_up));
        g->holding = false; // The next pose needs its own hold
        if (g->pose_count >= CAL_MIN_POSES)
        {
            g->phase = CAL_PHASE_REST;
            return CAL_EVT_POSES_DONE;
        }
        return CAL_EVT_POSE_CAPTURED;
    }

    // CAL_PHASE_REST
    if (!at_rest)
    {
        g->resting = false;
        return CAL_EVT_NONE;
    }
    if (!g->resting)
    {
        g->resting = true;
        g->rest_start_ms = now_ms;
        return CAL_EVT_NONE;
    }
    if ((uint32_t)(now_ms - g->rest_start_ms) >= CAL_REST_MS && accuracy_ok)
    {
        g->phase = CAL_PHASE_DONE;
        return CAL_EVT_DONE;
    }
    return CAL_EVT_NONE; // Keep resting; accuracy may still be converging
}
