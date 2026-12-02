#include "gesture_normalize.h"
#include <math.h>
#include <string.h>

namespace
{

struct Vec3
{
    float x, y, z;
};

struct Quat
{
    float w, x, y, z;
};

// Maximum raw samples expected in a single trimmed capture window (3.5s @ 100Hz + margin)
static constexpr int MAX_NORM_RAW_SAMPLES = 512;

// Static scratch buffers (kept off task stack; gesture_task is the sole caller)
static float s_theta_x[MAX_NORM_RAW_SAMPLES];
static float s_theta_z[MAX_NORM_RAW_SAMPLES];
static float s_cum_arc[MAX_NORM_RAW_SAMPLES];

static inline float clamp_f(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline float lerp_f(float a, float b, float t)
{
    return a + t * (b - a);
}

static inline Vec3 vec3_cross(Vec3 a, Vec3 b)
{
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x};
}

static inline float vec3_dot(Vec3 a, Vec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline float vec3_norm(Vec3 v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

static inline bool vec3_normalize(Vec3 *v, float eps = 1e-6f)
{
    float n = vec3_norm(*v);
    if (!isfinite(n) || n < eps)
        return false;
    float inv = 1.0f / n;
    v->x *= inv;
    v->y *= inv;
    v->z *= inv;
    return true;
}

static inline Quat quat_normalize(Quat q)
{
    if (!isfinite(q.w) || !isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z))
        return {1.0f, 0.0f, 0.0f, 0.0f};

    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!isfinite(n) || n < 1e-6f)
        return {1.0f, 0.0f, 0.0f, 0.0f};

    float inv = 1.0f / n;
    return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

// Rotate vector v by unit quaternion q: v' = q * (0, v) * q^{-1}.
static inline Vec3 quat_rotate_vec(Quat q, Vec3 v)
{
    float tx = 2.0f * (q.y * v.z - q.z * v.y);
    float ty = 2.0f * (q.z * v.x - q.x * v.z);
    float tz = 2.0f * (q.x * v.y - q.y * v.x);

    return {
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx)};
}

static inline Vec3 get_shaft_axis_body(void)
{
    Vec3 shaft = {WAND_SHAFT_AXIS_X, WAND_SHAFT_AXIS_Y, WAND_SHAFT_AXIS_Z};
    if (!vec3_normalize(&shaft))
        shaft = {-1.0f, 0.0f, 0.0f};
    return shaft;
}

// Peak-anchored trimming: locates the highest motion-energy point and expands
// outward across contiguous active motion, preventing an isolated pre-trigger
// bump from anchoring active_first hundreds of milliseconds early.
static void find_trimmed_bounds(const RawImuSample *raw, int count, int onset_hint_idx,
                                int *out_trim_start, int *out_trim_end)
{
    int peak_idx = -1;
    float peak_e = 0.0f;

    for (int i = 0; i < count; i++)
    {
        float e = compute_motion_energy(raw[i].ax, raw[i].ay, raw[i].az,
                                        raw[i].gx, raw[i].gy, raw[i].gz);
        if (e > peak_e)
        {
            peak_e = e;
            peak_idx = i;
        }
    }

    if (peak_idx < 0 || peak_e < TRIM_ENERGY_THRESH)
    {
        *out_trim_start = 0;
        *out_trim_end = count - 1;
        return;
    }

    // Allow brief internal pauses (e.g., sharp corner reversal in 'M' or lightning bolt)
    // up to 180 ms when expanding outward from peak energy.
    const int64_t max_internal_gap_us = 180000LL;

    int active_first = peak_idx;
    int last_active = peak_idx;
    for (int i = peak_idx - 1; i >= 0; i--)
    {
        float e = compute_motion_energy(raw[i].ax, raw[i].ay, raw[i].az,
                                        raw[i].gx, raw[i].gy, raw[i].gz);
        if (e >= TRIM_ENERGY_THRESH)
        {
            active_first = i;
            last_active = i;
        }
        else if ((raw[last_active].timestamp_us - raw[i].timestamp_us) > max_internal_gap_us)
        {
            break;
        }
    }

    int active_last = peak_idx;
    last_active = peak_idx;
    for (int i = peak_idx + 1; i < count; i++)
    {
        float e = compute_motion_energy(raw[i].ax, raw[i].ay, raw[i].az,
                                        raw[i].gx, raw[i].gy, raw[i].gz);
        if (e >= TRIM_ENERGY_THRESH)
        {
            active_last = i;
            last_active = i;
        }
        else if ((raw[i].timestamp_us - raw[last_active].timestamp_us) > max_internal_gap_us)
        {
            break;
        }
    }

    // Honor onset_hint_idx if it sits tightly ahead of active_first
    if (onset_hint_idx >= 0 && onset_hint_idx < active_first)
    {
        if ((raw[active_first].timestamp_us - raw[onset_hint_idx].timestamp_us) <= 120000LL)
            active_first = onset_hint_idx;
    }

    const int64_t margin_us = (int64_t)TRIM_MARGIN_MS * 1000LL;
    const int64_t target_start_us = raw[active_first].timestamp_us - margin_us;
    const int64_t target_end_us = raw[active_last].timestamp_us + margin_us;

    int trim_start = active_first;
    while (trim_start > 0 && raw[trim_start].timestamp_us > target_start_us)
        trim_start--;

    int trim_end = active_last;
    while (trim_end < count - 1 && raw[trim_end].timestamp_us < target_end_us)
        trim_end++;

    if (trim_end <= trim_start)
    {
        trim_start = 0;
        trim_end = count - 1;
    }

    *out_trim_start = trim_start;
    *out_trim_end = trim_end;
}

// Build orthonormal canonical basis (x_c, y_c, z_c) in world coordinates using
// the MEAN wand shaft direction across the active gesture.
//   +Y_C = mean aiming direction (projected near-horizontal when possible)
//   +X_C = normalize(Y_C x Z_world)   (caster's Right)
//   +Z_C = X_C x Y_C                  (caster's Up in aiming plane)
// Completely invariant to static and dynamic wand shaft roll AND compass yaw.
static bool build_mean_canonical_basis(const RawImuSample *raw, int trim_start, int trim_end,
                                       Vec3 *out_xc, Vec3 *out_yc, Vec3 *out_zc)
{
    const Vec3 shaft_body = get_shaft_axis_body();
    Vec3 mean_dir = {0.0f, 0.0f, 0.0f};

    for (int i = trim_start; i <= trim_end; i++)
    {
        Quat qi = quat_normalize({raw[i].qw, raw[i].qx, raw[i].qy, raw[i].qz});
        Vec3 u_w = quat_rotate_vec(qi, shaft_body);
        mean_dir.x += u_w.x;
        mean_dir.y += u_w.y;
        mean_dir.z += u_w.z;
    }

    if (!vec3_normalize(&mean_dir, 1e-4f))
        return false;

    const Vec3 z_world = {0.0f, 0.0f, 1.0f};
    Vec3 x_c = vec3_cross(mean_dir, z_world);

    // Normal aiming regime (within +/-75 deg of horizontal): gravity cleanly defines Up.
    const float VERTICAL_SIN_THRESH = 0.2588f; // sin(15 deg)
    if (vec3_norm(x_c) < VERTICAL_SIN_THRESH)
    {
        // Deterministic fallback for extreme vertical aiming without corrupting stroke
        // direction (unlike aligning +X_C to initial acceleration).
        Vec3 fallback_ref = (fabsf(mean_dir.x) < 0.9f) ? Vec3{1.0f, 0.0f, 0.0f} : Vec3{0.0f, 1.0f, 0.0f};
        x_c = vec3_cross(mean_dir, fallback_ref);
    }

    if (!vec3_normalize(&x_c))
        return false;

    Vec3 z_c = vec3_cross(x_c, mean_dir);
    if (!vec3_normalize(&z_c))
        return false;

    // Re-orthogonalize x_c to guarantee exact right-handed basis
    x_c = vec3_cross(mean_dir, z_c);
    vec3_normalize(&x_c);

    *out_xc = x_c;
    *out_yc = mean_dir;
    *out_zc = z_c;
    return true;
}

} // namespace

// =========================================================================
// Public API
// =========================================================================

float compute_motion_energy(float ax, float ay, float az, float gx, float gy, float gz)
{
    float a2 = ax * ax + ay * ay + az * az;
    float g2 = gx * gx + gy * gy + gz * gz;
    float accel_mag = (isfinite(a2) && a2 > 0.0f) ? sqrtf(a2) : 0.0f;
    float gyro_mag = (isfinite(g2) && g2 > 0.0f) ? sqrtf(g2) : 0.0f;
    return (accel_mag / MOTION_ACCEL_REF_MPS2) + (gyro_mag / MOTION_GYRO_REF_RADPS);
}

float compute_wand_pitch_deg(float qw, float qx, float qy, float qz)
{
    Quat q = quat_normalize({qw, qx, qy, qz});
    Vec3 u_w = quat_rotate_vec(q, get_shaft_axis_body());
    float sin_pitch = clamp_f(u_w.z, -1.0f, 1.0f);
    return asinf(sin_pitch) * (180.0f / (float)M_PI);
}

int normalize_raw_gesture(const RawImuSample *raw, int count, int onset_hint_idx, GestureWindow *out)
{
    if (!raw || !out || count < 4)
        return 0;

    int trim_start = 0;
    int trim_end = count - 1;
    find_trimmed_bounds(raw, count, onset_hint_idx, &trim_start, &trim_end);

    int trimmed_len = trim_end - trim_start + 1;
    if (trimmed_len < 4)
        return 0;

    // Guard against exceeding static scratch buffer (downsample stride if ever needed)
    int stride = 1;
    while ((trimmed_len + stride - 1) / stride > MAX_NORM_RAW_SAMPLES)
        stride++;

    Vec3 x_c, y_c, z_c;
    if (!build_mean_canonical_basis(raw, trim_start, trim_end, &x_c, &y_c, &z_c))
        return 0;

    const Vec3 shaft_body = get_shaft_axis_body();
    int n_pts = 0;
    float total_arc = 0.0f;

    // 1. Project wand tip shaft unit vector onto the canonical 2D aiming plane
    //    and accumulate 2D angular arc length.
    for (int i = trim_start; i <= trim_end; i += stride)
    {
        Quat qi = quat_normalize({raw[i].qw, raw[i].qx, raw[i].qy, raw[i].qz});
        Vec3 u_w = quat_rotate_vec(qi, shaft_body);

        // Express u_w in canonical frame C: u_C = [u_w . x_c, u_w . y_c, u_w . z_c]
        float ux = vec3_dot(u_w, x_c);
        float uy = vec3_dot(u_w, y_c);
        float uz = clamp_f(vec3_dot(u_w, z_c), -1.0f, 1.0f);

        float tx = atan2f(ux, uy);
        float tz = asinf(uz);

        if (!isfinite(tx)) tx = 0.0f;
        if (!isfinite(tz)) tz = 0.0f;

        s_theta_x[n_pts] = tx;
        s_theta_z[n_pts] = tz;

        if (n_pts == 0)
        {
            s_cum_arc[0] = 0.0f;
        }
        else
        {
            float dtx = tx - s_theta_x[n_pts - 1];
            float dtz = tz - s_theta_z[n_pts - 1];
            // Unwrap rare +/-pi discontinuity in atan2
            if (dtx > (float)M_PI)  dtx -= 2.0f * (float)M_PI;
            if (dtx < -(float)M_PI) dtx += 2.0f * (float)M_PI;
            s_theta_x[n_pts] = s_theta_x[n_pts - 1] + dtx;

            total_arc += sqrtf(dtx * dtx + dtz * dtz);
            s_cum_arc[n_pts] = total_arc;
        }
        n_pts++;
    }

    // Reject tiny micro-movements / bumps that lack sufficient 2D angular travel
    if (n_pts < 2 || !isfinite(total_arc) || total_arc < MIN_GESTURE_ARC_RAD)
        return 0;

    // 2. Resample (theta_x, theta_z) at INFERENCE_WINDOW_SAMPLES evenly spaced
    //    arc-length intervals. Makes fast flicks and slow careful drawings identical.
    int seg = 0;
    float mean_x = 0.0f;
    float mean_z = 0.0f;

    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
    {
        float target_s = total_arc * ((float)i / (float)(INFERENCE_WINDOW_SAMPLES - 1));
        while (seg < n_pts - 2 && s_cum_arc[seg + 1] < target_s)
            seg++;

        float s0 = s_cum_arc[seg];
        float s1 = s_cum_arc[seg + 1];
        float span = s1 - s0;
        float t = (span > 1e-6f) ? clamp_f((target_s - s0) / span, 0.0f, 1.0f) : 0.0f;

        float rx = lerp_f(s_theta_x[seg], s_theta_x[seg + 1], t);
        float rz = lerp_f(s_theta_z[seg], s_theta_z[seg + 1], t);

        out->samples[i].x_norm = rx;
        out->samples[i].z_norm = rz;
        mean_x += rx;
        mean_z += rz;
    }

    mean_x /= (float)INFERENCE_WINDOW_SAMPLES;
    mean_z /= (float)INFERENCE_WINDOW_SAMPLES;

    // 3. Center at (0,0) and apply isotropic RMS scaling (preserves 2D aspect ratio)
    double sum_sq = 0.0;
    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
    {
        float cx = out->samples[i].x_norm - mean_x;
        float cz = out->samples[i].z_norm - mean_z;
        out->samples[i].x_norm = cx;
        out->samples[i].z_norm = cz;
        sum_sq += (double)cx * cx + (double)cz * cz;
    }

    float rms_scale = (float)sqrt(sum_sq / (double)INFERENCE_WINDOW_SAMPLES);
    if (!isfinite(rms_scale) || rms_scale < TIP_RMS_FLOOR_RAD)
        rms_scale = TIP_RMS_FLOOR_RAD;

    const float inv_scale = 1.0f / rms_scale;
    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
    {
        out->samples[i].x_norm *= inv_scale;
        out->samples[i].z_norm *= inv_scale;
    }

    // 4. Compute unit step-direction tangents (dx, dz) along the resampled path
    //    (gives the Conv2D model explicit stroke direction and corner reversals)
    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
    {
        int i_prev = (i > 0) ? (i - 1) : 0;
        int i_next = (i < INFERENCE_WINDOW_SAMPLES - 1) ? (i + 1) : (INFERENCE_WINDOW_SAMPLES - 1);

        float ddx = out->samples[i_next].x_norm - out->samples[i_prev].x_norm;
        float ddz = out->samples[i_next].z_norm - out->samples[i_prev].z_norm;
        float mag = sqrtf(ddx * ddx + ddz * ddz);

        if (isfinite(mag) && mag > 1e-6f)
        {
            out->samples[i].dx = ddx / mag;
            out->samples[i].dz = ddz / mag;
        }
        else
        {
            out->samples[i].dx = 0.0f;
            out->samples[i].dz = 0.0f;
        }
    }

    int64_t dur_us = raw[trim_end].timestamp_us - raw[trim_start].timestamp_us;
    out->timestamp_us = raw[trim_end].timestamp_us;
    out->duration_ms = (dur_us > 0) ? (uint32_t)(dur_us / 1000LL) : 0;
    out->total_arc_rad = total_arc;
    out->rms_scale_rad = rms_scale;

    return INFERENCE_WINDOW_SAMPLES;
}
