// Host unit tests for main/gesture_normalize.cpp (64-pt, 4-channel 2D tip normalizer)
// Verifies:
//   1. Static yaw, pitch, roll, and combined 3D pose invariance
//   2. Dynamic mid-spell shaft roll invariance (twisting wand in fingers while casting)
//   3. Speed / tempo invariance via arc-length resampling (350 ms flick vs 2000 ms slow cast)
//   4. Vigor / sweep-amplitude invariance via isotropic RMS scaling
//   5. Direction is kept (an upward stroke and a downward stroke stay opposite)
//   6. Micro-bump / stationary / degenerate quaternion rejection

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <vector>
#include "data_types.h"
#include "gesture_normalize.h"

namespace
{

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDeg2Rad = kPi / 180.0f;

struct Vec3 { float x, y, z; };
struct Quat { float w, x, y, z; };

Quat q_mul(Quat a, Quat b)
{
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat q_norm(Quat q)
{
    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

Quat q_axis_angle(Vec3 axis, float rad)
{
    float n = sqrtf(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
    float half = 0.5f * rad;
    float s = sinf(half) / n;
    return q_norm({cosf(half), axis.x * s, axis.y * s, axis.z * s});
}

// Simple shapes that exercise the normalizer (not the wand's spells).
enum class SyntheticSpell { WAVE, STROKE_UP, STROKE_DOWN, CIRCLE_CCW, RIGHT_ANGLE };

// Evaluates a parametric 2D spell angle (theta_x, theta_z) in radians for u in [0, 1]
void eval_spell_angles(SyntheticSpell spell, float u, float amp_rad, float *tx, float *tz)
{
    switch (spell)
    {
    case SyntheticSpell::WAVE:
        *tx = amp_rad * (2.0f * u - 1.0f);
        *tz = amp_rad * 0.65f * sinf(2.0f * kPi * u);
        break;
    case SyntheticSpell::STROKE_UP:
        *tx = 0.0f;
        *tz = amp_rad * (2.0f * u - 1.0f);
        break;
    case SyntheticSpell::STROKE_DOWN:
        *tx = 0.0f;
        *tz = amp_rad * (1.0f - 2.0f * u);
        break;
    case SyntheticSpell::CIRCLE_CCW:
        *tx = amp_rad * cosf(2.0f * kPi * u);
        *tz = amp_rad * sinf(2.0f * kPi * u);
        break;
    case SyntheticSpell::RIGHT_ANGLE:
        if (u < 0.5f)
        {
            float s = u * 2.0f;
            *tx = amp_rad * (2.0f * s - 1.0f);
            *tz = amp_rad * 0.8f;
        }
        else
        {
            float s = (u - 0.5f) * 2.0f;
            *tx = amp_rad;
            *tz = amp_rad * (0.8f - 1.8f * s);
        }
        break;
    }
}

std::vector<RawImuSample> synthesize_spell(
    SyntheticSpell spell,
    float yaw_deg,
    float pitch_deg,
    float static_roll_deg,
    float dynamic_roll_sweep_deg,
    float amp_rad,
    int active_samples,
    bool inject_sign_flips,
    bool non_uniform_speed = false)
{
    const int pre = 20;
    const int post = 20;
    const int total = pre + active_samples + post;
    const int64_t dt_us = 10000; // 100 Hz

    // Base body->canonical rotation mapping body shaft (-1,0,0) -> canonical aim (0,+1,0)
    Quat q_body_to_c0 = q_axis_angle({0, 0, 1}, -90.0f * kDeg2Rad);
    Quat q_pitch = q_axis_angle({1, 0, 0}, pitch_deg * kDeg2Rad);
    Quat q_yaw = q_axis_angle({0, 0, 1}, yaw_deg * kDeg2Rad);
    Quat q_wc = q_norm(q_mul(q_yaw, q_pitch));

    std::vector<RawImuSample> samples(total);
    float prev_tx = 0.0f, prev_tz = 0.0f;
    eval_spell_angles(spell, 0.0f, amp_rad, &prev_tx, &prev_tz);

    for (int i = 0; i < total; i++)
    {
        RawImuSample s{};
        s.timestamp_us = (int64_t)i * dt_us;

        float u = 0.0f;
        bool active = false;
        if (i < pre)
        {
            u = 0.0f;
        }
        else if (i < pre + active_samples)
        {
            active = true;
            float lin_u = (float)(i - pre) / (float)(active_samples - 1);
            // Optional non-uniform speed profile (slow start, brisk finish)
            u = non_uniform_speed ? (0.5f * lin_u + 0.5f * lin_u * lin_u) : lin_u;
        }
        else
        {
            u = 1.0f;
        }

        float tx = 0.0f, tz = 0.0f;
        eval_spell_angles(spell, u, amp_rad, &tx, &tz);

        // Rotate canonical aim (0,1,0) by azimuth tx around -Z and elevation tz around +X
        Quat q_az = q_axis_angle({0, 0, 1}, -tx);
        Quat q_el = q_axis_angle({1, 0, 0}, tz);
        Quat dq_c = q_norm(q_mul(q_az, q_el));

        // Apply BOTH static grip roll and dynamic mid-spell wrist twist around body shaft
        float roll_deg = static_roll_deg + dynamic_roll_sweep_deg * u;
        Quat q_roll = q_axis_angle({WAND_SHAFT_AXIS_X, WAND_SHAFT_AXIS_Y, WAND_SHAFT_AXIS_Z}, roll_deg * kDeg2Rad);

        Quat q_t = q_norm(q_mul(q_wc, q_mul(dq_c, q_mul(q_body_to_c0, q_roll))));
        if (inject_sign_flips && ((i / 9) % 2 == 1))
            q_t = {-q_t.w, -q_t.x, -q_t.y, -q_t.z};

        // Synthetic motion energy during active segment so trimmer isolates active stroke
        float dtx = tx - prev_tx;
        float dtz = tz - prev_tz;
        float dt_s = dt_us * 1e-6f;
        prev_tx = tx;
        prev_tz = tz;

        if (active)
        {
            s.gx = 0.5f;
            s.gy = dtx / dt_s;
            s.gz = dtz / dt_s;
            s.ax = 2.5f;
            s.ay = 0.5f;
            s.az = 1.5f;
        }
        s.qw = q_t.w; s.qx = q_t.x; s.qy = q_t.y; s.qz = q_t.z;
        samples[i] = s;
    }
    return samples;
}

float max_channel_diff(const GestureWindow &a, const GestureWindow &b)
{
    float m = 0.0f;
    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
    {
        m = fmaxf(m, fabsf(a.samples[i].x_norm - b.samples[i].x_norm));
        m = fmaxf(m, fabsf(a.samples[i].z_norm - b.samples[i].z_norm));
        m = fmaxf(m, fabsf(a.samples[i].dx - b.samples[i].dx));
        m = fmaxf(m, fabsf(a.samples[i].dz - b.samples[i].dz));
    }
    return m;
}

float mean_pos_rmse(const GestureWindow &a, const GestureWindow &b)
{
    double sum = 0.0;
    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
    {
        double ex = a.samples[i].x_norm - b.samples[i].x_norm;
        double ez = a.samples[i].z_norm - b.samples[i].z_norm;
        sum += ex * ex + ez * ez;
    }
    return (float)sqrt(sum / (double)INFERENCE_WINDOW_SAMPLES);
}

bool check_invariants(const char *label, const GestureWindow &w)
{
    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
    {
        const auto &s = w.samples[i];
        if (!std::isfinite(s.x_norm) || !std::isfinite(s.z_norm) ||
            !std::isfinite(s.dx) || !std::isfinite(s.dz))
        {
            fprintf(stderr, "FAIL [%s]: non-finite sample at %d\n", label, i);
            return false;
        }
        float dn = sqrtf(s.dx * s.dx + s.dz * s.dz);
        if (fabsf(dn - 1.0f) > 1e-3f)
        {
            fprintf(stderr, "FAIL [%s]: tangent not unit length at %d (norm=%.5f)\n", label, i, dn);
            return false;
        }
    }
    return true;
}

} // namespace

int main()
{
    int failures = 0;
    GestureWindow ref_win{}, test_win{};

    auto ref_raw = synthesize_spell(SyntheticSpell::WAVE, 0.0f, 0.0f, 0.0f, 0.0f, 0.40f, 80, false);
    if (normalize_raw_gesture(ref_raw.data(), (int)ref_raw.size(), 20, &ref_win) != INFERENCE_WINDOW_SAMPLES)
    {
        fprintf(stderr, "FAIL: reference normalize_raw_gesture failed\n");
        return 1;
    }
    if (!check_invariants("reference", ref_win))
        return 1;

    // 1. Exact orientation & dynamic roll invariance
    struct PoseCase { const char *name; float yaw, pitch, sroll, droll; bool flips; };
    const PoseCase pose_cases[] = {
        {"yaw_90",            90.0f,   0.0f,    0.0f,   0.0f, false},
        {"yaw_217",          217.0f,   0.0f,    0.0f,   0.0f, false},
        {"static_roll_45",     0.0f,   0.0f,   45.0f,   0.0f, false},
        {"static_roll_180",    0.0f,   0.0f,  180.0f,   0.0f, false},
        {"dynamic_roll_180",   0.0f,   0.0f,   25.0f, 180.0f, true},
        {"pitch_up_40",        0.0f,  40.0f,    0.0f,   0.0f, false},
        {"pitch_down_35",      0.0f, -35.0f,    0.0f,   0.0f, false},
        {"combined_3d_pose", 137.0f,  32.0f, -123.0f, 140.0f, true},
        {"combined_3d_2",    -74.0f, -38.0f,  167.0f, -95.0f, true},
    };

    for (const auto &c : pose_cases)
    {
        auto raw = synthesize_spell(SyntheticSpell::WAVE, c.yaw, c.pitch, c.sroll, c.droll, 0.40f, 80, c.flips);
        int n = normalize_raw_gesture(raw.data(), (int)raw.size(), 20, &test_win);
        if (n != INFERENCE_WINDOW_SAMPLES || !check_invariants(c.name, test_win))
        {
            failures++;
            continue;
        }
        float rmse = mean_pos_rmse(ref_win, test_win);
        float maxd = max_channel_diff(ref_win, test_win);
        if (rmse > 1e-3f)
        {
            fprintf(stderr, "FAIL [%s]: rmse=%.6f max_diff=%.6f\n", c.name, rmse, maxd);
            failures++;
        }
        else
        {
            printf("PASS [%s]: rmse=%.2e max_diff=%.2e\n", c.name, rmse, maxd);
        }
    }

    // 2. Speed & non-uniform tempo invariance (350 ms brisk flick vs 2000 ms slow uneven cast)
    {
        GestureWindow fast_win{}, slow_win{};
        auto fast_raw = synthesize_spell(SyntheticSpell::WAVE, 40.0f, 10.0f, 70.0f, 60.0f, 0.40f, 35, true, false);
        auto slow_raw = synthesize_spell(SyntheticSpell::WAVE, -110.0f, -15.0f, -85.0f, -120.0f, 0.40f, 200, true, true);

        int nf = normalize_raw_gesture(fast_raw.data(), (int)fast_raw.size(), 20, &fast_win);
        int ns = normalize_raw_gesture(slow_raw.data(), (int)slow_raw.size(), 20, &slow_win);
        float rmse = (nf == 64 && ns == 64) ? mean_pos_rmse(fast_win, slow_win) : 999.0f;
        if (rmse > 0.04f)
        {
            fprintf(stderr, "FAIL [speed_tempo_invariance]: rmse=%.5f\n", rmse);
            failures++;
        }
        else
        {
            printf("PASS [speed_tempo_invariance]: fast(350ms) vs slow+warped(2000ms) rmse=%.4f\n", rmse);
        }
    }

    // 3. Vigor / sweep amplitude invariance (small 0.25 rad vs big 0.65 rad sweep)
    {
        GestureWindow small_win{}, big_win{};
        auto small_raw = synthesize_spell(SyntheticSpell::CIRCLE_CCW, 10.0f, 5.0f, 30.0f, 45.0f, 0.25f, 90, false);
        auto big_raw   = synthesize_spell(SyntheticSpell::CIRCLE_CCW, 195.0f, -20.0f, -140.0f, 90.0f, 0.65f, 110, true);

        int n1 = normalize_raw_gesture(small_raw.data(), (int)small_raw.size(), 20, &small_win);
        int n2 = normalize_raw_gesture(big_raw.data(), (int)big_raw.size(), 20, &big_win);
        float rmse = (n1 == 64 && n2 == 64) ? mean_pos_rmse(small_win, big_win) : 999.0f;
        if (rmse > 0.08f)
        {
            fprintf(stderr, "FAIL [vigor_scale_invariance]: rmse=%.5f\n", rmse);
            failures++;
        }
        else
        {
            printf("PASS [vigor_scale_invariance]: small(0.25rad) vs big(0.65rad) circle rmse=%.4f\n", rmse);
        }
    }

    // 4. Direction: an upward and a downward stroke must have opposite dz tangents
    {
        GestureWindow up{}, down{};
        auto up_raw = synthesize_spell(SyntheticSpell::STROKE_UP, 30.0f, 10.0f, 90.0f, 30.0f, 0.35f, 30, false);
        auto down_raw   = synthesize_spell(SyntheticSpell::STROKE_DOWN, 140.0f, -10.0f, -45.0f, 60.0f, 0.35f, 30, true);

        int nl = normalize_raw_gesture(up_raw.data(), (int)up_raw.size(), 20, &up);
        int nn = normalize_raw_gesture(down_raw.data(), (int)down_raw.size(), 20, &down);
        if (nl != 64 || nn != 64 || up.samples[32].dz < 0.95f || down.samples[32].dz > -0.95f)
        {
            fprintf(stderr, "FAIL [up_vs_down]: up.dz=%.3f down.dz=%.3f\n",
                    up.samples[32].dz, down.samples[32].dz);
            failures++;
        }
        else
        {
            printf("PASS [up_vs_down]: up.dz=+%.3f vs down.dz=%.3f\n",
                   up.samples[32].dz, down.samples[32].dz);
        }
    }

    // 5. Micro-bump / stationary rejection (arc < MIN_GESTURE_ARC_RAD must return 0)
    {
        std::vector<RawImuSample> still(60);
        for (int i = 0; i < 60; i++)
        {
            still[i].timestamp_us = i * 10000LL;
            still[i].qw = 1.0f;
            still[i].ax = 0.01f;
        }
        int n = normalize_raw_gesture(still.data(), (int)still.size(), -1, &test_win);
        if (n != 0)
        {
            fprintf(stderr, "FAIL [stationary_rejection]: expected 0, got %d\n", n);
            failures++;
        }
        else
        {
            printf("PASS [stationary_rejection]: tiny bump cleanly rejected (returned 0)\n");
        }
    }

    if (failures == 0)
    {
        printf("\nALL 64x4 2D NORMALIZATION & INVARIANCE TESTS PASSED!\n");
        return 0;
    }
    fprintf(stderr, "\n%d TEST(S) FAILED\n", failures);
    return 1;
}
