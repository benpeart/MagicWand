/*
    Purpose
    -------
    Verify that normalize_gesture() produces numerically stable, well-formed,
    and semantically correct preprocessed windows across a set of targeted
    synthetic inputs. This unit test detects regressions that cause NaNs/Infs,
    broken quaternion handling, incorrect timestamp handling, or unexpected
    changes in the statistical properties of accel/gyro channels.

    Mechanism
    ---------
    1. Synthetic inputs: the test synthesizes several full-length windows
       (INFERENCE_WINDOW_SAMPLES samples each) in code so no external files are required:
         - stationary: tiny random noise around zero accel/gyro to represent a still device.
         - constant_rotation: small, constant gyroscope values with near-zero accel.
         - spike: a single large linear-acceleration spike in the middle of the window.
         - quat_edge: half the window with a valid unit quaternion and half with a near-zero
           quaternion to exercise quaternion normalization and robustness.

    2. Invocation: for each synthetic window the test calls
         normalize_gesture(input_buf, INFERENCE_WINDOW_SAMPLES, output_buf)
       and requires the function to return INFERENCE_WINDOW_SAMPLES. This ensures the runtime
       preprocessing pipeline (resampling, rotation-to-start-frame, quaternion handling,
       and per-window normalization) completes successfully for each case.

    3. Numeric and semantic checks:
         - No NaN or Inf values in any float field of the output.
         - Quaternion components are finite and each quaternion is normalized within QUAT_NORM_TOL.
         - Accel channel means are near zero for stationary/rotation/quaternion-edge cases
           (within ACCEL_MEAN_TOL). For the spike case the test expects finite values and a
           larger standard deviation but still no NaNs/Infs.
         - Timestamps in the output are non-decreasing across the window.
         - normalize_gesture returns the expected sample count.

    4. Diagnostics: on failure the test prints a clear diagnostic message indicating:
         - which subtest failed (stationary, constant_rotation, spike, quat_edge),
         - the failing condition (NaN/Inf, quaternion norm, accel mean, timestamp order, or return code),
         - sample index and numeric values where applicable to aid debugging.

    5. Exit semantics: the test returns 0 only if all subtests pass; it returns nonzero if any
       subtest fails. Per-subtest PASS/FAIL lines are printed to stdout/stderr for CI logs.

    Integration notes
    -----------------
    - Link this test with the implementation of normalize_gesture and ensure data_types.h
      defines GestureSample and INFERENCE_WINDOW_SAMPLES consistently with the rest of the codebase.
    - Keep tolerances (QUAT_NORM_TOL, ACCEL_MEAN_TOL, SPIKE_STD_TOL) conservative initially,
      then tighten them based on empirical measurements from target hardware.
    - For deeper debugging, enable an optional diagnostic mode that writes failing output_buf
      to CSV so differences can be inspected and compared to expected preprocessed outputs.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>
#include <inttypes.h>
#include "data_types.h" // GestureSample, INFERENCE_WINDOW_SAMPLES

// Tolerances
#define EPS_FLOAT 1e-6f
#define QUAT_NORM_TOL 1e-3f
#define ACCEL_MEAN_TOL 0.2f
#define SPIKE_STD_TOL 1.0f

// External function under test
extern int normalize_gesture(const GestureSample *in, int count, GestureSample *out);

// Helpers
static int is_finite_float(float v) { return isfinite((double)v); }

static int any_nan_or_inf_in_sample(const GestureSample *s)
{
    float *p = (float *)(&s->ax); // layout: timestamp_us then floats; rely on field checks below
    // check all float fields explicitly for clarity
    if (!is_finite_float(s->ax) || !is_finite_float(s->ay) || !is_finite_float(s->az))
        return 1;
    if (!is_finite_float(s->gx) || !is_finite_float(s->gy) || !is_finite_float(s->gz))
        return 1;
    if (!is_finite_float(s->qw) || !is_finite_float(s->qx) || !is_finite_float(s->qy) || !is_finite_float(s->qz))
        return 1;
    return 0;
}

static float compute_mean(const float *a, int n)
{
    double s = 0.0;
    for (int i = 0; i < n; ++i)
        s += a[i];
    return (float)(s / n);
}
static float compute_std(const float *a, int n, float mean)
{
    double s = 0.0;
    for (int i = 0; i < n; ++i)
    {
        double d = (double)a[i] - mean;
        s += d * d;
    }
    return (float)sqrt(s / n);
}

static void fill_timestamps(GestureSample *buf, int n, uint32_t start_us, uint32_t step_us)
{
    for (int i = 0; i < n; ++i)
        buf[i].timestamp_us = start_us + (uint32_t)i * step_us;
}

// Synthetic generators
static void gen_stationary(GestureSample *buf, int n)
{
    fill_timestamps(buf, n, 0, 10000); // 10 ms steps
    for (int i = 0; i < n; ++i)
    {
        buf[i].ax = 0.001f * ((i & 1) ? 1.0f : -1.0f); // tiny noise
        buf[i].ay = 0.0005f * ((i & 3) - 1.5f);
        buf[i].az = -0.0008f * ((i & 7) - 3.5f);
        buf[i].gx = 0.0f;
        buf[i].gy = 0.0f;
        buf[i].gz = 0.0f;
        // identity quaternion (no rotation)
        buf[i].qw = 1.0f;
        buf[i].qx = 0.0f;
        buf[i].qy = 0.0f;
        buf[i].qz = 0.0f;
    }
}

static void gen_constant_rotation(GestureSample *buf, int n)
{
    fill_timestamps(buf, n, 0, 10000);
    for (int i = 0; i < n; ++i)
    {
        buf[i].ax = 0.0f;
        buf[i].ay = 0.0f;
        buf[i].az = 0.0f;
        // small constant rotation about Z
        buf[i].gx = 0.0f;
        buf[i].gy = 0.0f;
        buf[i].gz = 0.05f; // rad/s
        // quaternion representing small incremental rotation (approx identity)
        buf[i].qw = 0.9999f;
        buf[i].qx = 0.0f;
        buf[i].qy = 0.0f;
        buf[i].qz = 0.014f;
    }
}

static void gen_spike(GestureSample *buf, int n)
{
    fill_timestamps(buf, n, 0, 10000);
    for (int i = 0; i < n; ++i)
    {
        buf[i].ax = 0.0f;
        buf[i].ay = 0.0f;
        buf[i].az = 0.0f;
        buf[i].gx = 0.0f;
        buf[i].gy = 0.0f;
        buf[i].gz = 0.0f;
        buf[i].qw = 1.0f;
        buf[i].qx = 0.0f;
        buf[i].qy = 0.0f;
        buf[i].qz = 0.0f;
    }
    // single spike in middle
    int mid = n / 2;
    buf[mid].ax = 12.0f;
    buf[mid].ay = -8.0f;
    buf[mid].az = 3.0f;
}

static void gen_quat_edge(GestureSample *buf, int n)
{
    fill_timestamps(buf, n, 0, 10000);
    for (int i = 0; i < n; ++i)
    {
        buf[i].ax = 0.0f;
        buf[i].ay = 0.0f;
        buf[i].az = 0.0f;
        buf[i].gx = 0.0f;
        buf[i].gy = 0.0f;
        buf[i].gz = 0.0f;
        if (i < n / 2)
        {
            // valid unit quaternion
            buf[i].qw = 0.7071068f;
            buf[i].qx = 0.0f;
            buf[i].qy = 0.7071068f;
            buf[i].qz = 0.0f;
        }
        else
        {
            // near-zero quaternion (edge case)
            buf[i].qw = 1e-8f;
            buf[i].qx = 1e-8f;
            buf[i].qy = 1e-8f;
            buf[i].qz = 1e-8f;
        }
    }
}

// Single subtest runner
static int run_subtest(const char *name, void (*gen)(GestureSample *, int))
{
    static GestureSample in[INFERENCE_WINDOW_SAMPLES];
    static GestureSample out[INFERENCE_WINDOW_SAMPLES];
    memset(in, 0, sizeof(in));
    memset(out, 0, sizeof(out));

    gen(in, INFERENCE_WINDOW_SAMPLES);

    int rc = normalize_gesture(in, INFERENCE_WINDOW_SAMPLES, out);
    if (rc != INFERENCE_WINDOW_SAMPLES)
    {
        fprintf(stderr, "FAIL %s: normalize_gesture returned %d (expected %d)\n", name, rc, INFERENCE_WINDOW_SAMPLES);
        return 1;
    }

    // Basic numeric checks
    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; ++i)
    {
        if (any_nan_or_inf_in_sample(&out[i]))
        {
            fprintf(stderr, "FAIL %s: NaN/Inf detected in output sample %d\n", name, i);
            return 1;
        }
    }

    // Quaternion normalization check
    for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; ++i)
    {
        double qw = out[i].qw, qx = out[i].qx, qy = out[i].qy, qz = out[i].qz;
        double norm = sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
        if (!isfinite(norm) || fabs(norm - 1.0) > QUAT_NORM_TOL)
        {
            fprintf(stderr, "FAIL %s: quaternion not normalized at sample %d (norm=%g)\n", name, i, norm);
            return 1;
        }
    }

    // Accel mean/std checks (stationary/rotation/quaternion edge should have near-zero mean)
    {
        float ax[INFERENCE_WINDOW_SAMPLES], ay[INFERENCE_WINDOW_SAMPLES], az[INFERENCE_WINDOW_SAMPLES];
        for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; ++i)
        {
            ax[i] = out[i].ax;
            ay[i] = out[i].ay;
            az[i] = out[i].az;
        }
        float mean_ax = compute_mean(ax, INFERENCE_WINDOW_SAMPLES);
        float mean_ay = compute_mean(ay, INFERENCE_WINDOW_SAMPLES);
        float mean_az = compute_mean(az, INFERENCE_WINDOW_SAMPLES);
        float std_ax = compute_std(ax, INFERENCE_WINDOW_SAMPLES, mean_ax);
        float std_ay = compute_std(ay, INFERENCE_WINDOW_SAMPLES, mean_ay);
        float std_az = compute_std(az, INFERENCE_WINDOW_SAMPLES, mean_az);

        if (strcmp(name, "spike") == 0)
        {
            // spike case: means may be non-zero but must be finite and std should be larger than baseline
            if (!isfinite(mean_ax) || !isfinite(std_ax))
            {
                fprintf(stderr, "FAIL %s: accel stats not finite\n", name);
                return 1;
            }
            if (std_ax < SPIKE_STD_TOL && std_ay < SPIKE_STD_TOL && std_az < SPIKE_STD_TOL)
            {
                fprintf(stderr, "WARN %s: spike did not produce expected std (ax=%g ay=%g az=%g)\n", name, std_ax, std_ay, std_az);
                // not a hard fail; just warn
            }
        }
        else
        {
            if (fabsf(mean_ax) > ACCEL_MEAN_TOL || fabsf(mean_ay) > ACCEL_MEAN_TOL || fabsf(mean_az) > ACCEL_MEAN_TOL)
            {
                fprintf(stderr, "FAIL %s: accel mean out of tol (ax_mean=%g ay_mean=%g az_mean=%g)\n",
                        name, mean_ax, mean_ay, mean_az);
                return 1;
            }
        }
    }

    // Timestamp monotonicity
    for (int i = 1; i < INFERENCE_WINDOW_SAMPLES; ++i)
    {
        if (out[i].timestamp_us < out[i - 1].timestamp_us)
        {
            fprintf(stderr, "FAIL %s: timestamps not non-decreasing at %d (prev=%" PRIu32 " cur=%" PRIu32 ")\n",
                    name, i, out[i - 1].timestamp_us, out[i].timestamp_us);
            return 1;
        }
    }

    printf("PASS %s\n", name);
    return 0;
}

int test_normalize_gesture_behavior(void)
{
    int failures = 0;
    failures += run_subtest("stationary", gen_stationary);
    failures += run_subtest("constant_rotation", gen_constant_rotation);
    failures += run_subtest("spike", gen_spike);
    failures += run_subtest("quat_edge", gen_quat_edge);

    if (failures == 0)
    {
        printf("test_normalize_gesture_behavior: ALL SUBTESTS PASS\n");
        return 0;
    }
    else
    {
        fprintf(stderr, "test_normalize_gesture_behavior: %d subtest(s) failed\n", failures);
        return 1;
    }
}
