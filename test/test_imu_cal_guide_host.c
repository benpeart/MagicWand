// Host unit tests for main/imu_cal_guide.c: the guided BNO08x calibration must
// only succeed after the user really held several distinct poses and then laid
// the wand down, and must fail clearly otherwise.
//
// Build & run: test/run_host_tests.ps1 (Windows, MSVC) or CTest with test/CMakeLists.txt;
// see docs/build_and_test.md section 1.
#include "imu_cal_guide.h"

#include <math.h>
#include <stdio.h>

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                          \
    do                                                                       \
    {                                                                        \
        g_checks++;                                                          \
        if (!(cond))                                                         \
        {                                                                    \
            g_failures++;                                                    \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
        }                                                                    \
    } while (0)

// Six axis-aligned orientations, 90 degrees apart.
static const float POSES[6][3] = {
    {0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}};

// Holds `up` still for hold_ms in 50 ms steps; returns the last non-NONE event.
static cal_event_t hold(cal_guide_t *g, uint32_t *t, const float up[3], uint32_t hold_ms,
                        bool at_rest, bool acc_ok)
{
    cal_event_t last = CAL_EVT_NONE;
    for (uint32_t ms = 0; ms <= hold_ms; ms += 50)
    {
        cal_event_t e = cal_guide_update(g, *t, up, true, at_rest, acc_ok);
        if (e != CAL_EVT_NONE)
            last = e;
        *t += 50;
    }
    return last;
}

// Moving between poses: not still.
static void move(cal_guide_t *g, uint32_t *t, const float up[3])
{
    cal_guide_update(g, *t, up, false, false, false);
    *t += 300;
}

static void test_quaternion_up(void)
{
    printf("gravity direction from quaternion\n");
    float up[3];
    cal_up_from_quat(1, 0, 0, 0, up); // Identity: up is +Z
    CHECK(fabsf(up[2] - 1.0f) < 1e-5f);
    float s = sqrtf(0.5f);
    cal_up_from_quat(s, s, 0, 0, up); // +90 deg about X: up is +Y in the body
    CHECK(fabsf(up[1] - 1.0f) < 1e-5f && fabsf(up[2]) < 1e-5f);
    CHECK(fabsf(cal_angle_deg(POSES[0], POSES[2]) - 90.0f) < 0.01f);
    CHECK(cal_is_still(0.05f, 0.1f));
    CHECK(!cal_is_still(0.5f, 0.1f));
    CHECK(!cal_is_still(0.05f, 1.0f));
}

static void test_happy_path(void)
{
    printf("happy path: 4 poses then rest\n");
    cal_guide_t g;
    uint32_t t = 1000;
    cal_guide_start(&g, t);
    for (int i = 0; i < 3; i++)
    {
        CHECK(hold(&g, &t, POSES[i], 1100, false, false) == CAL_EVT_POSE_CAPTURED);
        move(&g, &t, POSES[i]);
    }
    CHECK(hold(&g, &t, POSES[3], 1100, false, false) == CAL_EVT_POSES_DONE);
    CHECK(g.phase == CAL_PHASE_REST);
    move(&g, &t, POSES[0]);
    CHECK(hold(&g, &t, POSES[0], 3100, true, true) == CAL_EVT_DONE);
    CHECK(g.phase == CAL_PHASE_DONE);
}

// The bug this guide fixes: sitting still in one pose must never succeed.
static void test_same_pose_never_counts_twice(void)
{
    printf("one pose held repeatedly does not progress\n");
    cal_guide_t g;
    uint32_t t = 0;
    cal_guide_start(&g, t);
    CHECK(hold(&g, &t, POSES[0], 1100, true, true) == CAL_EVT_POSE_CAPTURED);
    for (int i = 0; i < 5; i++)
    {
        move(&g, &t, POSES[0]);
        CHECK(hold(&g, &t, POSES[0], 1100, true, true) == CAL_EVT_NONE);
    }
    // A pose only 20 degrees away is still "the same" orientation.
    float near[3] = {sinf(0.35f), 0, cosf(0.35f)};
    move(&g, &t, near);
    CHECK(hold(&g, &t, near, 1100, true, true) == CAL_EVT_NONE);
    CHECK(g.pose_count == 1);
}

static void test_short_hold_ignored(void)
{
    printf("holds shorter than 1 s are ignored\n");
    cal_guide_t g;
    uint32_t t = 0;
    cal_guide_start(&g, t);
    CHECK(hold(&g, &t, POSES[0], 600, false, false) == CAL_EVT_NONE);
    move(&g, &t, POSES[1]);
    CHECK(g.pose_count == 0);
}

static void test_rest_needs_accuracy(void)
{
    printf("rest waits for accuracy, then fails as ACCURACY on timeout\n");
    cal_guide_t g;
    uint32_t t = 0;
    cal_guide_start(&g, t);
    for (int i = 0; i < 4; i++)
    {
        hold(&g, &t, POSES[i], 1100, false, false);
        move(&g, &t, POSES[i]);
    }
    CHECK(g.phase == CAL_PHASE_REST);
    CHECK(hold(&g, &t, POSES[0], 5000, true, false) == CAL_EVT_NONE); // Not yet accurate
    // Accuracy arrives late but before the deadline: success.
    CHECK(hold(&g, &t, POSES[0], 100, true, true) == CAL_EVT_DONE);

    cal_guide_start(&g, 0);
    t = 0;
    for (int i = 0; i < 4; i++)
    {
        hold(&g, &t, POSES[i], 1100, false, false);
        move(&g, &t, POSES[i]);
    }
    cal_event_t e = hold(&g, &t, POSES[0], CAL_TIMEOUT_MS, true, false);
    CHECK(e == CAL_EVT_FAILED);
    CHECK(g.failure == CAL_FAIL_ACCURACY);
}

static void test_timeout(void)
{
    printf("timeout before poses are done\n");
    cal_guide_t g;
    uint32_t t = 0;
    cal_guide_start(&g, t);
    hold(&g, &t, POSES[0], 1100, false, false);
    t = CAL_TIMEOUT_MS + 1;
    CHECK(cal_guide_update(&g, t, POSES[1], true, false, false) == CAL_EVT_FAILED);
    CHECK(g.failure == CAL_FAIL_TIMEOUT);
    CHECK(cal_guide_update(&g, t + 50, POSES[1], true, false, false) == CAL_EVT_NONE); // Stays failed
}

int main(void)
{
    test_quaternion_up();
    test_happy_path();
    test_same_pose_never_counts_twice();
    test_short_hold_ignored();
    test_rest_needs_accuracy();
    test_timeout();
    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
