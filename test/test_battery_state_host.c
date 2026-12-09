// Host unit tests for main/battery_state.c (Home Assistant battery state and time to full).
// Build & run: test/run_host_tests.ps1 (Windows, MSVC) or CTest with test/CMakeLists.txt;
// see docs/build_and_test.md section 1.
#include "battery_state.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_checks = 0;
static int s_failures = 0;

#define CHECK(cond)                                                       \
    do                                                                    \
    {                                                                     \
        s_checks++;                                                       \
        if (!(cond))                                                      \
        {                                                                 \
            s_failures++;                                                 \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                 \
    } while (0)

#define SETTLED (BATTERY_RATE_SETTLE_SECS + 1U)

static void test_classify(void)
{
    printf("classify\n");
    // No USB: on battery, whatever the gauge says.
    CHECK(battery_state_classify(false, 50, -3.0f, 0) == BATTERY_STATE_ON_BATTERY);
    CHECK(battery_state_classify(false, -1, NAN, 0) == BATTERY_STATE_ON_BATTERY);
    CHECK(battery_state_classify(false, 100, 0.0f, 0) == BATTERY_STATE_ON_BATTERY);

    // USB and the battery filling.
    CHECK(battery_state_classify(true, 77, 68.4f, SETTLED) == BATTERY_STATE_CHARGING);
    CHECK(battery_state_classify(true, 10, BATTERY_MIN_CHARGE_RATE, SETTLED) == BATTERY_STATE_CHARGING);

    // USB and full.
    CHECK(battery_state_classify(true, 100, 0.0f, SETTLED) == BATTERY_STATE_FULL);
    CHECK(battery_state_classify(true, BATTERY_FULL_PERCENT, 30.0f, SETTLED) == BATTERY_STATE_FULL);
    CHECK(battery_state_classify(true, BATTERY_DONE_PERCENT, 0.2f, SETTLED) == BATTERY_STATE_FULL);
    CHECK(battery_state_classify(true, BATTERY_DONE_PERCENT, -0.5f, SETTLED) == BATTERY_STATE_FULL);

    // USB, not full, not filling, long after plugging in: not charging.
    CHECK(battery_state_classify(true, 60, 0.0f, SETTLED) == BATTERY_STATE_NOT_CHARGING);
    CHECK(battery_state_classify(true, 60, -5.0f, SETTLED) == BATTERY_STATE_NOT_CHARGING);
    CHECK(battery_state_classify(true, BATTERY_DONE_PERCENT - 1, 0.5f, SETTLED) == BATTERY_STATE_NOT_CHARGING);

    // Just plugged in: the gauge's rate still shows the drain from before.
    CHECK(battery_state_classify(true, 60, -5.0f, 0) == BATTERY_STATE_CHARGING);
    CHECK(battery_state_classify(true, 60, -5.0f, BATTERY_RATE_SETTLE_SECS - 1U) == BATTERY_STATE_CHARGING);

    // Rate unknown on USB below full: assume the charger is running.
    CHECK(battery_state_classify(true, 60, NAN, SETTLED) == BATTERY_STATE_CHARGING);
    CHECK(battery_state_classify(true, BATTERY_DONE_PERCENT, NAN, SETTLED) == BATTERY_STATE_CHARGING);

    // Gauge unreadable on USB.
    CHECK(battery_state_classify(true, -1, 20.0f, SETTLED) == BATTERY_STATE_UNKNOWN);
}

static void test_names(void)
{
    printf("names\n");
    CHECK(strcmp(battery_state_name(BATTERY_STATE_ON_BATTERY), "On battery") == 0);
    CHECK(strcmp(battery_state_name(BATTERY_STATE_CHARGING), "Charging") == 0);
    CHECK(strcmp(battery_state_name(BATTERY_STATE_FULL), "Full") == 0);
    CHECK(strcmp(battery_state_name(BATTERY_STATE_NOT_CHARGING), "Not charging") == 0);
    CHECK(strcmp(battery_state_name(BATTERY_STATE_UNKNOWN), "Unknown") == 0);
    CHECK(strcmp(battery_state_name((battery_state_t)99), "Unknown") == 0);
}

static void test_time_to_full(void)
{
    printf("time to full\n");
    // 77% at 68.4 %/h: 23% / 68.4 * 60 = 20.2 min.
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, 77, 68.4f) == 20);
    // 50% at 25 %/h: two hours.
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, 50, 25.0f) == 120);
    // Rounds to the nearest minute, never below one.
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, 97, 600.0f) == 1);
    // Very slow charge: capped at a day.
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, 0, 1.0f) == BATTERY_TTF_MAX_MIN);

    // No estimate: not charging, near full, rate too small or unknown.
    CHECK(battery_time_to_full_min(BATTERY_STATE_ON_BATTERY, 50, 25.0f) == -1);
    CHECK(battery_time_to_full_min(BATTERY_STATE_FULL, 99, 25.0f) == -1);
    CHECK(battery_time_to_full_min(BATTERY_STATE_NOT_CHARGING, 50, 0.0f) == -1);
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, BATTERY_TTF_MAX_PERCENT + 1, 25.0f) == -1);
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, 60, NAN) == -1);
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, 60, -5.0f) == -1); // just plugged in
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, 60, 0.5f) == -1);
    CHECK(battery_time_to_full_min(BATTERY_STATE_CHARGING, -1, 25.0f) == -1);
}

int main(void)
{
    test_classify();
    test_names();
    test_time_to_full();
    printf("%d checks, %d failures\n", s_checks, s_failures);
    return s_failures ? 1 : 0;
}
