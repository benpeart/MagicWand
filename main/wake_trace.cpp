// Wake trace: the IMU readings of the first seconds after a pickup (see wake_trace.h).
#include "wake_trace.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "boot_profile.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#if CONFIG_WAND_SLEEP_TEST

#define MAX_ROWS ((WAKE_TRACE_MS / 10) + 20) // 100 Hz, with room for jitter

typedef struct __attribute__((packed))
{
    uint16_t t_ms;
    int16_t g[3]; // mrad/s
    int16_t a[3]; // mm/s^2
    int16_t q[4]; // x 30000
    uint8_t stability;
    uint8_t state;
} trace_row_t;

static trace_row_t s_rows[MAX_ROWS];
static int s_count;
static int64_t s_start_us; // Sample time of the first row
static bool s_active;      // Recording (gesture_task only)
static bool s_complete;    // Published by gesture_task, read by ha_task
static bool s_reported;

static int16_t clamp16(float v)
{
    if (!isfinite(v))
        return 0;
    if (v > 32767.0f)
        return 32767;
    if (v < -32768.0f)
        return -32768;
    return (int16_t)lrintf(v);
}

void wake_trace_begin(void)
{
    s_active = strcmp(boot_profile_cause(), "motion") == 0;
    s_count = 0;
    s_start_us = 0;
}

bool wake_trace_add(const RawImuSample *s, uint8_t state)
{
    if (!s_active || !s)
        return false;
    const int64_t t = s->timestamp_us > 0 ? s->timestamp_us : esp_timer_get_time();
    if (s_count == 0)
        s_start_us = t;
    trace_row_t *r = &s_rows[s_count++];
    r->t_ms = (uint16_t)(t / 1000);
    r->g[0] = clamp16(s->gx * 1000.0f);
    r->g[1] = clamp16(s->gy * 1000.0f);
    r->g[2] = clamp16(s->gz * 1000.0f);
    r->a[0] = clamp16(s->ax * 1000.0f);
    r->a[1] = clamp16(s->ay * 1000.0f);
    r->a[2] = clamp16(s->az * 1000.0f);
    r->q[0] = clamp16(s->qw * 30000.0f);
    r->q[1] = clamp16(s->qx * 30000.0f);
    r->q[2] = clamp16(s->qy * 30000.0f);
    r->q[3] = clamp16(s->qz * 30000.0f);
    r->stability = s->stability;
    r->state = state;
    if (s_count < MAX_ROWS && (t - s_start_us) < (int64_t)WAKE_TRACE_MS * 1000LL)
        return false;
    s_active = false;
    __atomic_store_n(&s_complete, true, __ATOMIC_RELEASE); // The rows are written before this
    return true;
}

static size_t base64(const uint8_t *in, size_t n, char *out, size_t cap)
{
    static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3)
    {
        if (o + 4 >= cap)
            return 0;
        const uint32_t v = ((uint32_t)in[i] << 16) | ((i + 1 < n ? in[i + 1] : 0) << 8) | (i + 2 < n ? in[i + 2] : 0);
        out[o++] = T[(v >> 18) & 63];
        out[o++] = T[(v >> 12) & 63];
        out[o++] = i + 1 < n ? T[(v >> 6) & 63] : '=';
        out[o++] = i + 2 < n ? T[v & 63] : '=';
    }
    out[o] = '\0';
    return o;
}

bool wake_trace_take_report(char *buf, size_t len)
{
    if (s_reported || !buf || !__atomic_load_n(&s_complete, __ATOMIC_ACQUIRE))
        return false;
    s_reported = true;
    int off = snprintf(buf, len, "{\"cycle\":%lu,\"rate_hz\":100,\"fmt\":\"<H3h3h4hBB\",\"n\":%d,\"data\":\"",
                       (unsigned long)boot_profile_cycle(), s_count);
    if (off <= 0 || (size_t)off >= len)
        return false;
    const size_t b = base64((const uint8_t *)s_rows, (size_t)s_count * sizeof(trace_row_t), buf + off, len - off);
    if (b == 0 || (size_t)off + b + 3 > len)
        return false;
    memcpy(buf + off + b, "\"}", 3);
    return true;
}

#else

void wake_trace_begin(void) {}
bool wake_trace_add(const RawImuSample *, uint8_t) { return false; }
bool wake_trace_take_report(char *, size_t) { return false; }

#endif
