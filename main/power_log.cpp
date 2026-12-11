// Power log: charge and voltage at every wake, sleep and battery check (see power_log.h).
#include "power_log.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "battery_fg.h"
#include "boot_profile.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_rtc_time.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "power_log";

// Bump when the record layout changes: an old log is then discarded.
#define PL_MAGIC 0x504C4F33u // "PLO3": stream_ms added
#define SOC_UNKNOWN 0xFFFFu

typedef struct
{
    uint32_t seq;
    uint32_t t_ds;     // RTC clock, 0.1 s (runs through deep sleep and restarts)
    uint16_t soc;      // 1/256 %, SOC_UNKNOWN if unread
    uint16_t mv;       // cell voltage, 0 if unread
    uint8_t kind;      // 'W' wake, 'C' battery check, 'S' sleep
    uint8_t detail;    // W: index into CAUSES; C: 1 = shutdown; S: power_log_sleep_t
    uint8_t vbus;      // USB power present
    uint8_t pad;
    uint32_t awake_ms; // C, S: time since the chip woke
    uint32_t state_ms[PL_STATE_COUNT]; // S: awake time by state
    uint32_t wifi_ms;  // S: awake time with Wi-Fi connected
    uint32_t stream_ms; // S: awake time streaming readings (raw_stream.h): Wi-Fi busy, not normal use
} pl_rec_t;

typedef struct
{
    uint32_t magic;
    uint32_t epoch; // Random per log: tells a new log from the old one's continuation
    uint32_t next_seq;
    uint16_t head;  // Next slot to write
    uint16_t count;
    uint64_t last_us; // esp_rtc_get_time_us() of the newest record
    uint32_t check;
    pl_rec_t rec[POWER_LOG_CAPACITY];
} pl_log_t;

// RTC_NOINIT: kept through deep sleep and restarts (a firmware update, an
// aborted sleep), random after power-up, hence the magic and check.
static RTC_NOINIT_ATTR pl_log_t s_log;

static SemaphoreHandle_t s_lock;
static StaticSemaphore_t s_lock_buf;
static volatile bool s_changed;

// Awake-time accounting (RAM: one wake only). gesture_task only.
static int64_t s_acc_last_us;
static int64_t s_state_us[PL_STATE_COUNT];
static int64_t s_wifi_us;
static int64_t s_stream_us;

// boot_profile_cause() values, stored as an index.
static const char *const CAUSES[] = {
    "motion", "battery_check", "sleep_test", "other_wake",
    "power_on", "restart", "usb_reset", "reset",
};
#define CAUSE_COUNT (sizeof(CAUSES) / sizeof(CAUSES[0]))

static const char *const SLEEP_KINDS[] = {"motion", "shutdown", "test"};

static uint32_t header_check(void)
{
    return s_log.magic ^ (s_log.epoch * 2654435761u) ^ (s_log.next_seq * 40503u) ^
           ((uint32_t)s_log.head << 16) ^ s_log.count ^ (uint32_t)s_log.last_us ^
           (uint32_t)(s_log.last_us >> 32);
}

static bool log_valid(uint64_t rtc_now)
{
    if (s_log.magic != PL_MAGIC || s_log.check != header_check())
        return false;
    if (s_log.head >= POWER_LOG_CAPACITY || s_log.count > POWER_LOG_CAPACITY)
        return false;
    // The RTC clock restarts with the chip (power-up, reset pin, brownout):
    // times from before then can't be compared with new ones.
    if (rtc_now < s_log.last_us)
        return false;
    switch (esp_reset_reason())
    {
    case ESP_RST_DEEPSLEEP:
    case ESP_RST_SW:
    case ESP_RST_PANIC:
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:
    case ESP_RST_USB:
        return true;
    default:
        return false;
    }
}

void power_log_init(void)
{
    s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);
    if (!log_valid(esp_rtc_get_time_us()))
    {
        memset(&s_log, 0, sizeof(s_log));
        s_log.magic = PL_MAGIC;
        s_log.epoch = esp_random();
        s_log.check = header_check();
    }
}

static void append(char kind, uint8_t detail, pl_rec_t *r)
{
    uint16_t soc = SOC_UNKNOWN, vcell = 0;
    if (!battery_fg_read_raw(&soc, &vcell))
        soc = SOC_UNKNOWN;
    const uint64_t rtc_now = esp_rtc_get_time_us();

    r->t_ds = (uint32_t)(rtc_now / 100000ULL);
    r->soc = soc;
    r->mv = (uint16_t)(((uint32_t)vcell * 5u) / 64u); // 78.125 uV per LSB
    r->kind = (uint8_t)kind;
    r->detail = detail;
    r->vbus = battery_fg_is_vbus_present() ? 1 : 0;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    r->seq = s_log.next_seq++;
    s_log.rec[s_log.head] = *r;
    s_log.head = (uint16_t)((s_log.head + 1) % POWER_LOG_CAPACITY);
    if (s_log.count < POWER_LOG_CAPACITY)
        s_log.count++;
    s_log.last_us = rtc_now;
    s_log.check = header_check();
    xSemaphoreGive(s_lock);
    s_changed = true;
}

void power_log_wake(void)
{
    const char *cause = boot_profile_cause();
    uint8_t idx = CAUSE_COUNT - 1;
    for (size_t i = 0; i < CAUSE_COUNT; i++)
        if (strcmp(cause, CAUSES[i]) == 0)
            idx = (uint8_t)i;
    pl_rec_t r = {};
    append('W', idx, &r);
}

void power_log_check(bool shutdown)
{
    pl_rec_t r = {};
    r.awake_ms = (uint32_t)(esp_timer_get_time() / 1000);
    append('C', shutdown ? 1 : 0, &r);
}

void power_log_account(power_log_state_t state, bool wifi_connected, bool streaming)
{
    const int64_t now = esp_timer_get_time();
    if (s_acc_last_us && state < PL_STATE_COUNT)
    {
        const int64_t dt = now - s_acc_last_us;
        s_state_us[state] += dt;
        if (wifi_connected)
            s_wifi_us += dt;
        if (streaming)
            s_stream_us += dt;
    }
    s_acc_last_us = now;
}

void power_log_sleep(power_log_sleep_t kind)
{
    pl_rec_t r = {};
    r.awake_ms = (uint32_t)(esp_timer_get_time() / 1000);
    for (int i = 0; i < PL_STATE_COUNT; i++)
        r.state_ms[i] = (uint32_t)(s_state_us[i] / 1000);
    r.wifi_ms = (uint32_t)(s_wifi_us / 1000);
    r.stream_ms = (uint32_t)(s_stream_us / 1000);
    append('S', (uint8_t)kind, &r);
}

bool power_log_changed(void)
{
    const bool changed = s_changed;
    s_changed = false;
    return changed;
}

// Appends to buf at *off; false once it no longer fits.
static bool put(char *buf, size_t len, size_t *off, const char *fmt, ...) __attribute__((format(printf, 4, 5)));
static bool put(char *buf, size_t len, size_t *off, const char *fmt, ...)
{
    if (*off >= len)
        return false;
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(buf + *off, len - *off, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= len - *off)
    {
        *off = len;
        return false;
    }
    *off += (size_t)n;
    return true;
}

// {"epoch":"1a2b3c4d","now":12345.6,"events":[...]}, oldest event first:
//   ["W", seq, t, vbus, soc, mv, cause]
//   ["C", seq, t, vbus, soc, mv, awake_ms, shutdown]
//   ["S", seq, t, vbus, soc, mv, awake_ms, kind, table_ms, hand_ms, armed_ms, cast_ms, wifi_ms, stream_ms]
// t and now: RTC clock in s. soc: 1/256 %, null if unread. mv: 0 if unread.
size_t power_log_json(char *buf, size_t len)
{
    if (!buf || !len)
        return 0;
    size_t off = 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = put(buf, len, &off, "{\"epoch\":\"%08lx\",\"now\":%.1f,\"events\":[",
                  (unsigned long)s_log.epoch, (double)(esp_rtc_get_time_us() / 100000ULL) / 10.0);
    const uint16_t first = (uint16_t)((s_log.head + POWER_LOG_CAPACITY - s_log.count) % POWER_LOG_CAPACITY);
    for (uint16_t i = 0; ok && i < s_log.count; i++)
    {
        const pl_rec_t *r = &s_log.rec[(first + i) % POWER_LOG_CAPACITY];
        char soc[8];
        if (r->soc == SOC_UNKNOWN)
            strcpy(soc, "null");
        else
            snprintf(soc, sizeof(soc), "%u", (unsigned)r->soc);
        ok = put(buf, len, &off, "%s[\"%c\",%lu,%lu.%lu,%u,%s,%u", i ? "," : "", (char)r->kind,
                 (unsigned long)r->seq, (unsigned long)(r->t_ds / 10), (unsigned long)(r->t_ds % 10),
                 (unsigned)r->vbus, soc, (unsigned)r->mv);
        if (ok && r->kind == 'W')
            ok = put(buf, len, &off, ",\"%s\"]", CAUSES[r->detail < CAUSE_COUNT ? r->detail : CAUSE_COUNT - 1]);
        else if (ok && r->kind == 'C')
            ok = put(buf, len, &off, ",%lu,%u]", (unsigned long)r->awake_ms, (unsigned)r->detail);
        else if (ok)
            ok = put(buf, len, &off, ",%lu,\"%s\",%lu,%lu,%lu,%lu,%lu,%lu]", (unsigned long)r->awake_ms,
                     SLEEP_KINDS[r->detail < 3 ? r->detail : 0], (unsigned long)r->state_ms[PL_TABLE],
                     (unsigned long)r->state_ms[PL_HAND], (unsigned long)r->state_ms[PL_ARMED],
                     (unsigned long)r->state_ms[PL_CAST], (unsigned long)r->wifi_ms,
                     (unsigned long)r->stream_ms);
    }
    xSemaphoreGive(s_lock);
    if (ok)
        ok = put(buf, len, &off, "]}");
    if (!ok)
    {
        ESP_LOGW(TAG, "Power log does not fit in %u bytes", (unsigned)len);
        return 0;
    }
    return off;
}
