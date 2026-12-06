// Host unit tests for main/crash_summary.c: the one-line crash summary that
// Home Assistant shows as "Last crash". It is the only trace of a crash on a
// sealed wand, so it must always fit Home Assistant's 255-character limit,
// never break the diagnostics JSON it is embedded in (one bad quote would
// blank every diagnostic sensor), and always keep the build ID that says
// which ELF decodes its addresses.
//
// Build & run: test/run_host_tests.ps1 (Windows, MSVC) or CTest with test/CMakeLists.txt;
// see docs/build_and_test.md section 1.
#include "crash_summary.h"

#include <stdio.h>
#include <string.h>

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

#define CHECK_STR(actual, expected)                                          \
    do                                                                       \
    {                                                                        \
        g_checks++;                                                          \
        if (strcmp((actual), (expected)) != 0)                               \
        {                                                                    \
            g_failures++;                                                    \
            printf("  FAIL %s:%d:\n    got      '%s'\n    expected '%s'\n",  \
                   __FILE__, __LINE__, (actual), (expected));                \
        }                                                                    \
    } while (0)

static const char *SHA = "79fa4f341c0ffee0123456789abcdef0123456789abcdef0123456789abcdef0";

// Safe to embed in a JSON string and on one line.
static int json_safe(const char *s)
{
    for (; *s; s++)
    {
        unsigned char ch = (unsigned char)*s;
        if (ch == '"' || ch == '\\' || ch < 0x20 || ch >= 0x7F)
            return 0;
    }
    return 1;
}

static void test_typical_exception(void)
{
    // The retail crash found on the wand: a LoadProhibited in inference_task.
    const uint32_t bt[] = {0x42012df5, 0x420134eb};
    crash_info_t c = {"", 28, "inference_task", 0x42012df8, bt, 2, false, SHA};
    char out[CRASH_SUMMARY_MAX];
    size_t n = crash_summary_format(&c, out, sizeof(out));
    CHECK_STR(out, "LoadProhibited in inference_task at 0x42012df8; backtrace 0x42012df5 0x420134eb; build 79fa4f34");
    CHECK(n == strlen(out));
}

static void test_reason_text_wins(void)
{
    // A watchdog or abort has a saved reason; the exception cause is then noise.
    crash_info_t c = {"Task watchdog got triggered.", 1, "web_ctl", 0x40380000, NULL, 0, false, SHA};
    char out[CRASH_SUMMARY_MAX];
    crash_summary_format(&c, out, sizeof(out));
    CHECK_STR(out, "Task watchdog got triggered in web_ctl at 0x40380000; build 79fa4f34");
}

static void test_unknown_cause(void)
{
    crash_info_t c = {NULL, 63, "t", 0x1, NULL, 0, false, NULL};
    char out[CRASH_SUMMARY_MAX];
    crash_summary_format(&c, out, sizeof(out));
    CHECK_STR(out, "EXCCAUSE 63 in t at 0x00000001");
    CHECK(crash_exc_cause_name(29) && strcmp(crash_exc_cause_name(29), "StoreProhibited") == 0);
    CHECK(crash_exc_cause_name(7) == NULL);
}

static void test_json_breaking_text_is_cleaned(void)
{
    // An assert message carries source text: quotes, backslashes, newlines.
    crash_info_t c = {"assert failed: x \"y\"\n path\\file.c\t", 0, "a\"b", 0x10, NULL, 0, false, SHA};
    char out[CRASH_SUMMARY_MAX];
    crash_summary_format(&c, out, sizeof(out));
    CHECK(json_safe(out));
    CHECK_STR(out, "assert failed: x 'y' path'file.c in a'b at 0x00000010; build 79fa4f34");
}

static void test_long_backtrace_fits_and_keeps_build(void)
{
    uint32_t bt[16];
    for (int i = 0; i < 16; i++)
        bt[i] = 0x42000000u + (uint32_t)i;
    char reason[200];
    memset(reason, 'r', sizeof(reason) - 1);
    reason[sizeof(reason) - 1] = '\0';
    crash_info_t c = {reason, 0, "a_long_task_name_over_16", 0x42001234, bt, 16, false, SHA};
    char out[CRASH_SUMMARY_MAX];
    size_t n = crash_summary_format(&c, out, sizeof(out));
    CHECK(n < CRASH_SUMMARY_MAX);
    CHECK(n <= 255);
    CHECK(strstr(out, " ...; build 79fa4f34") != NULL);  // trimmed, and said so
    CHECK(strlen(out) - strlen("; build 79fa4f34") == (size_t)(strstr(out, "; build") - out));
    CHECK(strstr(out, "0x42000000") != NULL);           // the innermost frames are kept
}

static void test_corrupted_stack_is_marked(void)
{
    const uint32_t bt[] = {0x42000001};
    crash_info_t c = {"", 28, "t", 0x2, bt, 1, true, NULL};
    char out[CRASH_SUMMARY_MAX];
    crash_summary_format(&c, out, sizeof(out));
    CHECK_STR(out, "LoadProhibited in t at 0x00000002; backtrace 0x42000001 ...");

    crash_info_t d = {"", 28, "t", 0x2, NULL, 0, true, NULL};
    crash_summary_format(&d, out, sizeof(out));
    CHECK_STR(out, "LoadProhibited in t at 0x00000002; stack corrupted");
}

static void test_small_buffers(void)
{
    const uint32_t bt[] = {0x42012df5};
    crash_info_t c = {"", 28, "inference_task", 0x42012df8, bt, 1, false, SHA};
    char out[24];
    memset(out, 'X', sizeof(out));
    size_t n = crash_summary_format(&c, out, sizeof(out));
    CHECK(n < sizeof(out));
    CHECK(out[n] == '\0');
    char tiny[10]; // Shorter than the build suffix
    n = crash_summary_format(&c, tiny, sizeof(tiny));
    CHECK(n < sizeof(tiny) && tiny[n] == '\0');
    CHECK(crash_summary_format(&c, out, 0) == 0);
    CHECK(crash_summary_format(NULL, out, sizeof(out)) == 0 && out[0] == '\0');
}

int main(void)
{
    printf("crash_summary\n");
    test_typical_exception();
    test_reason_text_wins();
    test_unknown_cause();
    test_json_breaking_text_is_cleaned();
    test_long_backtrace_fits_and_keeps_build();
    test_corrupted_stack_is_marked();
    test_small_buffers();
    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
