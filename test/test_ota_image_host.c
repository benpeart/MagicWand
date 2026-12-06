// Host unit tests for main/ota_image.c: the checks an uploaded firmware image
// must pass before the wand erases anything, and the /version reply that
// tools/upload_firmware.ps1 and the settings page read. A regression here
// would either brick-by-upload (a wrong file flashed) or break update tooling.
//
// Build & run: test/run_host_tests.ps1 (Windows, MSVC) or CTest with test/CMakeLists.txt;
// see docs/build_and_test.md section 1.
#include "ota_image.h"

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

#define IMG_LEN 300

// The first bytes of an ESP32 app image as idf.py builds it.
static void make_image(uint8_t *img, const char *project, const char *version)
{
    memset(img, 0, IMG_LEN);
    img[0] = OI_IMAGE_MAGIC;
    img[1] = 4; // Segment count; not checked
    const uint32_t m = OI_APP_DESC_MAGIC;
    img[OI_APP_DESC_OFFSET + 0] = (uint8_t)(m & 0xFF);
    img[OI_APP_DESC_OFFSET + 1] = (uint8_t)((m >> 8) & 0xFF);
    img[OI_APP_DESC_OFFSET + 2] = (uint8_t)((m >> 16) & 0xFF);
    img[OI_APP_DESC_OFFSET + 3] = (uint8_t)((m >> 24) & 0xFF);
    // The fields are fixed-size and need not be NUL-terminated when full.
    memcpy(img + OI_VERSION_OFFSET, version, strnlen(version, OI_FIELD_LEN));
    memcpy(img + OI_PROJECT_OFFSET, project, strnlen(project, OI_FIELD_LEN));
}

// The upload script reads the version at byte 48; keep the layout pinned.
_Static_assert(OI_VERSION_OFFSET == 48, "tools/upload_firmware.ps1 reads the version at byte 48");
_Static_assert(OI_PROJECT_OFFSET == 80, "project name offset changed");
_Static_assert(OI_MIN_HEADER_BYTES == 112, "header bytes needed changed");

static void test_size(void)
{
    printf("size\n");
    char msg[128];
    const size_t slot = 0x300000;
    CHECK(oi_check_size(1220 * 1024, slot, msg, sizeof(msg)) == OI_OK);
    CHECK(oi_check_size(slot, slot, msg, sizeof(msg)) == OI_OK); // Exactly fills the slot
    msg[0] = '\0';
    CHECK(oi_check_size(slot + 1, slot, msg, sizeof(msg)) == OI_BAD_SIZE);
    CHECK(strstr(msg, "doesn't fit") != NULL);
    CHECK(oi_check_size(0, slot, msg, sizeof(msg)) == OI_BAD_SIZE); // Empty POST
}

static void test_header(void)
{
    printf("header\n");
    uint8_t img[IMG_LEN];
    char ver[OI_FIELD_LEN + 1];
    char msg[128];

    make_image(img, "magic_wand", "2.3.2");
    CHECK(oi_check_header(img, sizeof(img), "magic_wand", ver, msg, sizeof(msg)) == OI_OK);
    CHECK(strcmp(ver, "2.3.2") == 0);
    // Exactly the minimum is enough
    CHECK(oi_check_header(img, OI_MIN_HEADER_BYTES, "magic_wand", ver, msg, sizeof(msg)) == OI_OK);

    // A 32-character version fills its field with no terminator
    make_image(img, "magic_wand", "0123456789abcdef0123456789abcdef");
    CHECK(oi_check_header(img, sizeof(img), "magic_wand", ver, msg, sizeof(msg)) == OI_OK);
    CHECK(strcmp(ver, "0123456789abcdef0123456789abcdef") == 0);

    // Another project's firmware (another board) is refused, by exact name
    make_image(img, "other_project", "1.0.0");
    msg[0] = '\0';
    CHECK(oi_check_header(img, sizeof(img), "magic_wand", ver, msg, sizeof(msg)) == OI_WRONG_PROJECT);
    CHECK(strstr(msg, "Image is for project 'other_project'") != NULL);
    CHECK(ver[0] == '\0');
    make_image(img, "magic_wand2", "1.0.0");
    CHECK(oi_check_header(img, sizeof(img), "magic_wand", ver, msg, sizeof(msg)) == OI_WRONG_PROJECT);
    make_image(img, "magic", "1.0.0");
    CHECK(oi_check_header(img, sizeof(img), "magic_wand", ver, msg, sizeof(msg)) == OI_WRONG_PROJECT);
    make_image(img, "magic_wand", "1.0.0");
    CHECK(oi_check_header(img, sizeof(img), NULL, ver, msg, sizeof(msg)) == OI_WRONG_PROJECT);

    // Not a firmware image: wrong image magic, or wrong app-descriptor magic
    make_image(img, "magic_wand", "2.3.2");
    img[0] = 0x00;
    msg[0] = '\0';
    CHECK(oi_check_header(img, sizeof(img), "magic_wand", ver, msg, sizeof(msg)) == OI_NOT_FIRMWARE);
    CHECK(strstr(msg, "Not an ESP32 firmware image") != NULL);
    make_image(img, "magic_wand", "2.3.2");
    img[OI_APP_DESC_OFFSET] ^= 0xFF;
    CHECK(oi_check_header(img, sizeof(img), "magic_wand", ver, msg, sizeof(msg)) == OI_NOT_FIRMWARE);

    // A text file (e.g. the wrong thing picked in the browser)
    uint8_t text[IMG_LEN];
    memset(text, 'x', sizeof(text));
    memcpy(text, "{\"version\":\"2.3.2\"}", 19);
    CHECK(oi_check_header(text, sizeof(text), "magic_wand", ver, msg, sizeof(msg)) == OI_NOT_FIRMWARE);
    // The bootloader (also starts with 0xE9) has no app descriptor at offset 32
    memset(text, 0, sizeof(text));
    text[0] = OI_IMAGE_MAGIC;
    CHECK(oi_check_header(text, sizeof(text), "magic_wand", ver, msg, sizeof(msg)) == OI_NOT_FIRMWARE);

    // Too short to judge
    make_image(img, "magic_wand", "2.3.2");
    CHECK(oi_check_header(img, OI_MIN_HEADER_BYTES - 1, "magic_wand", ver, msg, sizeof(msg)) == OI_TOO_SHORT);
    CHECK(oi_check_header(NULL, 0, "magic_wand", ver, msg, sizeof(msg)) == OI_TOO_SHORT);
}

static void test_version_json(void)
{
    printf("version json\n");
    char buf[256];
    size_t n = oi_version_json(buf, sizeof(buf), "magic_wand", "2.3.2", "ota_1", true, "");
    const char *want = "{\"project\":\"magic_wand\",\"version\":\"2.3.2\",\"partition\":\"ota_1\","
                       "\"confirmed\":true,\"rolled_back\":\"\"}\n";
    CHECK(strcmp(buf, want) == 0);
    CHECK(n == strlen(want));

    // First boot of a new firmware, after an earlier one rolled back
    oi_version_json(buf, sizeof(buf), "magic_wand", "2.3.4", "ota_0", false, "2.3.3");
    CHECK(strstr(buf, "\"confirmed\":false") != NULL);
    CHECK(strstr(buf, "\"rolled_back\":\"2.3.3\"") != NULL);

    // Quotes and backslashes are escaped and control characters dropped, so the
    // reply always parses
    oi_version_json(buf, sizeof(buf), "magic_wand", "2.3\"x\\y\n", "ota_0", true, NULL);
    CHECK(strstr(buf, "\"version\":\"2.3\\\"x\\\\y\"") != NULL);
    CHECK(strstr(buf, "\"rolled_back\":\"\"") != NULL); // NULL is empty

    // Too small: 0 and an empty string, never a truncated reply
    char small[16];
    CHECK(oi_version_json(small, sizeof(small), "magic_wand", "2.3.2", "ota_1", true, "") == 0);
    CHECK(small[0] == '\0');
    CHECK(oi_version_json(buf, strlen(want), "magic_wand", "2.3.2", "ota_1", true, "") == 0);     // No room for NUL
    CHECK(oi_version_json(buf, strlen(want) + 1, "magic_wand", "2.3.2", "ota_1", true, "") == n); // Exact fit
    CHECK(oi_version_json(buf, 0, "a", "b", "c", true, "") == 0);
    CHECK(oi_version_json(NULL, 10, "a", "b", "c", true, "") == 0);
}

int main(void)
{
    test_size();
    test_header();
    test_version_json();
    printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
