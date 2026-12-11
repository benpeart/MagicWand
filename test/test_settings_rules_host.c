// Host unit tests for main/settings_rules.c (setup-portal value validation).
// Build & run: test/run_host_tests.ps1 (Windows, MSVC) or CTest with test/CMakeLists.txt;
// see docs/build_and_test.md section 1.
#include "settings_rules.h"

#include <stdio.h>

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

static void test_device_id(void)
{
    printf("device id\n");
    CHECK(sr_valid_device_id("magic_wand_001"));
    CHECK(sr_valid_device_id("wand-2"));
    CHECK(sr_valid_device_id("a"));
    CHECK(sr_valid_device_id("abcdefghijklmnopqrstuvwxyz012345"));   // 32
    CHECK(!sr_valid_device_id("abcdefghijklmnopqrstuvwxyz0123456")); // 33
    CHECK(!sr_valid_device_id(""));
    CHECK(!sr_valid_device_id(NULL));
    CHECK(!sr_valid_device_id("Wand"));       // capitals
    CHECK(!sr_valid_device_id("wand/1"));     // MQTT level separator
    CHECK(!sr_valid_device_id("wand+"));      // MQTT wildcard
    CHECK(!sr_valid_device_id("wand#"));      // MQTT wildcard
    CHECK(!sr_valid_device_id("my wand"));
}

static void test_text(void)
{
    printf("text\n");
    CHECK(sr_valid_text("Magic Wand", 32, false));
    CHECK(sr_valid_text("", 32, true));
    CHECK(!sr_valid_text("", 32, false));
    CHECK(!sr_valid_text("say \"hi\"", 32, false)); // breaks JSON
    CHECK(!sr_valid_text("back\\slash", 32, false));
    CHECK(!sr_valid_text("tab\there", 32, false));
    CHECK(!sr_valid_text("12345", 4, false));
    CHECK(sr_valid_text("1234", 4, false));
    CHECK(!sr_valid_text(NULL, 4, true));
}

static void test_passwords(void)
{
    printf("passwords\n");
    CHECK(sr_valid_wpa2_pass("12345678"));
    CHECK(!sr_valid_wpa2_pass("1234567"));
    CHECK(sr_valid_wpa2_pass("123456789012345678901234567890123456789012345678901234567890123"));   // 63
    CHECK(!sr_valid_wpa2_pass("1234567890123456789012345678901234567890123456789012345678901234")); // 64
    CHECK(!sr_valid_wpa2_pass("pass\nword"));
    CHECK(sr_valid_wpa2_pass("with spaces ok"));
    CHECK(sr_valid_wifi_pass(""));   // open network
    CHECK(!sr_valid_wifi_pass("short"));
    CHECK(sr_valid_wifi_pass("longenough"));
}

static void test_ipv4(void)
{
    printf("ipv4\n");
    uint32_t a = 0;
    CHECK(sr_parse_ipv4("192.168.2.71", &a) && a == 0xC0A80247u);
    CHECK(sr_valid_ipv4("0.0.0.0"));
    CHECK(sr_valid_ipv4("255.255.255.255"));
    CHECK(!sr_valid_ipv4("256.1.1.1"));
    CHECK(!sr_valid_ipv4("1.1.1"));
    CHECK(!sr_valid_ipv4("1.1.1.1.1"));
    CHECK(!sr_valid_ipv4("1.1.1.1 "));
    CHECK(!sr_valid_ipv4("1..1.1"));
    CHECK(!sr_valid_ipv4("-1.1.1.1"));
    CHECK(!sr_valid_ipv4("1.1.1.0001"));
    CHECK(!sr_valid_ipv4(""));
    CHECK(sr_valid_netmask("255.255.255.0"));
    CHECK(sr_valid_netmask("255.255.254.0"));
    CHECK(sr_valid_netmask("255.255.255.255"));
    CHECK(!sr_valid_netmask("255.0.255.0"));
    CHECK(!sr_valid_netmask("0.0.0.0"));
}

static void test_static_set(void)
{
    printf("static ip set\n");
    CHECK(sr_valid_static_ip_set("", "", "", ""));                                     // DHCP
    CHECK(sr_valid_static_ip_set(NULL, NULL, NULL, NULL));
    CHECK(sr_valid_static_ip_set("192.168.2.71", "192.168.2.1", "255.255.255.0", ""));
    CHECK(sr_valid_static_ip_set("192.168.2.71", "192.168.2.1", "255.255.255.0", "1.1.1.1"));
    CHECK(!sr_valid_static_ip_set("192.168.2.71", "", "255.255.255.0", ""));          // partial
    CHECK(!sr_valid_static_ip_set("192.168.2.71", "192.168.3.1", "255.255.255.0", "")); // gw outside subnet
    CHECK(!sr_valid_static_ip_set("192.168.2.1", "192.168.2.1", "255.255.255.0", ""));  // ip == gw
    CHECK(!sr_valid_static_ip_set("192.168.2.0", "192.168.2.1", "255.255.255.0", ""));  // network addr
    CHECK(!sr_valid_static_ip_set("192.168.2.255", "192.168.2.1", "255.255.255.0", "")); // broadcast
    CHECK(!sr_valid_static_ip_set("192.168.2.71", "192.168.2.1", "255.0.255.0", ""));
    CHECK(!sr_valid_static_ip_set("192.168.2.71", "192.168.2.1", "255.255.255.0", "x"));
    CHECK(!sr_valid_static_ip_set("", "", "", "1.1.1.1")); // DNS without static IP
}

static void test_host_and_uri(void)
{
    printf("host / mqtt uri\n");
    CHECK(sr_valid_host("192.168.1.198"));
    CHECK(sr_valid_host("homeassistant.local"));
    CHECK(!sr_valid_host(""));
    CHECK(!sr_valid_host("has space"));
    CHECK(!sr_valid_host("-bad"));
    CHECK(sr_valid_mqtt_uri("mqtt://192.168.2.145:1883"));
    CHECK(sr_valid_mqtt_uri("mqtt://broker"));
    CHECK(sr_valid_mqtt_uri("mqtts://broker.example.com:8883"));
    CHECK(sr_valid_mqtt_uri("ws://broker:9001/mqtt"));
    CHECK(sr_valid_mqtt_uri("wss://broker/mqtt"));
    CHECK(!sr_valid_mqtt_uri("http://broker"));
    CHECK(!sr_valid_mqtt_uri("192.168.2.145:1883"));
    CHECK(!sr_valid_mqtt_uri("mqtt://"));
    CHECK(!sr_valid_mqtt_uri("mqtt://broker:0"));
    CHECK(!sr_valid_mqtt_uri("mqtt://broker:65536"));
    CHECK(!sr_valid_mqtt_uri("mqtt://broker:-1"));
    CHECK(!sr_valid_mqtt_uri("mqtt://broker:"));
    CHECK(!sr_valid_mqtt_uri("mqtt://bro ker"));
    CHECK(!sr_valid_mqtt_uri("mqtt://broker/pa th"));

    printf("collector url / token\n");
    CHECK(sr_valid_collector_url(""));
    CHECK(sr_valid_collector_url("wss://wand.peartcraft.com/wand"));
    CHECK(sr_valid_collector_url("ws://192.168.1.198:5000/wand"));
    CHECK(!sr_valid_collector_url("https://wand.peartcraft.com/wand"));
    CHECK(!sr_valid_collector_url("mqtt://broker"));
    CHECK(!sr_valid_collector_url("wss://"));
    CHECK(!sr_valid_collector_url("wss://host:0/wand"));
    CHECK(!sr_valid_collector_url("wss://ho st/wand"));
    CHECK(sr_valid_collector_token(""));
    CHECK(sr_valid_collector_token("abcdefghijklmnopqrstuvwx"));                 // 24
    CHECK(sr_valid_collector_token("Abc-_.~+/=0123456789abcdefghij"));
    CHECK(!sr_valid_collector_token("abcdefghijklmnopqrstuvw"));                 // 23
    CHECK(!sr_valid_collector_token("abcdefghijklmnopqrstuvwx yz"));             // space
    CHECK(!sr_valid_collector_token("abcdefghijklmnopqrstuvwx\"z"));            // quote
    CHECK(!sr_valid_collector_token("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa")); // 81
}

static void test_hostname(void)
{
    printf("hostname\n");
    CHECK(sr_valid_hostname("magic-wand"));
    CHECK(sr_valid_hostname("Magic-Wand-2"));
    CHECK(sr_valid_hostname("w"));
    CHECK(sr_valid_hostname("abcdefghijklmnopqrstuvwxyz012345"));   // 32
    CHECK(!sr_valid_hostname("abcdefghijklmnopqrstuvwxyz0123456")); // 33
    CHECK(!sr_valid_hostname(""));
    CHECK(!sr_valid_hostname(NULL));
    CHECK(!sr_valid_hostname("-wand"));
    CHECK(!sr_valid_hostname("wand-"));
    CHECK(!sr_valid_hostname("magic wand"));
    CHECK(!sr_valid_hostname("magic_wand")); // Not valid in DNS names
    CHECK(!sr_valid_hostname("wand.local")); // A name, not a domain
}

static void test_basic_auth(void)
{
    printf("basic auth\n");
    // "wand:magicwand", "anyone:magicwand", "wand:magicwan", "wand:magicwandX", "nocolon"
    CHECK(sr_basic_auth_matches("Basic d2FuZDptYWdpY3dhbmQ=", "magicwand"));
    CHECK(sr_basic_auth_matches("Basic YW55b25lOm1hZ2ljd2FuZA==", "magicwand")); // Any user name
    CHECK(!sr_basic_auth_matches("Basic d2FuZDptYWdpY3dhbg==", "magicwand"));    // Prefix of the password
    CHECK(!sr_basic_auth_matches("Basic d2FuZDptYWdpY3dhbmRY", "magicwand"));    // Password plus extra
    CHECK(!sr_basic_auth_matches("Basic bm9jb2xvbg==", "magicwand"));            // No user:pass separator
    CHECK(!sr_basic_auth_matches("Bearer d2FuZDptYWdpY3dhbmQ=", "magicwand"));
    CHECK(!sr_basic_auth_matches("Basic not*base64", "magicwand"));
    CHECK(!sr_basic_auth_matches("Basic d2FuZDptYWdpY3dhbmQ", "magicwand"));     // Missing padding
    CHECK(!sr_basic_auth_matches("", "magicwand"));
    CHECK(!sr_basic_auth_matches(NULL, "magicwand"));
    CHECK(sr_basic_auth_matches("Basic d2FuZDpwYXNzOndpdGg6Y29sb25z", "pass:with:colons")); // Only the first ':' splits
}

static void test_int(void)
{
    printf("int\n");
    int32_t v = 0;
    CHECK(sr_parse_int("-72", -90, -50, &v) && v == -72);
    CHECK(!sr_parse_int("-91", -90, -50, &v));
    CHECK(!sr_parse_int("-49", -90, -50, &v));
    CHECK(sr_parse_int("65535", 1, 65535, &v) && v == 65535);
    CHECK(!sr_parse_int("65536", 1, 65535, &v));
    CHECK(!sr_parse_int("", 0, 10, &v));
    CHECK(!sr_parse_int("-", 0, 10, &v));
    CHECK(!sr_parse_int("5x", 0, 10, &v));
    CHECK(!sr_parse_int(" 5", 0, 10, &v));
    CHECK(!sr_parse_int("99999999999", 0, 10, &v));
}

int main(void)
{
    test_device_id();
    test_text();
    test_passwords();
    test_ipv4();
    test_static_set();
    test_host_and_uri();
    test_hostname();
    test_basic_auth();
    test_int();
    printf("%d checks, %d failures\n", s_checks, s_failures);
    return s_failures ? 1 : 0;
}
