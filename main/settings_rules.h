#pragma once

// =========================================================================
// Validation rules for the wand's user settings (setup portal form)
//
// What: decides whether a value typed into the setup page is acceptable for
// each kind of setting (device ID, WPA2 password, MQTT URI, IPv4, ranges).
// Why separate: a bad value saved on the wand itself (no build environment to
// fix it) could leave it unreachable, so every value is checked before it is
// stored, and again when loaded. Pure C, no ESP-IDF, so the rules are unit-tested
// on a PC (test/test_settings_rules_host.c). wand_settings.cpp applies them.
// =========================================================================

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Device ID: 1-32 of [a-z0-9_-]. It becomes part of MQTT topics, the MQTT
// client ID and Home Assistant unique IDs, so no '/', '+', '#', spaces or capitals.
bool sr_valid_device_id(const char *s);

// Text shown to people or sent in JSON (device name, MQTT user, SSID):
// 1..max_len printable ASCII, no '"' or '\'. allow_empty permits "".
bool sr_valid_text(const char *s, size_t max_len, bool allow_empty);

// WPA2 passphrase: 8-63 printable ASCII characters.
bool sr_valid_wpa2_pass(const char *s);

// Wi-Fi network password: empty (open network) or a WPA2 passphrase.
bool sr_valid_wifi_pass(const char *s);

// Dotted-quad IPv4, each part 0-255, no leading '+'/'-', no extra characters.
bool sr_parse_ipv4(const char *s, uint32_t *out_host_order);
bool sr_valid_ipv4(const char *s);

// Netmask: a valid IPv4 whose bits are contiguous ones (255.255.255.0, not 255.0.255.0).
bool sr_valid_netmask(const char *s);

// Host name or IPv4 for the capture server: 1-63 of [A-Za-z0-9.-].
bool sr_valid_host(const char *s);

// Network hostname the wand reports to the router (DHCP) and shows in its
// client list: 1-32 of letters, digits and '-', not starting or ending with
// '-' (a valid DNS label, so every router and DNS server accepts it).
bool sr_valid_hostname(const char *s);

// MQTT broker URI: mqtt://, mqtts://, ws:// or wss:// followed by a host,
// optional :port (1-65535) and optional path. Max 127 characters.
bool sr_valid_mqtt_uri(const char *s);

// Data-collection server URL (docs/data_collection.md): "" (off), or wss:// (or
// ws:// on a local network) followed by a host, optional :port and optional
// path. Max 127 characters.
bool sr_valid_collector_url(const char *s);

// The wand's token for the data-collection server: "" or 24-80 characters of
// letters, digits and - _ . ~ + / = (what token generators produce).
bool sr_valid_collector_token(const char *s);

// Checks an HTTP "Authorization: Basic ..." header value against password
// (any user name). Guards the wand's web pages and firmware upload on the home
// network. The comparison takes the same time however much of a guess is
// right, so timing doesn't leak the password.
bool sr_basic_auth_matches(const char *header, const char *password);

// Decimal integer within [min, max], optional leading '-', nothing else.
bool sr_parse_int(const char *s, int32_t min, int32_t max, int32_t *out);

// Static IPv4 settings are all-or-nothing: either ip, gateway and netmask are
// all empty (DHCP), or all valid, with the gateway inside the subnet. dns may
// be empty (gateway is used) or a valid IPv4.
bool sr_valid_static_ip_set(const char *ip, const char *gw, const char *nm, const char *dns);

#ifdef __cplusplus
}
#endif
