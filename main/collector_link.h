#pragma once

// =========================================================================
// Data-collection server link (development builds, CONFIG_WAND_COLLECTOR)
//
// What: when the setup portal has a data-collection server URL (wss://host/wand)
// and token, the wand keeps one TLS WebSocket open to it while awake, sending
// the "Authorization: Bearer <token>" header. Over it:
//   wand -> server  text   {"type":"hello",...}   firmware, IMU, detector settings, status
//                   text   {"type":"status",...}  battery, calibration, Wi-Fi (every 10 s)
//                   text   {"format":2,...}       each capture (wifi_capture_task)
//                   text   {"type":"stream","on":true|false,"dropped":n}
//                   binary raw stream records (main/raw_stream.h), ~10 per message
//   server -> wand  text   {"cmd":"stream","seconds":n}   stream for n s (0 stops)
// The server renews the stream command every 10 s while a session runs, so a
// wand whose server went away stops streaming and can sleep again.
// Why: collect training data anywhere with internet, with no MQTT broker or
// local capture server (docs/data_collection.md, collector/).
// =========================================================================

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// True when this build has the link and a URL and token are set. Decided at
// boot; captures and the raw stream then go to the server instead of the
// local capture server.
bool collector_link_enabled(void);

// Starts the link (main.cpp, after wifi_mgr_init). Does nothing when not enabled.
void collector_link_start(void);

bool collector_link_connected(void);

// Sends one message; false if the link is down or the send timed out.
bool collector_link_send_text(const char *data, size_t len, int timeout_ms);
bool collector_link_send_bin(const void *data, size_t len, int timeout_ms);

#ifdef __cplusplus
}
#endif
