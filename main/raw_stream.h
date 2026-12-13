#pragma once

// =========================================================================
// Raw IMU stream (development builds, CONFIG_WAND_RAW_STREAM)
//
// What: while the data-collection server holds a session open (its "stream"
// command, a lease it keeps renewing; collector_link.h), the wand sends it
// every IMU reading (100 Hz) with the spell detector's state and smoothed
// motion energy at that reading. The wand does not deep-sleep while it
// streams. The server records it with the session, and
// tools/tune_detection.py replays it to tune the spell detector.
// Why: spell captures only hold motions that already triggered; tuning the
// detector needs everything, including what should not have triggered.
//
// Wire format: binary WebSocket messages of little-endian records of
// RAW_STREAM_RECORD_SIZE bytes (the settings travel in the link's hello):
//   int64 t_us (IMU sample time), int64 now_us (when gesture_task handled it),
//   float ax ay az gx gy gz qw qx qy qz energy (smoothed),
//   uint8 accuracy stability seq state (GestureState: 0 settling, 1 idle/armed,
//   2 active, 3 completing, 4 cooldown)
// =========================================================================

#include <stdbool.h>
#include <stdint.h>

#include "data_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RAW_STREAM_RECORD_SIZE 64

// ha_task: starts (or extends) streaming for seconds; 0 stops it.
void raw_stream_request(uint32_t seconds);

// gesture_task: true while streaming (deep sleep waits).
bool raw_stream_active(void);

// gesture_task, once per reading after the detector has run. Never blocks;
// readings are dropped if the network falls behind.
void raw_stream_push(const RawImuSample *s, uint8_t state, float smoothed_energy, int64_t now_us);

#ifdef __cplusplus
}
#endif
