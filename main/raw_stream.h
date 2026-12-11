#pragma once

// =========================================================================
// Raw IMU stream (development builds, CONFIG_WAND_RAW_STREAM)
//
// What: the MQTT command "raw_stream <seconds>" (0 stops) sends every IMU
// reading (100 Hz) to the capture server's address and port over TCP (one
// long connection, told apart from spell captures by its first line), with the spell
// detector's state and smoothed motion energy at that reading. With a
// data-collection server set (collector_link.h) the readings go there instead,
// started by the server's "stream" command. The wand does not deep-sleep
// while it streams. tools/coach_detection.py runs coached
// sessions over it (pick up, hold still, cast, put down) and
// tools/tune_detection.py replays them to tune the spell detector.
// Why: spell captures only hold motions that already triggered; tuning the
// detector needs everything, including what should not have triggered.
//
// Wire format: one JSON line (format, record size, settings), then binary
// little-endian records of RAW_STREAM_RECORD_SIZE bytes:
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
