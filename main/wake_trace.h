#pragma once

// =========================================================================
// Wake trace (development builds, CONFIG_WAND_SLEEP_TEST)
//
// What: after a wake by motion (a pickup), keeps every IMU reading of the
// first WAKE_TRACE_MS (gyro, linear acceleration, orientation, stability
// class, detector state) and sends them once to wand/<id>/wake_trace
// (retained). tools/wake_trace.py decodes them.
// Why: after a deep sleep the BNO085 keeps saying ON_TABLE for about 2 s while
// the wand is already in hand, and the boot profile's timings can't show what
// its readings do meanwhile. The wand doesn't stream readings then (the raw
// stream needs a collector session, which keeps it awake).
//
// Payload: {"cycle":N,"rate_hz":100,"fmt":"<H3h3h4hBB","n":rows,"data":"<base64>"}
// Each row, little-endian: uint16 t_ms (sample time, ms since the chip
// started, the boot profile's time base), int16 gx gy gz (mrad/s), int16 ax
// ay az (mm/s^2, linear acceleration), int16 qw qx qy qz (x 30000), uint8
// stability (0 unknown, 1 on table, 2 stationary, 3 stable, 4 motion), uint8
// detector state (0 settling, 1 armed, 2 active, 3 completing, 4 cooldown).
// =========================================================================

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "data_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WAKE_TRACE_MS 5000

// gesture_task, at start: records only if this boot is a wake by motion.
void wake_trace_begin(void);

// gesture_task, once per reading. Returns true on the reading that completes
// the trace (then tell ha_task to send it).
bool wake_trace_add(const RawImuSample *s, uint8_t state);

// ha_task: once, when the trace is complete, writes the JSON payload into buf
// and returns true.
bool wake_trace_take_report(char *buf, size_t len);

#ifdef __cplusplus
}
#endif
