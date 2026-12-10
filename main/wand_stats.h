#pragma once

// =========================================================================
// Wand lifetime statistics
//
// What: small counters and the last IMU calibration result, kept in NVS so they
// survive deep sleep, resets, firmware updates and battery swaps.
// Why: once the wand is finished it spends most of its time lying in a drawer; these
// numbers (published as Home Assistant diagnostics) are how you tell whether it
// is crashing, how often it is used, how well spells are recognized, and whether
// the IMU ever got calibrated, without attaching a serial cable.
// =========================================================================

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    WAND_CAL_NEVER = 0,     // No guided calibration has completed on this wand
    WAND_CAL_OK,
    WAND_CAL_FAILED_TIMEOUT,
    WAND_CAL_FAILED_ACCURACY,
    WAND_CAL_FAILED_SAVE,   // Procedure succeeded but the BNO refused to store it
    WAND_CAL_RUNNING,       // In progress (not persisted)
} wand_cal_result_t;

typedef struct
{
    uint32_t boots;           // Power-ups and resets (not deep-sleep wakes)
    uint32_t wakes;           // Wakes from deep sleep (pickups off the table)
    uint32_t spells_cast;     // Recognized and delivered to Home Assistant
    uint32_t spells_rejected; // Motions the normalizer or classifier turned down
    uint8_t cal_result;       // wand_cal_result_t of the most recent calibration
    uint8_t cal_accuracy;     // BNO08x accuracy (0-3) at the end of it
    uint8_t cal_ok_ever;      // A calibration has succeeded at least once
    uint8_t reserved;
} wand_stats_t;

// Initializes NVS (erasing it only if the partition layout is unusable), loads
// the counters and counts this boot or deep-sleep wake. Call first in app_main.
void wand_stats_init(void);

// Saves counters not yet written to NVS (a deep-sleep wake is counted in RAM
// only, to keep flash writes off the wake path). Call before deep sleep.
void wand_stats_flush(void);

void wand_stats_spell_cast(void);
void wand_stats_spell_rejected(void);
void wand_stats_set_calibration(wand_cal_result_t result, uint8_t accuracy);

// Copy of the current counters (thread-safe).
void wand_stats_get(wand_stats_t *out);

const char *wand_stats_cal_result_str(uint8_t result);

// Why the chip last reset ("power_on", "deep_sleep", "brownout", "panic", ...).
const char *wand_stats_reset_reason_str(void);

#ifdef __cplusplus
}
#endif
