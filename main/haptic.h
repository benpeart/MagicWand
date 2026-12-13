#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// Vibration motor (coin ERM on a low-side N-MOSFET, CONFIG_WAND_HAPTIC_GPIO)
//
// Hardware: VBAT -> motor -> MOSFET drain; source -> GND; flyback diode across
// the motor (cathode to VBAT); 100 R series gate resistor + 100 k gate
// pull-down. The gate is driven with PWM, so a pattern can be strong or soft.
// See docs/hardware_design.md, "Haptics" (and why the custom PCB is planned
// with a TI DRV2605L driver and an LRA instead).
// All functions are no-ops when CONFIG_WAND_HAPTIC_GPIO is -1.
// =========================================================================

// One step of a pattern: the motor's strength (0 = off, 255 = full) for ms.
typedef struct
{
    uint8_t level;
    uint16_t ms;
} HapticStep;

// Releases any deep-sleep hold and starts the PWM with the motor off.
void haptic_init(void);

// Keeps the gate pin driven across Auto Light-Sleep so a pattern isn't cut
// short or left floating when the CPU naps (call before esp_pm_configure).
void haptic_protect_from_light_sleep(void);

// Plays a pattern without blocking; it replaces anything still playing. The
// steps must stay valid until it ends (use static const arrays). A coin motor
// takes tens of milliseconds to spin up, so a step that starts the motor
// below full strength begins with a short full-strength kick.
void haptic_play(const HapticStep *steps, size_t count);

// A single full-strength buzz of duration_ms (0 = CONFIG_WAND_HAPTIC_PULSE_MS).
void haptic_pulse(uint32_t duration_ms);

// Milliseconds a pattern takes to play (its steps added up).
uint32_t haptic_pattern_ms(const HapticStep *steps, size_t count);

// Stops the motor and latches it off for deep sleep so it can't run (and drain
// the battery) while the wand sleeps.
void haptic_power_off(void);

#ifdef __cplusplus
}
#endif
