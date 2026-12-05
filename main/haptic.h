#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// Optional Coin Vibration Motor (low-side N-MOSFET on CONFIG_WAND_HAPTIC_GPIO)
//
// Hardware: VBAT -> motor -> MOSFET drain; source -> GND; flyback diode across
// the motor (cathode to VBAT); 100 R series gate resistor + 100 k gate
// pull-down. GPIO HIGH = motor on. See docs/hardware_design.md Sections 2.3
// (prototype) and 4.7 (custom PCB).
// All functions are no-ops when CONFIG_WAND_HAPTIC_GPIO is -1.
// =========================================================================

// Releases any deep-sleep hold and configures the gate GPIO as a LOW output.
void haptic_init(void);

// Keeps the gate GPIO driven across Auto Light-Sleep so a pulse isn't cut short
// or left floating when the CPU naps (call before esp_pm_configure).
void haptic_protect_from_light_sleep(void);

// Starts a non-blocking pulse of duration_ms (0 = CONFIG_WAND_HAPTIC_PULSE_MS).
void haptic_pulse(uint32_t duration_ms);

// Stops the motor and latches it off for deep sleep so it can't run (and drain
// the battery) while the wand sleeps.
void haptic_power_off(void);

#ifdef __cplusplus
}
#endif
