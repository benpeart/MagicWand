#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    WAND_LED_OFF = 0,       // Deep sleep / dark
    WAND_LED_WAKING,        // Soft warm fade-in while settling after pickup
    WAND_LED_ARMED,         // Dim steady glow: wand is ready to cast
    WAND_LED_ACTIVE,        // Brightening pulse: actively capturing motion
    WAND_LED_SPELL_OK,      // Crisp cyan/white flash: spell recognized & dispatched
    WAND_LED_SPELL_REJECT,  // Double dim amber blink: unknown/rejected gesture
    WAND_LED_PROVISIONING,  // Slow blue breathing: SoftAP captive portal active
    WAND_LED_CALIBRATING,   // Magenta pulse: one-time BNO085 calibration active
    WAND_LED_LOW_BATTERY    // Brief red double-flash on wake
} WandLedState;

// Initializes LED hardware (LEDC PWM RGB by default), releases any deep-sleep
// GPIO holds on LED pins, gates OMGS3 onboard RGB off, and starts the LED task.
void led_status_init(void);

// Disables automatic light-sleep pad isolation (gpio_sleep_sel_dis) on the
// OMGS3 onboard RGB pins and any wired external tip LED / power-gate pins so
// active glow states and power-off gating stay steady across Auto Light-Sleep.
void led_status_protect_from_light_sleep(void);

// Sets the persistent background LED state.
void led_status_set(WandLedState state);

// Temporarily overrides the LED with a transient notification pattern (e.g.
// WAND_LED_SPELL_OK, WAND_LED_SPELL_REJECT, WAND_LED_LOW_BATTERY) for
// duration_ms, then automatically reverts to the persistent state.
void led_status_flash(WandLedState flash_state, uint32_t duration_ms);

// Cuts LED output immediately, disables switchable LED power rails, and enables
// per-pin GPIO holds before entering ESP32-S3 deep sleep.
// Note: Caller must also invoke gpio_deep_sleep_hold_en() before deep sleep so
// non-RTC digital GPIOs (such as OMGS3 IO34/IO35) stay latched in deep sleep.
void led_status_power_off(void);

#ifdef __cplusplus
}
#endif
