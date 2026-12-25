#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// Wand LEDs: status states, notifications and spell effects
//
// In everyday use the wand stays dark until it has something to show: a spell
// effect (see spell_feedback.h), a fizzle, or a warning. The "status lights"
// (yellow = wait, green = ready, white = recording) are for data collection,
// capture builds and debugging; led_status_set_status_lights() turns them on.
// Success and error flashes differ in pattern as well as color (one long green
// flash, two quick red blinks) for people who can't tell red from green.
// =========================================================================
typedef enum
{
    WAND_LED_OFF = 0,       // Dark
    WAND_LED_WAKING,        // Status light: awake but not ready (settling after pickup, or after a
                            // spell that hit the time limit): dim steady yellow. Low battery: blinking
                            // yellow, shown even with the status lights off
    WAND_LED_ARMED,         // Status light: dim steady green, ready to cast
    WAND_LED_ACTIVE,        // Status light: steady bright white, recording a spell
    WAND_LED_SUCCESS,       // One bright green flash: a setup step or capture upload worked
    WAND_LED_ERROR,         // Two quick red blinks: a setup step, capture or upload didn't work;
                            // repeated before a low-battery shutdown
    WAND_LED_PROVISIONING,  // Slow blue breathing: SoftAP captive portal active (setup only)
    WAND_LED_CALIBRATING,   // Purple pulse: one-time BNO085 calibration active (setup only)
    WAND_LED_CALIBRATING_REST // Steady purple: calibration poses done, lay the wand flat
} WandLedState;

// Effects are drawn for four positions along the shaft, 0 = tip. Builds with
// fewer LEDs fold the lower positions onto their last LED (each channel at its
// brightest), so one-LED builds show the whole effect at the tip.
#define WAND_LED_POSITIONS 4

typedef struct
{
    uint8_t r, g, b;
} LedRgb;

// Draws one frame of an effect t_ms after it started. out[] starts dark.
typedef void (*LedEffectRenderFn)(uint32_t t_ms, LedRgb out[WAND_LED_POSITIONS]);

// Initializes the status LED backend selected in menuconfig ("Magic Wand Hardware"):
//   - CONFIG_WAND_LED_BACKEND_LP5813   : custom PCB, TI LP5813 on the OMGS3 I2C bus
//                                        (EN on CONFIG_WAND_LP5813_EN_GPIO), 1-4 RGB LEDs
//   - CONFIG_WAND_LED_BACKEND_OMGS3_ONBOARD : the OMGS3's own WS2812B (IO34 power,
//                                        IO35 data), powered only while lit
//   - CONFIG_WAND_LED_BACKEND_GPIO_PWM : plain LEDs on three GPIOs via LEDC PWM
//   - CONFIG_WAND_LED_BACKEND_NONE     : logical states only
// Releases deep-sleep GPIO holds, starts with the OMGS3 onboard WS2812B unpowered, and starts
// the LED task. Call after battery_fg_init() (the LP5813 shares its I2C bus).
void led_status_init(void);

// Disables automatic light-sleep pad isolation (gpio_sleep_sel_dis) on the
// OMGS3 onboard RGB pins and the LED backend's pins (LP5813 EN or the three PWM
// gates) so glow states stay steady and the LP5813 stays powered across Auto Light-Sleep.
void led_status_protect_from_light_sleep(void);

// Shows the status lights (WAKING / ARMED / ACTIVE) or keeps them dark (the
// default). The low-battery blink shows either way.
void led_status_set_status_lights(bool on);

// Sets the persistent background LED state.
void led_status_set(WandLedState state);

// Data collection: shows the "not ready" yellow in place of the ready green and
// the recording white, so the person waits until the participant app is
// listening. Only the light changes: the spell detector arms, records and
// captures as usual. Ends by itself after ms, so a lost server can't leave the
// wand yellow; 0 ends it now. No effect with the status lights off.
void led_status_hold_ready(uint32_t ms);

// True while led_status_hold_ready is in force (and the status lights are on).
bool led_status_ready_held(void);

// Shows a long-running mode owned by another module (WAND_LED_PROVISIONING while
// the setup portal is open, WAND_LED_CALIBRATING / _REST during IMU calibration) over the
// base state until it is cleared with WAND_LED_OFF. Flash notifications still
// show on top of it.
void led_status_set_overlay(WandLedState state);

// Low battery: the "not ready" yellow (WAND_LED_WAKING) blinks instead of
// glowing steadily, so the wand asks for a charge every time it wakes without
// a pattern of its own.
void led_status_set_low_battery(bool low);

// LED driver health for diagnostics: "ok", "fault" (LP5813 configured but not
// answering, so the LEDs are dark) or "none" (no LED hardware configured).
const char *led_status_hw_state(void);

// Temporarily overrides the LED with a transient notification pattern
// (WAND_LED_SUCCESS or WAND_LED_ERROR) for
// duration_ms, then automatically reverts to the persistent state.
void led_status_flash(WandLedState flash_state, uint32_t duration_ms);

// Plays an animation over everything else for duration_ms, replacing any effect
// still playing. render is called from the LED task about every 30 ms.
void led_status_play_effect(LedEffectRenderFn render, uint32_t duration_ms);

// True while an effect is playing.
bool led_status_effect_playing(void);

// Cuts LED output immediately (LP5813: chip_en = 0, then EN LOW = 0.1 uA shutdown;
// prototype: MOSFET gates LOW) and enables per-pin GPIO holds before ESP32-S3 deep sleep.
// Note: Caller must also invoke gpio_deep_sleep_hold_en() before deep sleep so
// non-RTC digital GPIOs (such as OMGS3 IO34/IO35) stay latched in deep sleep.
void led_status_power_off(void);

#ifdef __cplusplus
}
#endif
