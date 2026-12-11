#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Everyday states follow traffic-light colors so they're easy to remember:
// yellow = wait, green = ready / it worked, red = it didn't work, plus white
// while recording. Success and error also differ in pattern (one long flash,
// two quick blinks), for people who can't tell red from green.
typedef enum
{
    WAND_LED_OFF = 0,       // Deep sleep / lying on a table: dark
    WAND_LED_WAKING,        // Awake but not ready (settling after pickup, or after a spell that hit the
                            // time limit): dim steady yellow; blinking yellow when the battery is low
    WAND_LED_ARMED,         // Dim steady green: ready to cast
    WAND_LED_ACTIVE,        // Steady bright white: recording a spell
    WAND_LED_SUCCESS,       // One bright green flash: the spell worked (sent / recognized and dispatched)
    WAND_LED_ERROR,         // Two quick red blinks: it didn't work (too short, too small, cut off,
                            // unrecognized, couldn't be sent); repeated before a low-battery shutdown
    WAND_LED_PROVISIONING,  // Slow blue breathing: SoftAP captive portal active (setup only)
    WAND_LED_CALIBRATING,   // Purple pulse: one-time BNO085 calibration active (setup only)
    WAND_LED_CALIBRATING_REST // Steady purple: calibration poses done, lay the wand flat
} WandLedState;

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

// Sets the persistent background LED state.
void led_status_set(WandLedState state);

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

// Cuts LED output immediately (LP5813: chip_en = 0, then EN LOW = 0.1 uA shutdown;
// prototype: MOSFET gates LOW) and enables per-pin GPIO holds before ESP32-S3 deep sleep.
// Note: Caller must also invoke gpio_deep_sleep_hold_en() before deep sleep so
// non-RTC digital GPIOs (such as OMGS3 IO34/IO35) stay latched in deep sleep.
void led_status_power_off(void);

#ifdef __cplusplus
}
#endif
