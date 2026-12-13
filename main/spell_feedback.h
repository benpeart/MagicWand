#pragma once

#include <stdbool.h>
#include "data_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// What the user sees and feels after a cast (LEDs + haptic motor)
//
// Like a wand in the films, a cast has one of three outcomes:
//   * effect  - a recognized spell: a short "spell leaving the wand" animation
//               and vibration of its own. The spell acts on the house (Home
//               Assistant), not on the wand, so the effect is brief.
//   * fizzle  - a deliberate cast the wand couldn't read: dim sputtering sparks
//               at the tip and a weak buzz, so the user knows to try again.
//   * nothing - anything that wasn't a cast (moving into position, handling,
//               the "not a spell" class, too short or too small).
// Separately, "couldn't reach the house" (Home Assistant offline or the send
// failed) has its own signal, after the spell's effect, so it isn't mistaken
// for a fizzle.
//
// The status lights (yellow = wait, green = ready, white = recording) and the
// capture flashes are for data collection and debugging only; in everyday use
// the wand stays dark between spells. See docs/spell_detection_design.md.
// =========================================================================

// status_lights: show the status lights and capture flashes (capture builds,
// CONFIG_WAND_STATUS_LIGHTS). Call after led_status_init() and haptic_init().
void spell_feedback_init(bool status_lights);

// A recognized spell: plays its effect.
void spell_feedback_spell(GestureType spell);

// A deliberate cast that wasn't recognized (CONFIG_WAND_FIZZLE; else nothing).
void spell_feedback_fizzle(void);

// A capture rejected before classification (too short, too small, no buffer):
// two red blinks with the status lights on, otherwise nothing.
void spell_feedback_capture_rejected(void);

// Capture builds: a capture reached the PC (ok) or didn't / was cut off.
void spell_feedback_capture_delivered(bool ok);

// The spell couldn't be sent to Home Assistant. Plays after any effect still showing.
void spell_feedback_unreachable(void);

// True while an effect or vibration is playing: the motor shakes the IMU and
// the user is watching the effect, so the detector doesn't arm until it ends.
bool spell_feedback_blocks_motion(void);

#ifdef __cplusplus
}
#endif
