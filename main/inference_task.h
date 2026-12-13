#pragma once

// =========================================================================
// Spell recognition (the last stage of the pipeline)
//
// Takes each normalized capture from gesture_task (g_fusion_queue: 64
// arc-length samples x 4 channels, see gesture_normalize.h), runs the
// TensorFlow Lite Micro model, and decides:
//   * a spell (confident, and well ahead of the runner-up): plays its effect
//     and sends a GestureEvent to ha_task (g_gesture_queue);
//   * probably a spell, but not confident: the cast fizzles;
//   * "not a spell" (class 0): nothing; the user was moving the wand.
// This task alone owns the interpreter, so inference never races, and runs
// below gesture_task so sampling stays real time.
// See docs/spell_detection_design.md.
// =========================================================================
void inference_task_start(void);
