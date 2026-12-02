#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "data_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// Depth-2 queue carrying (GestureWindow *) pointers from gesture_task to
// inference_task or wifi_capture_task. Consumers MUST call gesture_window_release()
// when finished processing a window.
extern QueueHandle_t g_fusion_queue;

// Queue carrying recognized GestureEvent structs from inference_task to ha_task.
extern QueueHandle_t g_gesture_queue;

void queues_init(void);

// Acquire an empty GestureWindow slot from the static ping-pong pool.
// Returns NULL if all slots are currently in flight and timeout expires.
GestureWindow *gesture_window_acquire(TickType_t timeout_ticks);

// Return a GestureWindow slot back to the free pool after consumption.
void gesture_window_release(GestureWindow *win);

#ifdef __cplusplus
}
#endif
