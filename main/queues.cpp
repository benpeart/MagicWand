#include "queues.h"
#include "esp_attr.h"
#include <string.h>

#define FUSION_POOL_SLOTS 2

QueueHandle_t g_fusion_queue = NULL;
QueueHandle_t g_gesture_queue = NULL;

static QueueHandle_t s_fusion_free_queue = NULL;
// In PSRAM (~52 KB): internal RAM is kept for Wi-Fi, TLS and task stacks.
EXT_RAM_BSS_ATTR static GestureWindow s_window_pool[FUSION_POOL_SLOTS];

void queues_init(void)
{
    memset(s_window_pool, 0, sizeof(s_window_pool));

    g_fusion_queue = xQueueCreate(FUSION_POOL_SLOTS, sizeof(GestureWindow *));
    s_fusion_free_queue = xQueueCreate(FUSION_POOL_SLOTS, sizeof(GestureWindow *));
    g_gesture_queue = xQueueCreate(8, sizeof(GestureEvent));

    configASSERT(g_fusion_queue != NULL);
    configASSERT(s_fusion_free_queue != NULL);
    configASSERT(g_gesture_queue != NULL);

    for (int i = 0; i < FUSION_POOL_SLOTS; i++)
    {
        GestureWindow *ptr = &s_window_pool[i];
        BaseType_t ok = xQueueSend(s_fusion_free_queue, &ptr, 0);
        configASSERT(ok == pdTRUE);
    }
}

GestureWindow *gesture_window_acquire(TickType_t timeout_ticks)
{
    GestureWindow *ptr = NULL;
    if (xQueueReceive(s_fusion_free_queue, &ptr, timeout_ticks) == pdTRUE)
    {
        return ptr;
    }
    return NULL;
}

void gesture_window_release(GestureWindow *win)
{
    if (!win)
        return;

    BaseType_t ok = xQueueSend(s_fusion_free_queue, &win, 0);
    configASSERT(ok == pdTRUE);
}
