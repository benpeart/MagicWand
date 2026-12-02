#define LOG_LOCAL_LEVEL ESP_LOG_WARN
#include "serial_capture_task.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "queues.h"
#include "data_types.h"
#include "esp_log.h"
#include <stdio.h>
#include <inttypes.h>

/*
    To run the serial data capture task, call serial_capture_task_start() from main(),
    then build and flash the project as usual:

    idf.py monitor | tee gesture_64x4.csv
*/

// -----------------------------
// Task Configuration
// -----------------------------
static const char *TAG = "serial_capture_task";
#define CAPTURE_TASK_CORE     0
#define CAPTURE_TASK_PRIORITY 4
#define CAPTURE_TASK_STACK    (4 * 1024)

static void serial_capture_task(void *arg)
{
    GestureWindow *win = NULL;

    ESP_LOGI(TAG, "Entering serial_capture_task (64x4 normalized 2D trajectory format)");

    for (;;)
    {
        if (xQueueReceive(g_fusion_queue, &win, portMAX_DELAY) == pdTRUE && win != NULL)
        {
            printf("# duration_ms=%" PRIu32 ",total_arc_rad=%.4f,rms_scale_rad=%.4f\n",
                   win->duration_ms, win->total_arc_rad, win->rms_scale_rad);
            printf("idx,x_norm,z_norm,dx,dz\n");

            for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
            {
                const GestureSample &g = win->samples[i];
                printf("%d,%.5f,%.5f,%.5f,%.5f\n", i, g.x_norm, g.z_norm, g.dx, g.dz);
            }

            gesture_window_release(win);
            win = NULL;
        }
    }
}

void serial_capture_task_start(void)
{
    xTaskCreatePinnedToCore(
        serial_capture_task,
        TAG,
        CAPTURE_TASK_STACK,
        NULL,
        CAPTURE_TASK_PRIORITY,
        NULL,
        CAPTURE_TASK_CORE);
}
