#include "inference_task.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "queues.h"
#include "data_types.h"
#include "spell_feedback.h"
#include "wand_stats.h"
#include "model.h"

#include <string.h>
#include <math.h>
#include <stdint.h>
#include <inttypes.h>

#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/micro/schema/schema_generated.h"

// =========================================================================
// Task & Acceptance Threshold Configuration
// =========================================================================
static const char *TAG = "inference_task";
#define INFER_TASK_CORE      1
#define INFER_TASK_PRIORITY  3 // Below gesture_task (4) and BNO08x tasks (5, 6, 7)
#define INFER_TASK_STACK     (10 * 1024)

// Anti-false-positive gating (buttonless wand). A spell is cast only when:
//   - its softmax probability reaches >= 0.85, and
//   - it leads the runner-up by >= 0.30.
// Class 0 (GESTURE_NONE, "not a spell": positioning and handling) is never cast.
#define CONFIDENCE_THRESHOLD 0.85f
#define MARGIN_THRESHOLD     0.30f

// 36 KB tensor arena is ample for a [1, 64, 1, 4] INT8 Depthwise-Separable Conv2D
// (typical arena usage is ~12-20 KB) while saving 24 KB of DRAM over the old 60 KB arena.
static const int kTensorArenaSize = 36 * 1024;
alignas(16) static uint8_t tensor_arena[kTensorArenaSize];

static const tflite::Model *model = NULL;
static tflite::MicroInterpreter *interpreter = NULL;
static TfLiteTensor *input_tensor = NULL;

// =========================================================================
// TFLite Micro Initialization
// =========================================================================
static bool validate_input_shape(const TfLiteTensor *t)
{
    if (!t || !t->dims)
        return false;

    // Accept preferred 4D Conv2D shape [1, 64, 1, 4] (triggers ESP-NN SIMD kernels)
    if (t->dims->size == 4 &&
        t->dims->data[0] == 1 &&
        t->dims->data[1] == INFERENCE_WINDOW_SAMPLES &&
        t->dims->data[2] == 1 &&
        t->dims->data[3] == GESTURE_FEATURE_CHANNELS)
    {
        return true;
    }

    // Also accept 3D shape [1, 64, 4] if an alternative 1D architecture is exported
    if (t->dims->size == 3 &&
        t->dims->data[0] == 1 &&
        t->dims->data[1] == INFERENCE_WINDOW_SAMPLES &&
        t->dims->data[2] == GESTURE_FEATURE_CHANNELS)
    {
        return true;
    }

    return false;
}

static bool tflm_init(void)
{
    // Check the whole model before reading any of it: a placeholder or truncated
    // model points outside its own bytes, and reading it crashed the wand on
    // every boot (and so made any update roll back).
    flatbuffers::Verifier verifier(g_model, (size_t)g_model_len);
    if (!tflite::VerifyModelBuffer(verifier))
    {
        ESP_LOGE(TAG, "No valid gesture model in this firmware (%d bytes); spells are off", g_model_len);
        return false;
    }
    model = tflite::GetModel(g_model);
    if (model->version() != TFLITE_SCHEMA_VERSION)
    {
        ESP_LOGE(TAG, "Gesture model schema version %" PRIu32 ", expected %d", model->version(), TFLITE_SCHEMA_VERSION);
        return false;
    }

    // Op set covers Depthwise-Separable Conv2D + GlobalAveragePooling2D + Dense + INT8 quant
    static tflite::MicroMutableOpResolver<12> resolver;
    resolver.AddConv2D();
    resolver.AddDepthwiseConv2D();
    resolver.AddFullyConnected();
    resolver.AddReshape();
    resolver.AddMaxPool2D();
    resolver.AddAveragePool2D();
    resolver.AddMean();
    resolver.AddAdd();
    resolver.AddMul();
    resolver.AddSoftmax();
    resolver.AddQuantize();
    resolver.AddDequantize();

    static tflite::MicroInterpreter static_interpreter(
        model, resolver, tensor_arena, kTensorArenaSize);

    interpreter = &static_interpreter;

    if (interpreter->AllocateTensors() != kTfLiteOk)
    {
        ESP_LOGE(TAG, "AllocateTensors() failed (arena=%d bytes)", kTensorArenaSize);
        return false;
    }

    input_tensor = interpreter->input(0);
    if (!validate_input_shape(input_tensor))
    {
        ESP_LOGE(TAG, "Input tensor shape mismatch! Expected [1, %d, 1, %d] or [1, %d, %d]",
                 INFERENCE_WINDOW_SAMPLES, GESTURE_FEATURE_CHANNELS,
                 INFERENCE_WINDOW_SAMPLES, GESTURE_FEATURE_CHANNELS);
        return false;
    }

    if (input_tensor->type != kTfLiteFloat32 && input_tensor->type != kTfLiteInt8)
    {
        ESP_LOGE(TAG, "Unsupported input tensor type: %d (expected float32 or int8)",
                 input_tensor->type);
        return false;
    }

    ESP_LOGI(TAG, "TFLM ready: input [%d pts x %d ch], type=%s, arena_used=%u/%d bytes",
             INFERENCE_WINDOW_SAMPLES,
             GESTURE_FEATURE_CHANNELS,
             (input_tensor->type == kTfLiteInt8) ? "int8" : "float32",
             (unsigned)interpreter->arena_used_bytes(),
             kTensorArenaSize);
    return true;
}

// =========================================================================
// Quantization & Tensor Population
// =========================================================================
static inline int8_t quantize_f32_to_i8(float val, float inv_scale, int32_t zero_point)
{
    int32_t q = (int32_t)lrintf(val * inv_scale) + zero_point;
    if (q < -128) q = -128;
    if (q > 127)  q = 127;
    return (int8_t)q;
}

static bool populate_input_tensor(const GestureWindow *win)
{
    if (!input_tensor || !win)
        return false;

    if (input_tensor->type == kTfLiteFloat32)
    {
        float *dst = input_tensor->data.f;
        for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
        {
            const int base = i * GESTURE_FEATURE_CHANNELS;
            dst[base + 0] = win->samples[i].x_norm;
            dst[base + 1] = win->samples[i].z_norm;
            dst[base + 2] = win->samples[i].dx;
            dst[base + 3] = win->samples[i].dz;
        }
        return true;
    }
    else if (input_tensor->type == kTfLiteInt8)
    {
        const float scale = input_tensor->params.scale;
        if (scale <= 0.0f)
            return false;
        const float inv_scale = 1.0f / scale;
        const int32_t zp = input_tensor->params.zero_point;

        int8_t *dst = input_tensor->data.int8;
        for (int i = 0; i < INFERENCE_WINDOW_SAMPLES; i++)
        {
            const int base = i * GESTURE_FEATURE_CHANNELS;
            dst[base + 0] = quantize_f32_to_i8(win->samples[i].x_norm, inv_scale, zp);
            dst[base + 1] = quantize_f32_to_i8(win->samples[i].z_norm, inv_scale, zp);
            dst[base + 2] = quantize_f32_to_i8(win->samples[i].dx, inv_scale, zp);
            dst[base + 3] = quantize_f32_to_i8(win->samples[i].dz, inv_scale, zp);
        }
        return true;
    }

    return false;
}

// =========================================================================
// Output Decoding with Top-1 / Top-2 Margin Rejection
// =========================================================================
// Returns the spell to cast, or GESTURE_NONE. *out_raw_best is the most likely
// class even when it isn't confident enough to cast.
static GestureType decode_output(float *out_top1, float *out_margin, int *out_raw_best)
{
    TfLiteTensor *out = interpreter->output(0);
    if (!out || !out->dims || out->dims->size < 1)
    {
        *out_top1 = 0.0f;
        *out_margin = 0.0f;
        *out_raw_best = 0;
        return GESTURE_NONE;
    }

    int num_classes = out->dims->data[out->dims->size - 1];
    if (num_classes <= 1)
    {
        *out_top1 = 0.0f;
        *out_margin = 0.0f;
        *out_raw_best = 0;
        return GESTURE_NONE;
    }

    int best_idx = 0;
    float top1 = -INFINITY;
    float top2 = -INFINITY;

    for (int i = 0; i < num_classes; i++)
    {
        float v = 0.0f;
        if (out->type == kTfLiteFloat32)
        {
            v = out->data.f[i];
        }
        else if (out->type == kTfLiteInt8)
        {
            v = ((float)out->data.int8[i] - (float)out->params.zero_point) * out->params.scale;
        }

        if (v > top1)
        {
            top2 = top1;
            top1 = v;
            best_idx = i;
        }
        else if (v > top2)
        {
            top2 = v;
        }
    }

    float margin = (isfinite(top2)) ? (top1 - top2) : top1;
    *out_top1 = top1;
    *out_margin = margin;
    *out_raw_best = best_idx;

    if (best_idx <= (int)GESTURE_NONE || best_idx >= (int)GESTURE_COUNT)
        return GESTURE_NONE;

    if (top1 < CONFIDENCE_THRESHOLD || margin < MARGIN_THRESHOLD)
        return GESTURE_NONE;

    return (GestureType)best_idx;
}

// =========================================================================
// Main Inference Task
// =========================================================================
static void inference_task(void *arg)
{
    ESP_LOGI(TAG, "Entering inference_task");

    if (!tflm_init())
    {
        ESP_LOGE(TAG, "TFLM initialization failed; inference_task stopping");
        vTaskDelete(NULL);
        return;
    }

    GestureWindow *win = NULL;
    for (;;)
    {
        if (xQueueReceive(g_fusion_queue, &win, portMAX_DELAY) != pdTRUE || win == NULL)
            continue;

        if (win->status != CAPTURE_OK)
        {
            gesture_window_release(win); // Rejected: only the capture server wants these
            continue;
        }

        int64_t t_start = esp_timer_get_time();
        bool populated = populate_input_tensor(win);
        int64_t capture_ts = win->timestamp_us;

        // Release ping-pong slot back to gesture_task immediately after copying into tensor
        gesture_window_release(win);
        win = NULL;

        if (!populated)
        {
            ESP_LOGW(TAG, "Failed to populate input tensor");
            continue;
        }

        if (interpreter->Invoke() != kTfLiteOk)
        {
            ESP_LOGW(TAG, "TFLM Invoke() failed");
            continue;
        }

        int64_t infer_us = esp_timer_get_time() - t_start;
        float top1 = 0.0f;
        float margin = 0.0f;
        int raw_best = 0;
        GestureType g = decode_output(&top1, &margin, &raw_best);

        if (g != GESTURE_NONE)
        {
            spell_feedback_spell(g); // The effect plays at once; Home Assistant follows
            GestureEvent ev = {};
            ev.timestamp_us = capture_ts;
            ev.gesture = g;
            ev.confidence = top1;
            ev.margin = margin;

            if (xQueueSend(g_gesture_queue, &ev, pdMS_TO_TICKS(50)) == pdTRUE)
            {
                ESP_LOGI(TAG, "Spell recognized: %s (conf=%.3f, margin=%.3f, infer=%.2f ms)",
                         gesture_type_to_string(g), top1, margin, infer_us / 1000.0f);
            }
            else
            {
                ESP_LOGW(TAG, "g_gesture_queue full; dropped '%s'", gesture_type_to_string(g));
            }
        }
        else
        {
            ESP_LOGI(TAG, "Rejected (raw_class=%s, conf=%.3f, margin=%.3f, infer=%.2f ms)",
                     gesture_type_to_string((GestureType)raw_best), top1, margin, infer_us / 1000.0f);
            // Most likely a spell, but not surely: a cast the wand couldn't read, so it
            // fizzles. Most likely "not a spell": the user was only moving the wand.
            if (raw_best > (int)GESTURE_NONE)
                spell_feedback_fizzle();
            wand_stats_spell_rejected(); // Rising rejections suggest retraining or recalibrating
        }
    }
}

void inference_task_start(void)
{
    xTaskCreatePinnedToCore(
        inference_task,
        TAG,
        INFER_TASK_STACK,
        NULL,
        INFER_TASK_PRIORITY,
        NULL,
        INFER_TASK_CORE);
}
