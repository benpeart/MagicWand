// =========================================================================
// Spell feedback: effects, fizzle and warnings (see spell_feedback.h)
//
// Each effect is a light animation (a render function the LED task calls every
// frame, drawn over four shaft positions, 0 = tip) plus a vibration pattern.
// Effects travel from the hand toward the tip and end there: the spell leaves
// the wand. Vibration is kept short and strong rather than long, because a
// coin motor can't be braked and the detector waits for it to stop.
// =========================================================================
#include "spell_feedback.h"

#include "led_status.h"
#include "haptic.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"
#include <math.h>

static const char *TAG = "spell_feedback";

static bool s_status_lights = false;
static int64_t s_busy_until_us = 0; // End of the effect or vibration playing
static portMUX_TYPE s_busy_lock = portMUX_INITIALIZER_UNLOCKED; // 64-bit, set and read by several tasks
static esp_timer_handle_t s_unreachable_timer = NULL;

// =========================================================================
// Drawing helpers
// =========================================================================
static float clamp01(float v)
{
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

// A color at brightness k (0..1).
static LedRgb scaled(uint8_t r, uint8_t g, uint8_t b, float k)
{
    k = clamp01(k);
    return {(uint8_t)(r * k), (uint8_t)(g * k), (uint8_t)(b * k)};
}

// Brightness at position p of a soft blob centered at c, half-width w (positions).
static float blob(int p, float c, float w)
{
    const float d = fabsf((float)p - c) / w;
    return d >= 1.0f ? 0.0f : 1.0f - d;
}

// Center of a blob that travels from the hand (position 3) to the tip (0) over rise_ms.
static float rising(uint32_t t_ms, uint32_t rise_ms)
{
    return 3.0f - 3.0f * clamp01((float)t_ms / (float)rise_ms);
}

// Repeatable 0..1 noise for sparkles.
static float noise(uint32_t a, uint32_t b)
{
    uint32_t h = a * 2654435761u ^ (b + 0x9E3779B9u) * 2246822519u;
    h ^= h >> 15;
    h *= 2246822519u;
    h ^= h >> 13;
    return (float)(h & 0xFFFF) / 65535.0f;
}

// =========================================================================
// Effects
// =========================================================================
// Expecto Patronum: silver light gathers up the shaft, swells at the tip, fades.
static void draw_patronum(uint32_t t, LedRgb out[WAND_LED_POSITIONS])
{
    const float c = rising(t, 600);
    const float swell = t < 600 ? 0.4f : (t < 1000 ? 0.4f + 0.6f * (t - 600) / 400.0f : 1.0f - (t - 1000) / 800.0f);
    for (int p = 0; p < WAND_LED_POSITIONS; p++)
    {
        const float k = t < 600 ? blob(p, c, 1.5f) * 0.6f : swell * (1.0f - 0.2f * p);
        out[p] = scaled(190, 210, 255, k);
    }
}
static const HapticStep PATRONUM_BUZZ[] = {{70, 300}, {130, 300}, {200, 300}, {255, 250}};

// Avada Kedavra: one hard green flash down the whole shaft, fading from the hand first.
static void draw_avada(uint32_t t, LedRgb out[WAND_LED_POSITIONS])
{
    for (int p = 0; p < WAND_LED_POSITIONS; p++)
    {
        const float k = t < 80 ? 1.0f : 1.0f - (float)(t - 80) / (520.0f - 100.0f * p);
        out[p] = scaled(40, 255, 60, k);
    }
}
static const HapticStep AVADA_BUZZ[] = {{255, 130}};

// Arresto Momentum: blue pulses from the tip that come further and further apart.
static void draw_arresto(uint32_t t, LedRgb out[WAND_LED_POSITIONS])
{
    static const uint32_t starts[] = {0, 250, 600, 1100};
    float k = 0.0f;
    for (uint32_t s : starts)
        if (t >= s && t < s + 200)
            k = 1.0f - (float)(t - s) / 200.0f;
    for (int p = 0; p < WAND_LED_POSITIONS; p++)
        out[p] = scaled(40, 110, 255, k * (1.0f - 0.25f * p));
}
static const HapticStep ARRESTO_BUZZ[] = {{255, 80}, {0, 170}, {200, 80}, {0, 270}, {150, 80}, {0, 420}, {110, 80}};

// Alohomora: a gold glow climbs to the tip, then two clicks as the lock opens.
static void draw_alohomora(uint32_t t, LedRgb out[WAND_LED_POSITIONS])
{
    const float c = rising(t, 450);
    for (int p = 0; p < WAND_LED_POSITIONS; p++)
    {
        const float k = t < 450 ? blob(p, c, 1.2f) : (p == 0 ? 1.0f - (float)(t - 450) / 450.0f : 0.0f);
        out[p] = scaled(255, 170, 30, k);
    }
}
static const HapticStep ALOHOMORA_BUZZ[] = {{0, 450}, {255, 25}, {0, 110}, {255, 25}};

// Petrificus Totalus: icy light snaps on along the whole shaft, holds rigid, cuts off.
static void draw_petrificus(uint32_t t, LedRgb out[WAND_LED_POSITIONS])
{
    for (int p = 0; p < WAND_LED_POSITIONS; p++)
        out[p] = t < 700 ? scaled(150, 230, 255, 0.9f) : scaled(0, 0, 0, 0);
}
static const HapticStep PETRIFICUS_BUZZ[] = {{255, 150}};

// Specialis Revelio: violet and gold sparkles climb the shaft and settle into a gold tip.
static void draw_revelio(uint32_t t, LedRgb out[WAND_LED_POSITIONS])
{
    const float c = rising(t, 700);
    const uint32_t frame = t / 60;
    for (int p = 0; p < WAND_LED_POSITIONS; p++)
    {
        if (t < 700)
        {
            const float k = blob(p, c, 2.0f) * (noise(frame, p) > 0.45f ? 1.0f : 0.15f);
            out[p] = noise(frame + 7, p) > 0.5f ? scaled(170, 60, 255, k) : scaled(255, 190, 60, k);
        }
        else if (p == 0)
        {
            out[p] = scaled(255, 190, 60, 1.0f - (float)(t - 700) / 600.0f);
        }
    }
}
static const HapticStep REVELIO_BUZZ[] = {{0, 650}, {120, 30}, {0, 150}, {120, 30}};

// Fizzle: a few dim orange sparks sputter at the tip and die.
static void draw_fizzle(uint32_t t, LedRgb out[WAND_LED_POSITIONS])
{
    const uint32_t frame = t / 50;
    const float fade = 1.0f - (float)t / 700.0f;
    out[0] = scaled(255, 80, 0, (noise(frame, 1) > 0.4f ? 0.45f : 0.05f) * fade);
    out[1] = scaled(255, 80, 0, (noise(frame, 2) > 0.8f ? 0.2f : 0.0f) * fade);
}
static const HapticStep FIZZLE_BUZZ[] = {{90, 40}, {0, 60}, {70, 30}, {0, 80}, {60, 30}};

// Couldn't reach the house: two slow blue blinks at the tip, no vibration.
static void draw_unreachable(uint32_t t, LedRgb out[WAND_LED_POSITIONS])
{
    const bool on = t < 350 || (t >= 650 && t < 1000);
    out[0] = scaled(0, 60, 200, on ? 0.8f : 0.0f);
}

struct Effect
{
    LedEffectRenderFn draw;
    uint32_t ms;
    const HapticStep *buzz;
    size_t buzz_steps;
};

#define EFFECT(draw, ms, buzz) {draw, ms, buzz, sizeof(buzz) / sizeof(buzz[0])}

static bool effect_for(GestureType spell, Effect *e)
{
    switch (spell)
    {
    case GESTURE_EXPECTO_PATRONUM:
        *e = EFFECT(draw_patronum, 1800, PATRONUM_BUZZ);
        return true;
    case GESTURE_AVADA_KEDAVRA:
        *e = EFFECT(draw_avada, 600, AVADA_BUZZ);
        return true;
    case GESTURE_ARRESTO_MOMENTUM:
        *e = EFFECT(draw_arresto, 1350, ARRESTO_BUZZ);
        return true;
    case GESTURE_ALOHOMORA:
        *e = EFFECT(draw_alohomora, 900, ALOHOMORA_BUZZ);
        return true;
    case GESTURE_PETRIFICUS_TOTALUS:
        *e = EFFECT(draw_petrificus, 750, PETRIFICUS_BUZZ);
        return true;
    case GESTURE_SPECIALIS_REVELIO:
        *e = EFFECT(draw_revelio, 1300, REVELIO_BUZZ);
        return true;
    default:
        return false;
    }
}

// =========================================================================
// Playback
// =========================================================================
static void play(LedEffectRenderFn draw, uint32_t ms, const HapticStep *buzz, size_t buzz_steps)
{
    led_status_play_effect(draw, ms);
    uint32_t busy_ms = ms;
    if (buzz && buzz_steps)
    {
        haptic_play(buzz, buzz_steps);
        const uint32_t buzz_ms = haptic_pattern_ms(buzz, buzz_steps);
        if (buzz_ms > busy_ms)
            busy_ms = buzz_ms;
    }
    const int64_t until = esp_timer_get_time() + (int64_t)busy_ms * 1000LL;
    taskENTER_CRITICAL(&s_busy_lock);
    s_busy_until_us = until;
    taskEXIT_CRITICAL(&s_busy_lock);
}

static int64_t busy_until_us(void)
{
    taskENTER_CRITICAL(&s_busy_lock);
    const int64_t until = s_busy_until_us;
    taskEXIT_CRITICAL(&s_busy_lock);
    return until;
}

static void play_unreachable(void *)
{
    play(draw_unreachable, 1000, NULL, 0);
}

void spell_feedback_init(bool status_lights)
{
    s_status_lights = status_lights;
    led_status_set_status_lights(status_lights);

    esp_timer_create_args_t args = {};
    args.callback = play_unreachable;
    args.name = "unreachable";
    ESP_ERROR_CHECK(esp_timer_create(&args, &s_unreachable_timer));
}

void spell_feedback_spell(GestureType spell)
{
    Effect e;
    if (!effect_for(spell, &e))
    {
        ESP_LOGW(TAG, "No effect for spell %d", (int)spell);
        return;
    }
    play(e.draw, e.ms, e.buzz, e.buzz_steps);
}

void spell_feedback_fizzle(void)
{
#if CONFIG_WAND_FIZZLE
    play(draw_fizzle, 700, FIZZLE_BUZZ, sizeof(FIZZLE_BUZZ) / sizeof(FIZZLE_BUZZ[0]));
#endif
}

void spell_feedback_capture_rejected(void)
{
    if (s_status_lights)
        led_status_flash(WAND_LED_ERROR, 450);
}

void spell_feedback_capture_delivered(bool ok)
{
    // A cast made while the app holds the light yellow doesn't count: no "caught it" green
    if (ok && led_status_ready_held())
        return;
    led_status_flash(ok ? WAND_LED_SUCCESS : WAND_LED_ERROR, ok ? 400 : 450);
}

void spell_feedback_unreachable(void)
{
    if (!s_unreachable_timer)
        return;
    // After the spell's own effect, so the two don't run into each other.
    const int64_t wait_us = busy_until_us() - esp_timer_get_time();
    esp_timer_stop(s_unreachable_timer);
    esp_timer_start_once(s_unreachable_timer, wait_us > 0 ? (uint64_t)wait_us + 150000ULL : 1);
}

bool spell_feedback_blocks_motion(void)
{
    return esp_timer_get_time() < busy_until_us();
}
