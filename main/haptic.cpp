// =========================================================================
// Haptic feedback
//
// What: plays vibration patterns (spell effects, the fizzle, calibration ticks)
// on a coin motor, at any strength.
// Why this shape:
//   * Patterns play from an esp_timer, so callers never block, and every change
//     of step happens in the esp_timer task, so a new pattern can replace a
//     playing one from any task without races.
//   * The gate is driven with LEDC PWM (20 kHz, above hearing) for strength.
//     A coin motor spins up slowly, so a soft step starts with a short full-
//     strength kick. It can't be braked (that needs an H-bridge; the planned
//     DRV2605L does it), so patterns leave gaps for it to coast down.
//   * Light sleep is blocked only while a pattern plays, and the gate is forced
//     off during boot, light sleep and deep sleep, so the motor can never be
//     left running to drain the battery.
// =========================================================================
#include "haptic.h"

#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "haptic";

uint32_t haptic_pattern_ms(const HapticStep *steps, size_t count)
{
    uint32_t ms = 0;
    for (size_t i = 0; steps && i < count; i++)
        ms += steps[i].ms;
    return ms;
}

#if CONFIG_WAND_HAPTIC_GPIO >= 0

#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#if CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif

static constexpr gpio_num_t HAPTIC_GPIO = static_cast<gpio_num_t>(CONFIG_WAND_HAPTIC_GPIO);
// LEDC channels 0-2 and timer 0 belong to the GPIO_PWM LED backend (led_status.cpp).
static constexpr ledc_timer_t HAPTIC_TIMER = LEDC_TIMER_1;
static constexpr ledc_channel_t HAPTIC_CHANNEL = LEDC_CHANNEL_3;
static constexpr uint32_t HAPTIC_PWM_HZ = 20000;
static constexpr uint16_t KICK_MS = 15; // Full strength first, so a soft step actually starts the motor

static esp_timer_handle_t s_step_timer = NULL;
static bool s_ready = false;
static portMUX_TYPE s_request_lock = portMUX_INITIALIZER_UNLOCKED;

// A pattern asked for by haptic_play(), picked up by the timer task.
static const HapticStep *s_request = NULL;
static size_t s_request_count = 0;
static bool s_request_pending = false;

// The pattern playing. Touched only in the esp_timer task.
static const HapticStep *s_steps = NULL;
static size_t s_count = 0;
static size_t s_index = 0;
static bool s_kicked = false; // The kick before step s_index has been played
static uint8_t s_level = 0;
#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_pm_lock = NULL;
static bool s_pm_held = false;
#endif

static void set_level(uint8_t level)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, HAPTIC_CHANNEL, level);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, HAPTIC_CHANNEL);
    s_level = level;
}

static void hold_awake(bool on)
{
#if CONFIG_PM_ENABLE
    if (s_pm_lock && on != s_pm_held)
    {
        if (on)
            esp_pm_lock_acquire(s_pm_lock);
        else
            esp_pm_lock_release(s_pm_lock);
        s_pm_held = on;
    }
#else
    (void)on;
#endif
}

// Plays the next step and schedules the one after it; stops at the end.
static void advance(void)
{
    while (s_steps && s_index < s_count)
    {
        const HapticStep &st = s_steps[s_index];
        if (st.ms == 0)
        {
            s_index++;
            continue;
        }
        uint32_t ms = st.ms;
        if (st.level > 0 && st.level < 255 && s_level == 0 && st.ms > KICK_MS)
        {
            if (!s_kicked)
            {
                s_kicked = true;
                set_level(255);
                esp_timer_start_once(s_step_timer, (uint64_t)KICK_MS * 1000ULL);
                return;
            }
            ms -= KICK_MS;
        }
        s_kicked = false;
        set_level(st.level);
        s_index++;
        // Fails only if haptic_play() restarted the timer meanwhile; that callback takes over.
        esp_timer_start_once(s_step_timer, (uint64_t)ms * 1000ULL);
        return;
    }
    set_level(0);
    s_steps = NULL;
    hold_awake(false);
}

static void step_timer_cb(void *arg)
{
    (void)arg;
    taskENTER_CRITICAL(&s_request_lock);
    const bool fresh = s_request_pending;
    if (fresh)
    {
        s_steps = s_request;
        s_count = s_request_count;
        s_request_pending = false;
    }
    taskEXIT_CRITICAL(&s_request_lock);

    if (fresh)
    {
        s_index = 0;
        s_kicked = false;
        set_level(0); // A replaced pattern ends here; the new one may kick from rest
        hold_awake(true);
    }
    advance();
}

void haptic_init(void)
{
    // The gate may still be latched LOW from deep sleep; release it so it can be driven.
    gpio_hold_dis(HAPTIC_GPIO);
    gpio_set_level(HAPTIC_GPIO, 0);

    // RC_FAST, as the GPIO_PWM LED backend uses: the chip's low-speed LEDC timers
    // share one clock source, and this one doesn't change with the CPU frequency.
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.timer_num = HAPTIC_TIMER;
    timer_cfg.duty_resolution = LEDC_TIMER_8_BIT;
    timer_cfg.freq_hz = HAPTIC_PWM_HZ;
    timer_cfg.clk_cfg = LEDC_USE_RC_FAST_CLK;
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err == ESP_OK)
    {
        ledc_channel_config_t ch = {};
        ch.gpio_num = HAPTIC_GPIO;
        ch.speed_mode = LEDC_LOW_SPEED_MODE;
        ch.channel = HAPTIC_CHANNEL;
        ch.timer_sel = HAPTIC_TIMER;
        ch.duty = 0;
        ch.hpoint = 0;
        err = ledc_channel_config(&ch);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Haptic PWM setup failed (%s); motor off", esp_err_to_name(err));
        return;
    }

    esp_timer_create_args_t targs = {};
    targs.callback = step_timer_cb;
    targs.name = "haptic";
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_step_timer));
#if CONFIG_PM_ENABLE
    ESP_ERROR_CHECK(esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "haptic", &s_pm_lock));
#endif

    s_ready = true;
    ESP_LOGI(TAG, "Haptic motor on GPIO %d (PWM %u Hz)", (int)HAPTIC_GPIO, (unsigned)HAPTIC_PWM_HZ);
}

void haptic_protect_from_light_sleep(void)
{
    ESP_ERROR_CHECK(gpio_sleep_sel_dis(HAPTIC_GPIO));
}

void haptic_play(const HapticStep *steps, size_t count)
{
    if (!s_ready || !steps || count == 0)
        return;
    taskENTER_CRITICAL(&s_request_lock);
    s_request = steps;
    s_request_count = count;
    s_request_pending = true;
    taskEXIT_CRITICAL(&s_request_lock);
    // The timer task picks the request up at once.
    esp_timer_stop(s_step_timer);
    esp_timer_start_once(s_step_timer, 1);
}

void haptic_pulse(uint32_t duration_ms)
{
    static HapticStep pulse[1];
    if (duration_ms == 0)
        duration_ms = CONFIG_WAND_HAPTIC_PULSE_MS;
    pulse[0].level = 255;
    pulse[0].ms = (uint16_t)(duration_ms > 0xFFFF ? 0xFFFF : duration_ms);
    haptic_play(pulse, 1);
}

void haptic_power_off(void)
{
    if (!s_ready)
        return;
    // Cancel any pattern and latch the motor off: during deep sleep the GPIO
    // would otherwise be released and the motor's state left to chance.
    esp_timer_stop(s_step_timer);
    ledc_stop(LEDC_LOW_SPEED_MODE, HAPTIC_CHANNEL, 0);
    gpio_set_level(HAPTIC_GPIO, 0);
    gpio_set_direction(HAPTIC_GPIO, GPIO_MODE_OUTPUT);
    gpio_hold_en(HAPTIC_GPIO);
}

#else // CONFIG_WAND_HAPTIC_GPIO < 0
// No motor fitted: keep the API so callers need no #ifdefs.

void haptic_init(void) { ESP_LOGI(TAG, "Haptic motor not fitted (CONFIG_WAND_HAPTIC_GPIO = -1)"); }
void haptic_protect_from_light_sleep(void) {}
void haptic_play(const HapticStep *, size_t) {}
void haptic_pulse(uint32_t) {}
void haptic_power_off(void) {}

#endif
