#include "led_status.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "led_status";

// =========================================================================
// Hardware Pin Configuration (OMGS3 + Optional External Tip RGB LED)
// =========================================================================
// OMGS3 has an onboard WS2812B1515 RGB LED whose power rail is gated by IO34
// (RGB_PWR) and data line is IO35 (RGB_DATA). Keeping IO34 and IO35 driven LOW
// eliminates ~1 mA quiescent leakage in active & deep sleep.
#ifndef OMGS3_ONBOARD_RGB_PWR_GPIO
#define OMGS3_ONBOARD_RGB_PWR_GPIO  GPIO_NUM_34
#endif
#ifndef OMGS3_ONBOARD_RGB_DATA_GPIO
#define OMGS3_ONBOARD_RGB_DATA_GPIO GPIO_NUM_35
#endif

// Default external tip LED backend: Common-cathode plain RGB LED driven via
// 3 LEDC PWM pins (draws 0 uA when off; no quiescent leakage).
// Set any pin to GPIO_NUM_NC if that channel is not wired yet.
#ifndef WAND_LED_R_GPIO
#define WAND_LED_R_GPIO GPIO_NUM_NC
#endif
#ifndef WAND_LED_G_GPIO
#define WAND_LED_G_GPIO GPIO_NUM_NC
#endif
#ifndef WAND_LED_B_GPIO
#define WAND_LED_B_GPIO GPIO_NUM_NC
#endif

// Set to 1 if using a common-anode RGB LED (inverted PWM duty).
#ifndef WAND_LED_ACTIVE_LOW
#define WAND_LED_ACTIVE_LOW 0
#endif

// Optional power-enable GPIO for external addressable tip LEDs (if used).
#ifndef WAND_LED_PWR_GPIO
#define WAND_LED_PWR_GPIO GPIO_NUM_NC
#endif

#define LED_TASK_CORE     0
#define LED_TASK_PRIORITY 2
#define LED_TASK_STACK    (3 * 1024)
#define LED_TICK_MS       30

static TaskHandle_t s_led_task_hdl = NULL;
static SemaphoreHandle_t s_led_lock = NULL;
static WandLedState s_base_state = WAND_LED_OFF;
static WandLedState s_flash_state = WAND_LED_OFF;
static int64_t s_flash_until_us = 0;
static volatile bool s_powered_off = false;
static bool s_ledc_ready[3] = {false, false, false};

static bool is_animated_state(WandLedState st)
{
    switch (st)
    {
    case WAND_LED_OFF:
    case WAND_LED_ARMED:
    case WAND_LED_SPELL_OK:
        return false;
    default:
        return true;
    }
}

static void set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    const uint8_t vals[3] = {r, g, b};
    for (int ch = 0; ch < 3; ch++)
    {
        if (!s_ledc_ready[ch])
            continue;
        uint32_t duty = WAND_LED_ACTIVE_LOW ? (255u - vals[ch]) : vals[ch];
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch);
    }
}

static void render_state(WandLedState st, uint32_t phase_ms)
{
    // Smooth 0..1 sine wave helper
    float breath_slow = 0.5f - 0.5f * cosf((float)(phase_ms % 2400u) * (2.0f * (float)M_PI / 2400.0f));
    float pulse_fast  = 0.5f - 0.5f * cosf((float)(phase_ms % 500u)  * (2.0f * (float)M_PI / 500.0f));

    switch (st)
    {
    case WAND_LED_OFF:
        set_rgb(0, 0, 0);
        break;

    case WAND_LED_WAKING:
    {
        uint8_t v = (uint8_t)(10 + (int)(25.0f * pulse_fast));
        set_rgb(v, (uint8_t)(v * 0.65f), (uint8_t)(v * 0.25f)); // Soft warm glow
        break;
    }

    case WAND_LED_ARMED:
        // Dim steady warm-white glow (~8% brightness) to save battery
        set_rgb(18, 16, 12);
        break;

    case WAND_LED_ACTIVE:
    {
        uint8_t b = (uint8_t)(45 + (int)(160.0f * pulse_fast));
        set_rgb((uint8_t)(b * 0.4f), (uint8_t)(b * 0.85f), b); // Brightening cyan-white
        break;
    }

    case WAND_LED_SPELL_OK:
        set_rgb(40, 220, 255); // Crisp magical cyan-white flash
        break;

    case WAND_LED_SPELL_REJECT:
    {
        // Two quick dim amber blinks
        uint32_t slot = (phase_ms / 110u) % 4u;
        if (slot == 0 || slot == 2)
            set_rgb(120, 45, 0);
        else
            set_rgb(0, 0, 0);
        break;
    }

    case WAND_LED_PROVISIONING:
    {
        uint8_t v = (uint8_t)(8 + (int)(120.0f * breath_slow));
        set_rgb(0, (uint8_t)(v * 0.25f), v); // Slow blue breathing
        break;
    }

    case WAND_LED_CALIBRATING:
    {
        uint8_t v = (uint8_t)(20 + (int)(150.0f * pulse_fast));
        set_rgb(v, 0, v); // Magenta pulse
        break;
    }

    case WAND_LED_LOW_BATTERY:
    {
        uint32_t slot = (phase_ms / 140u) % 4u;
        if (slot == 0 || slot == 2)
            set_rgb(180, 0, 0);
        else
            set_rgb(0, 0, 0);
        break;
    }
    }
}

static void led_status_task(void *arg)
{
    uint32_t phase_ms = 0;
    WandLedState prev = (WandLedState)-1;

    for (;;)
    {
        if (s_powered_off)
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }

        int64_t now = esp_timer_get_time();

        xSemaphoreTake(s_led_lock, portMAX_DELAY);
        bool in_flash = (now < s_flash_until_us);
        WandLedState active = in_flash ? s_flash_state : s_base_state;
        int64_t flash_rem_us = in_flash ? (s_flash_until_us - now) : 0;
        xSemaphoreGive(s_led_lock);

        if (active != prev)
        {
            phase_ms = 0;
            prev = active;
            render_state(active, phase_ms);
        }
        else if (is_animated_state(active))
        {
            render_state(active, phase_ms);
        }

        // Event-driven sleep during static states (OFF / ARMED / SPELL_OK) so Core 0
        // enters Auto Light-Sleep without 33 Hz LED timer wakeups.
        TickType_t wait_ticks;
        if (is_animated_state(active))
        {
            wait_ticks = pdMS_TO_TICKS(LED_TICK_MS);
            phase_ms += LED_TICK_MS;
        }
        else if (in_flash && flash_rem_us > 0)
        {
            uint32_t rem_ms = (uint32_t)((flash_rem_us + 999LL) / 1000LL);
            wait_ticks = pdMS_TO_TICKS(rem_ms > 0 ? rem_ms : 1);
        }
        else
        {
            wait_ticks = portMAX_DELAY;
        }

        ulTaskNotifyTake(pdTRUE, wait_ticks);
    }
}

static void gate_omgs3_onboard_rgb_off(void)
{
    // Drive OMGS3 onboard WS2812B data & power pins LOW so it draws 0 uA.
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << OMGS3_ONBOARD_RGB_PWR_GPIO) | (1ULL << OMGS3_ONBOARD_RGB_DATA_GPIO);
    cfg.mode = GPIO_MODE_OUTPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    gpio_set_level(OMGS3_ONBOARD_RGB_DATA_GPIO, 0);
    gpio_set_level(OMGS3_ONBOARD_RGB_PWR_GPIO, 0);
}

void led_status_init(void)
{
    s_led_lock = xSemaphoreCreateMutex();
    configASSERT(s_led_lock != NULL);

    // Release any per-pin deep-sleep holds before reconfiguring outputs
    gpio_hold_dis(OMGS3_ONBOARD_RGB_DATA_GPIO);
    gpio_hold_dis(OMGS3_ONBOARD_RGB_PWR_GPIO);
    gate_omgs3_onboard_rgb_off();

    constexpr gpio_num_t ext_pwr_pin = WAND_LED_PWR_GPIO;
    if constexpr (ext_pwr_pin != GPIO_NUM_NC)
    {
        gpio_hold_dis(ext_pwr_pin);
        gpio_config_t pwr_cfg = {};
        pwr_cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(ext_pwr_pin));
        pwr_cfg.mode = GPIO_MODE_OUTPUT;
        gpio_config(&pwr_cfg);
        gpio_set_level(ext_pwr_pin, 1);
    }

    const gpio_num_t pins[3] = {WAND_LED_R_GPIO, WAND_LED_G_GPIO, WAND_LED_B_GPIO};
    bool any_pin = false;
    for (int i = 0; i < 3; i++)
    {
        if (pins[i] != GPIO_NUM_NC)
        {
            gpio_hold_dis(pins[i]);
            any_pin = true;
        }
    }

    if (any_pin)
    {
        ledc_timer_config_t timer_cfg = {};
        timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        timer_cfg.timer_num = LEDC_TIMER_0;
        timer_cfg.duty_resolution = LEDC_TIMER_8_BIT;
        timer_cfg.freq_hz = 2000;
        timer_cfg.clk_cfg = LEDC_AUTO_CLK;
        ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

        for (int ch = 0; ch < 3; ch++)
        {
            if (pins[ch] == GPIO_NUM_NC)
                continue;
            ledc_channel_config_t ch_cfg = {};
            ch_cfg.gpio_num = pins[ch];
            ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
            ch_cfg.channel = (ledc_channel_t)ch;
            ch_cfg.timer_sel = LEDC_TIMER_0;
            ch_cfg.duty = WAND_LED_ACTIVE_LOW ? 255 : 0;
            ch_cfg.hpoint = 0;
            ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
            s_ledc_ready[ch] = true;
        }
    }
    else
    {
        ESP_LOGI(TAG, "Tip LED GPIOs set to GPIO_NUM_NC (logical-only mode; OMGS3 RGB_PWR IO34 gated LOW)");
    }

    xTaskCreatePinnedToCore(
        led_status_task,
        TAG,
        LED_TASK_STACK,
        NULL,
        LED_TASK_PRIORITY,
        &s_led_task_hdl,
        LED_TASK_CORE);
}

void led_status_protect_from_light_sleep(void)
{
    // Keep OMGS3 onboard RGB power & data driven LOW across Auto Light-Sleep
    ESP_ERROR_CHECK(gpio_sleep_sel_dis(OMGS3_ONBOARD_RGB_PWR_GPIO));
    ESP_ERROR_CHECK(gpio_sleep_sel_dis(OMGS3_ONBOARD_RGB_DATA_GPIO));

    constexpr gpio_num_t ext_pwr_pin = WAND_LED_PWR_GPIO;
    if constexpr (ext_pwr_pin != GPIO_NUM_NC)
    {
        ESP_ERROR_CHECK(gpio_sleep_sel_dis(ext_pwr_pin));
    }

    // Keep any wired tip RGB PWM pins active across light sleep (prevents ARMED glow flicker)
    const gpio_num_t pins[3] = {WAND_LED_R_GPIO, WAND_LED_G_GPIO, WAND_LED_B_GPIO};
    for (int ch = 0; ch < 3; ch++)
    {
        if (pins[ch] != GPIO_NUM_NC)
        {
            ESP_ERROR_CHECK(gpio_sleep_sel_dis(pins[ch]));
        }
    }
}

void led_status_set(WandLedState state)
{
    if (!s_led_lock || s_powered_off)
        return;

    xSemaphoreTake(s_led_lock, portMAX_DELAY);
    s_base_state = state;
    xSemaphoreGive(s_led_lock);

    if (s_led_task_hdl)
        xTaskNotifyGive(s_led_task_hdl);
}

void led_status_flash(WandLedState flash_state, uint32_t duration_ms)
{
    if (!s_led_lock || s_powered_off)
        return;

    xSemaphoreTake(s_led_lock, portMAX_DELAY);
    s_flash_state = flash_state;
    s_flash_until_us = esp_timer_get_time() + (int64_t)duration_ms * 1000LL;
    xSemaphoreGive(s_led_lock);

    if (s_led_task_hdl)
        xTaskNotifyGive(s_led_task_hdl);
}

void led_status_power_off(void)
{
    if (s_led_lock)
    {
        xSemaphoreTake(s_led_lock, portMAX_DELAY);
        s_powered_off = true;
        s_base_state = WAND_LED_OFF;
        s_flash_until_us = 0;
        xSemaphoreGive(s_led_lock);
    }
    else
    {
        s_powered_off = true;
    }

    set_rgb(0, 0, 0);

    // Drive tip RGB pins to a leak-free OFF level and hold through deep sleep:
    //   - If an external power gate cuts Vcc, drive LOW to prevent ESD backfeed.
    //   - Otherwise respect WAND_LED_ACTIVE_LOW (HIGH = off for common-anode).
    constexpr gpio_num_t ext_pwr_pin = WAND_LED_PWR_GPIO;
    const uint32_t off_level = (ext_pwr_pin != GPIO_NUM_NC) ? 0u : (WAND_LED_ACTIVE_LOW ? 1u : 0u);

    const gpio_num_t pins[3] = {WAND_LED_R_GPIO, WAND_LED_G_GPIO, WAND_LED_B_GPIO};
    for (int ch = 0; ch < 3; ch++)
    {
        if (pins[ch] != GPIO_NUM_NC)
        {
            if (s_ledc_ready[ch])
                ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, off_level);
            gpio_set_level(pins[ch], off_level);
            gpio_set_direction(pins[ch], GPIO_MODE_OUTPUT);
            gpio_hold_en(pins[ch]);
        }
    }

    if constexpr (ext_pwr_pin != GPIO_NUM_NC)
    {
        gpio_set_level(ext_pwr_pin, 0);
        gpio_hold_en(ext_pwr_pin);
    }

    // Drive and hold OMGS3 onboard WS2812B pins LOW through deep sleep
    // (requires gpio_deep_sleep_hold_en() before esp_deep_sleep_start() since IO34/IO35 are non-RTC)
    gpio_set_level(OMGS3_ONBOARD_RGB_DATA_GPIO, 0);
    gpio_set_level(OMGS3_ONBOARD_RGB_PWR_GPIO, 0);
    gpio_hold_en(OMGS3_ONBOARD_RGB_DATA_GPIO);
    gpio_hold_en(OMGS3_ONBOARD_RGB_PWR_GPIO);
}
