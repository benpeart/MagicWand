// =========================================================================
// Haptic feedback
//
// What: a short buzz confirming a spell was accepted, so the user gets feedback
// even when the LEDs are hard to see (bright room, wand pointed away).
// Why this shape: pulses are timer-driven so callers (e.g. the MQTT task) never
// block, and the motor gate is forced off during boot, light sleep and deep
// sleep so the motor can never be left running and drain the battery.
// =========================================================================
#include "haptic.h"

#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "haptic";

#if CONFIG_WAND_HAPTIC_GPIO >= 0

static constexpr gpio_num_t HAPTIC_GPIO = static_cast<gpio_num_t>(CONFIG_WAND_HAPTIC_GPIO);
static esp_timer_handle_t s_off_timer = NULL;
static bool s_ready = false;

// Ends a pulse. Runs from the esp_timer task, so the motor stops on time even if
// the task that started the pulse is busy.
static void haptic_off_cb(void *arg)
{
    (void)arg;
    gpio_set_level(HAPTIC_GPIO, 0);
}

void haptic_init(void)
{
    // The gate may still be latched LOW from deep sleep; release it so it can be driven.
    gpio_hold_dis(HAPTIC_GPIO);
    gpio_set_level(HAPTIC_GPIO, 0);

    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << HAPTIC_GPIO;
    cfg.mode = GPIO_MODE_OUTPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE; // External 100 k gate pull-down
    cfg.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&cfg));
    gpio_set_level(HAPTIC_GPIO, 0);

    esp_timer_create_args_t targs = {};
    targs.callback = haptic_off_cb;
    targs.name = "haptic_off";
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_off_timer));

    s_ready = true;
    ESP_LOGI(TAG, "Haptic motor gate on GPIO %d", (int)HAPTIC_GPIO);
}

void haptic_protect_from_light_sleep(void)
{
    if (s_ready)
        ESP_ERROR_CHECK(gpio_sleep_sel_dis(HAPTIC_GPIO));
}

void haptic_pulse(uint32_t duration_ms)
{
    if (!s_ready)
        return;
    if (duration_ms == 0)
        duration_ms = CONFIG_WAND_HAPTIC_PULSE_MS;

    // A new pulse during an existing one extends it rather than stacking timers
    esp_timer_stop(s_off_timer);
    gpio_set_level(HAPTIC_GPIO, 1);
    esp_timer_start_once(s_off_timer, (uint64_t)duration_ms * 1000ULL);
}

void haptic_power_off(void)
{
    if (!s_ready)
        return;
    // Cancel any pending pulse and latch the motor off: during deep sleep the GPIO
    // would otherwise be released and the motor's state left to chance.
    esp_timer_stop(s_off_timer);
    gpio_set_level(HAPTIC_GPIO, 0);
    gpio_hold_en(HAPTIC_GPIO);
}

#else // CONFIG_WAND_HAPTIC_GPIO < 0
// No motor fitted: keep the API so callers need no #ifdefs.

void haptic_init(void) { ESP_LOGI(TAG, "Haptic motor not fitted (CONFIG_WAND_HAPTIC_GPIO = -1)"); }
void haptic_protect_from_light_sleep(void) {}
void haptic_pulse(uint32_t) {}
void haptic_power_off(void) {}

#endif
