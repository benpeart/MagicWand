// =========================================================================
// Wand status LED controller
//
// What: turns abstract wand states (armed, casting, spell OK, ...) into RGB
// colors/animations on whatever LED hardware this build has, selected in
// menuconfig -> "Magic Wand Hardware":
//   * LP5813    - custom PCB: TI LP5813 boost + matrix driver, 1-4 RGB LEDs
//   * GPIO_PWM  - hand-wired prototype: 1 RGB LED switched by 3 MOSFETs
//   * NONE      - no LED hardware; states are still tracked
//
// Why it is structured this way:
//   * Callers only ever say *what* the wand is doing; each backend implements
//     the same four hw_* hooks, so the prototype and the PCB share all state
//     logic and colors.
//   * Battery life drives the design: static states let the task block forever
//     (no periodic wakeups during Auto Light-Sleep), LED pins stay driven through
//     light sleep so glows don't flicker, and before deep sleep everything is
//     switched to its lowest-current state and latched there.
//   * The OMGS3's onboard addressable LED is never used: it draws current even
//     when dark, so it is permanently unpowered.
// =========================================================================
#include "led_status.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include <math.h>
#include <string.h>

#if CONFIG_WAND_LED_BACKEND_GPIO_PWM
#include "driver/ledc.h"
#elif CONFIG_WAND_LED_BACKEND_LP5813
#include "driver/i2c_master.h"
#include "battery_fg.h"
#endif

static const char *TAG = "led_status";

// =========================================================================
// OMGS3 Onboard WS2812B (always gated off)
// =========================================================================
// The OMGS3 schematic wires the WS2812B1515's VDD directly to IO34 (RGB_PWR) and
// DI to IO35 (RGB_DATA). Driving both LOW removes its quiescent current entirely.
#define OMGS3_ONBOARD_RGB_PWR_GPIO  GPIO_NUM_34
#define OMGS3_ONBOARD_RGB_DATA_GPIO GPIO_NUM_35

#define LED_TASK_CORE     0
#define LED_TASK_PRIORITY 2
#define LED_TASK_STACK    (3 * 1024)
#define LED_TICK_MS       30

// Three layers of state, highest priority first: a short-lived "flash"
// notification (spell OK/rejected, low battery) that expires on its own; an
// "overlay" for a long-running mode owned by another module (setup portal open,
// IMU calibrating) that shows until cleared; and the persistent "base" state
// (what the gesture pipeline is doing). Separate layers let the Wi-Fi supervisor
// and gesture_task drive the LED without overwriting each other.
// s_led_lock serializes state changes with the LED task's hardware writes.
static TaskHandle_t s_led_task_hdl = NULL;
static SemaphoreHandle_t s_led_lock = NULL;
static WandLedState s_base_state = WAND_LED_OFF;
static WandLedState s_overlay_state = WAND_LED_OFF;
static WandLedState s_flash_state = WAND_LED_OFF;
static int64_t s_flash_until_us = 0;
// Once set (just before deep sleep) the LEDs must stay off: later state requests
// from other tasks are ignored so they can't re-light or re-power the driver.
static volatile bool s_powered_off = false;

// =========================================================================
// Backend: Prototype plain RGB LED via 3 low-side N-MOSFETs (LEDC PWM)
// =========================================================================
#if CONFIG_WAND_LED_BACKEND_GPIO_PWM
// The LED's common anode sits on VBAT because green/blue need more than 3.3 V;
// each color's brightness is the PWM duty of its MOSFET. Brightness therefore
// drifts with battery voltage, which the LP5813 backend avoids.

static const gpio_num_t s_pwm_pins[3] = {
    static_cast<gpio_num_t>(CONFIG_WAND_LED_R_GPIO),
    static_cast<gpio_num_t>(CONFIG_WAND_LED_G_GPIO),
    static_cast<gpio_num_t>(CONFIG_WAND_LED_B_GPIO),
};
#if CONFIG_WAND_LED_ACTIVE_LOW
#define WAND_LED_ACTIVE_LOW 1
#else
#define WAND_LED_ACTIVE_LOW 0
#endif
static bool s_hw_ready = false;

// Shows one color (0-255 per channel). Active-low wiring is handled here so the
// state renderer never needs to know how the LED is wired.
static void hw_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_hw_ready)
        return;
    const uint8_t vals[3] = {r, g, b};
    for (int ch = 0; ch < 3; ch++)
    {
        uint32_t duty = WAND_LED_ACTIVE_LOW ? (255u - vals[ch]) : vals[ch];
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch);
    }
}

// Sets up three PWM channels, starting dark. Gates may still be latched from a
// previous deep sleep, so that latch is released first.
static void hw_init(void)
{
    for (int ch = 0; ch < 3; ch++)
        gpio_hold_dis(s_pwm_pins[ch]);

    // RC_FAST clock + KEEP_ALIVE sleep mode keep the PWM running through Auto
    // Light-Sleep (APB-clocked LEDC stops whenever the CPU light-sleeps, which
    // makes static glows such as ARMED flicker or go dark).
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.timer_num = LEDC_TIMER_0;
    timer_cfg.duty_resolution = LEDC_TIMER_8_BIT;
    timer_cfg.freq_hz = 2000;
    timer_cfg.clk_cfg = LEDC_USE_RC_FAST_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    for (int ch = 0; ch < 3; ch++)
    {
        ledc_channel_config_t ch_cfg = {};
        ch_cfg.gpio_num = s_pwm_pins[ch];
        ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ch_cfg.channel = (ledc_channel_t)ch;
        ch_cfg.timer_sel = LEDC_TIMER_0;
        ch_cfg.duty = WAND_LED_ACTIVE_LOW ? 255 : 0;
        ch_cfg.hpoint = 0;
        ch_cfg.sleep_mode = LEDC_SLEEP_MODE_KEEP_ALIVE;
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }
    s_hw_ready = true;
    ESP_LOGI(TAG, "Prototype RGB LED on LEDC (R=%d, G=%d, B=%d)",
             (int)s_pwm_pins[0], (int)s_pwm_pins[1], (int)s_pwm_pins[2]);
}

static void hw_protect_from_light_sleep(void)
{
    for (int ch = 0; ch < 3; ch++)
        ESP_ERROR_CHECK(gpio_sleep_sel_dis(s_pwm_pins[ch]));
}

static void hw_power_off(void)
{
    // MOSFET gates LOW (LED off) and held through deep sleep; the external
    // 100 k gate pull-downs keep them off if the ESP32-S3 is unpowered.
    const uint32_t off_level = WAND_LED_ACTIVE_LOW ? 1u : 0u;
    for (int ch = 0; ch < 3; ch++)
    {
        if (s_hw_ready)
            ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, off_level);
        gpio_set_level(s_pwm_pins[ch], off_level);
        gpio_set_direction(s_pwm_pins[ch], GPIO_MODE_OUTPUT);
        gpio_hold_en(s_pwm_pins[ch]);
    }
}

// =========================================================================
// Backend: Custom PCB, TI LP5813 boost + 4x3 TCM matrix driver (I2C)
// =========================================================================
#elif CONFIG_WAND_LED_BACKEND_LP5813
// Why the LP5813: its built-in boost supplies a steady LED voltage from a
// sagging LiPo (constant brightness and color), its constant-current sinks
// replace every resistor and MOSFET, its scan matrix drives up to 4 RGB LEDs
// over only 4 traces (ideal for a thin shaft), and EN LOW shuts it down to 0.1 uA.
// All LEDs show the same color, matching how the wand uses them.

// LP581x I2C framing (datasheet SNVSC74 section 7.5): address byte 1 carries the
// 5-bit chip address, register bits 9:8 and R/W, so each 256-register page is a
// separate 7-bit I2C address: base | (reg >> 8). Byte 2 is register bits 7:0.
#define LP5813_REG_CHIP_EN          0x000
#define LP5813_REG_DEV_CONFIG_0     0x001 // [5:1] boost_vout (3.0 V + 0.1 V/step), [0] max_current
#define LP5813_REG_DEV_CONFIG_1     0x002 // [7] pwm_fre, [6:4] led_mode (1-4 = TCM scans)
#define LP5813_REG_DEV_CONFIG_12    0x00D // lsd_threshold etc.
#define LP5813_REG_CMD_UPDATE       0x010 // write 0x55 to latch configuration
#define LP5813_REG_LED_EN_1         0x020 // [7] b0 [6] a2 [5] a1 [4] a0 [3:0] direct 3..0
#define LP5813_REG_LED_EN_2         0x021 // [7] d2 [6] d1 [5] d0 [4] c2 [3] c1 [2] c0 [1] b2 [0] b1
#define LP5813_REG_RESET            0x023
#define LP5813_REG_MANUAL_DC_A0     0x034 // a0,a1,a2,b0,...,d2 consecutive
#define LP5813_REG_MANUAL_PWM_A0    0x044 // a0,a1,a2,b0,...,d2 consecutive
#define LP5813_REG_CONFIG_ERR       0x300 // config_err_status

#define LP5813_UPDATE_KEY           0x55
#define LP5813_DEV_CONFIG_12_VAL    0x0B  // lsd_threshold = 3 (datasheet 9.2.3.5 recommendation)
#define LP5813_I2C_FREQ_HZ          400000
#define LP5813_XFER_TIMEOUT_MS      20

// RGB LED k (A..D) has its anode on OUTk and its R/G/B cathodes on
// OUT(k+1)/OUT(k+2)/OUT(k+3) mod 4. With the datasheet Table 7-1 naming this makes
// dot index 0/1/2 of every LED = red/green/blue, so register offset = 3k + color.
#define LP5813_LED_COUNT            CONFIG_WAND_LP5813_LED_COUNT

static constexpr gpio_num_t LP5813_EN_GPIO = static_cast<gpio_num_t>(CONFIG_WAND_LP5813_EN_GPIO);
static i2c_master_dev_handle_t s_lp_page[4] = {NULL, NULL, NULL, NULL};
static bool s_hw_ready = false;

// Register access helpers: hide the LP5813's paged addressing so callers can use
// the datasheet's 10-bit register numbers directly. Writes of up to 16 bytes go
// out as one burst (the chip auto-increments) so all LEDs change together.
static esp_err_t lp5813_write(uint16_t reg, const uint8_t *data, size_t len)
{
    i2c_master_dev_handle_t dev = s_lp_page[(reg >> 8) & 0x3];
    if (!dev || len > 16)
        return ESP_ERR_INVALID_STATE;
    uint8_t buf[17];
    buf[0] = (uint8_t)(reg & 0xFF);
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(dev, buf, len + 1, LP5813_XFER_TIMEOUT_MS);
}

static esp_err_t lp5813_write_u8(uint16_t reg, uint8_t val)
{
    return lp5813_write(reg, &val, 1);
}

static esp_err_t lp5813_read_u8(uint16_t reg, uint8_t *val)
{
    i2c_master_dev_handle_t dev = s_lp_page[(reg >> 8) & 0x3];
    if (!dev)
        return ESP_ERR_INVALID_STATE;
    uint8_t lo = (uint8_t)(reg & 0xFF);
    return i2c_master_transmit_receive(dev, &lo, 1, val, 1, LP5813_XFER_TIMEOUT_MS);
}

// Drives the chip's power/shutdown pin. Any deep-sleep latch is released first,
// otherwise the level change would be silently ignored.
static void lp5813_en_set(int level)
{
    gpio_hold_dis(LP5813_EN_GPIO);
    gpio_set_level(LP5813_EN_GPIO, level);
}

// Shows one color on every populated LED. Only brightness (PWM) changes here;
// the per-color current set at init stays fixed, so white balance is preserved
// at every brightness level.
static void hw_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_hw_ready)
        return;
    uint8_t pwm[3 * LP5813_LED_COUNT];
    for (int k = 0; k < LP5813_LED_COUNT; k++)
    {
        pwm[3 * k + 0] = r;
        pwm[3 * k + 1] = g;
        pwm[3 * k + 2] = b;
    }
    esp_err_t err = lp5813_write(LP5813_REG_MANUAL_PWM_A0, pwm, sizeof(pwm));
    if (err != ESP_OK)
        ESP_LOGW(TAG, "LP5813 PWM write failed: %s", esp_err_to_name(err));
}

// Puts the chip into the wand's operating mode: LED supply voltage, one scan per
// populated LED, the populated LEDs enabled, per-color current, all dark. The
// registers are lost whenever EN goes LOW, so this runs on every boot/wake.
static esp_err_t lp5813_configure(void)
{
    // 1. Wake the chip from standby so it accepts configuration
    esp_err_t err = lp5813_write_u8(LP5813_REG_CHIP_EN, 0x01);
    if (err != ESP_OK)
        return err;

    // 2. LED supply voltage: high enough for the worst-case green/blue forward
    //    voltage plus driver headroom (see WAND_LP5813_BOOST_MV help)
    int code = (CONFIG_WAND_LP5813_BOOST_MV - 3000) / 100;
    uint8_t cfg0 = (uint8_t)((code & 0x1F) << 1);
#if CONFIG_WAND_LP5813_MAX_CURRENT_51MA
    cfg0 |= 0x01;
#endif
    if ((err = lp5813_write_u8(LP5813_REG_DEV_CONFIG_0, cfg0)) != ESP_OK)
        return err;

    // 3. One scan line per populated LED: fewer scans means each LED is lit a
    //    larger share of the time, so a 1-LED build is brighter per mA.
    //    24 kHz PWM is above hearing, so the inductor/caps don't whine.
    if ((err = lp5813_write_u8(LP5813_REG_DEV_CONFIG_1, (uint8_t)(LP5813_LED_COUNT << 4))) != ESP_OK)
        return err;

    // 4. LSD threshold per datasheet recommendation; scan order left at default (E4h)
    if ((err = lp5813_write_u8(LP5813_REG_DEV_CONFIG_12, LP5813_DEV_CONFIG_12_VAL)) != ESP_OK)
        return err;

    // 5. Make the new configuration take effect (the chip ignores config writes
    //    until this key is written)
    if ((err = lp5813_write_u8(LP5813_REG_CMD_UPDATE, LP5813_UPDATE_KEY)) != ESP_OK)
        return err;

    // A rejected configuration otherwise just shows up as dark or wrong LEDs, so
    // report it; not fatal, since the LEDs are cosmetic.
    uint8_t cfg_err = 0;
    if (lp5813_read_u8(LP5813_REG_CONFIG_ERR, &cfg_err) == ESP_OK && cfg_err != 0)
        ESP_LOGW(TAG, "LP5813 config_err_status = 0x%02X", cfg_err);

    // 6. Enable only the dots of LEDs that are actually fitted, so unpopulated
    //    positions are never driven
    uint16_t en_mask = (uint16_t)(((1u << (3 * LP5813_LED_COUNT)) - 1u) << 4);
    const uint8_t en[2] = {(uint8_t)(en_mask & 0xFF), (uint8_t)(en_mask >> 8)};
    if ((err = lp5813_write(LP5813_REG_LED_EN_1, en, sizeof(en))) != ESP_OK)
        return err;

    // 7. Per-color peak current. Sets both the maximum brightness (and battery
    //    draw) and the white balance, since red, green and blue dies differ in efficiency.
    uint8_t dc[3 * LP5813_LED_COUNT];
    for (int k = 0; k < LP5813_LED_COUNT; k++)
    {
        dc[3 * k + 0] = CONFIG_WAND_LP5813_DC_RED;
        dc[3 * k + 1] = CONFIG_WAND_LP5813_DC_GREEN;
        dc[3 * k + 2] = CONFIG_WAND_LP5813_DC_BLUE;
    }
    if ((err = lp5813_write(LP5813_REG_MANUAL_DC_A0, dc, sizeof(dc))) != ESP_OK)
        return err;

    // 8. Start dark (manual mode is the reset default for every dot)
    uint8_t zero[3 * LP5813_LED_COUNT] = {};
    return lp5813_write(LP5813_REG_MANUAL_PWM_A0, zero, sizeof(zero));
}

// Powers up and configures the LP5813. Every failure path leaves EN LOW and the
// module in logical-only mode, so a missing, unpopulated or faulty LED driver
// never blocks boot and never draws more than its 0.1 uA shutdown current.
static void hw_init(void)
{
    // Keep the chip shut down until we know the I2C bus is available
    // (the external 100 k pull-down also holds EN LOW before this runs).
    gpio_hold_dis(LP5813_EN_GPIO);
    gpio_set_level(LP5813_EN_GPIO, 0);
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = 1ULL << LP5813_EN_GPIO;
    cfg.mode = GPIO_MODE_OUTPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&cfg));

    i2c_master_bus_handle_t bus = battery_fg_get_i2c_bus();
    if (!bus)
    {
        ESP_LOGW(TAG, "No I2C bus for LP5813; LED in logical-only mode");
        return;
    }

    // Power the chip and give it time to start up (~1 ms) before talking to it.
    lp5813_en_set(1);
    vTaskDelay(pdMS_TO_TICKS(2));

    // Probe first so the same firmware runs on boards without the LP5813
    // (prototype hardware, unpopulated PCB, wrong ordering variant).
    const uint8_t base = CONFIG_WAND_LP5813_I2C_ADDR & 0x7C;
    if (i2c_master_probe(bus, base, LP5813_XFER_TIMEOUT_MS) != ESP_OK)
    {
        ESP_LOGW(TAG, "LP5813 not found at 0x%02X; LED in logical-only mode", base);
        lp5813_en_set(0);
        return;
    }

    // One I2C device per register page (see framing note above)
    for (int page = 0; page < 4; page++)
    {
        i2c_device_config_t dev_cfg = {};
        dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dev_cfg.device_address = (uint16_t)(base | page);
        dev_cfg.scl_speed_hz = LP5813_I2C_FREQ_HZ;
        if (i2c_master_bus_add_device(bus, &dev_cfg, &s_lp_page[page]) != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to register LP5813 page %d", page);
            lp5813_en_set(0);
            return;
        }
    }

    esp_err_t err = lp5813_configure();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "LP5813 configuration failed: %s", esp_err_to_name(err));
        lp5813_en_set(0);
        return;
    }

    s_hw_ready = true;
    ESP_LOGI(TAG, "LP5813 ready (addr 0x%02X, %d RGB LED(s), VOUT %d mV, DC R/G/B %d/%d/%d)",
             base, LP5813_LED_COUNT, CONFIG_WAND_LP5813_BOOST_MV,
             CONFIG_WAND_LP5813_DC_RED, CONFIG_WAND_LP5813_DC_GREEN, CONFIG_WAND_LP5813_DC_BLUE);
}

static void hw_protect_from_light_sleep(void)
{
    // EN must stay driven HIGH through Auto Light-Sleep: if the pad were isolated,
    // the 100 k pull-down would shut the LP5813 down and wipe its registers.
    ESP_ERROR_CHECK(gpio_sleep_sel_dis(LP5813_EN_GPIO));
}

// Moves the LP5813 to its lowest-current state for deep sleep. Going dark and
// into standby before dropping EN gives a clean turn-off instead of a flash or
// pop as the boost collapses.
static void hw_power_off(void)
{
    if (s_hw_ready)
    {
        hw_set_rgb(0, 0, 0);
        lp5813_write_u8(LP5813_REG_CHIP_EN, 0x00);
    }
    // EN LOW = 0.1 uA shutdown with VOUT disconnected from VBAT. Held through deep
    // sleep (EN is an RTC GPIO); the 100 k pull-down covers the stand-switch "off".
    gpio_set_level(LP5813_EN_GPIO, 0);
    gpio_hold_en(LP5813_EN_GPIO);
    s_hw_ready = false;
}

// =========================================================================
// Backend: none (logical LED states only)
// =========================================================================
#else

static void hw_set_rgb(uint8_t, uint8_t, uint8_t) {}
static void hw_init(void) { ESP_LOGI(TAG, "No status LED hardware configured (logical-only mode)"); }
static void hw_protect_from_light_sleep(void) {}
static void hw_power_off(void) {}

#endif

// =========================================================================
// State Rendering (backend-independent)
// =========================================================================
// Static states are drawn once and the LED task then sleeps until something
// changes; only animated states need periodic redraws (and CPU wakeups).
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

// The single definition of what each wand state looks like, shared by every
// backend (phase_ms = time since the state began, for animations). Brightness
// levels are deliberately modest: the LEDs are a large share of the awake
// battery budget, and the dim ARMED glow is on for most of the time in hand.
static void render_state(WandLedState st, uint32_t phase_ms)
{
    // Smooth 0..1 sine wave helpers
    float breath_slow = 0.5f - 0.5f * cosf((float)(phase_ms % 2400u) * (2.0f * (float)M_PI / 2400.0f));
    float pulse_fast  = 0.5f - 0.5f * cosf((float)(phase_ms % 500u)  * (2.0f * (float)M_PI / 500.0f));

    switch (st)
    {
    case WAND_LED_OFF:
        hw_set_rgb(0, 0, 0);
        break;

    case WAND_LED_WAKING:
    {
        uint8_t v = (uint8_t)(10 + (int)(25.0f * pulse_fast));
        hw_set_rgb(v, (uint8_t)(v * 0.65f), (uint8_t)(v * 0.25f)); // Soft warm glow
        break;
    }

    case WAND_LED_ARMED:
        // Dim steady warm-white glow (~8% brightness) to save battery
        hw_set_rgb(18, 16, 12);
        break;

    case WAND_LED_ACTIVE:
    {
        uint8_t b = (uint8_t)(45 + (int)(160.0f * pulse_fast));
        hw_set_rgb((uint8_t)(b * 0.4f), (uint8_t)(b * 0.85f), b); // Brightening cyan-white
        break;
    }

    case WAND_LED_SPELL_OK:
        hw_set_rgb(40, 220, 255); // Crisp magical cyan-white flash
        break;

    case WAND_LED_SPELL_REJECT:
    {
        // Two quick dim amber blinks
        uint32_t slot = (phase_ms / 110u) % 4u;
        if (slot == 0 || slot == 2)
            hw_set_rgb(120, 45, 0);
        else
            hw_set_rgb(0, 0, 0);
        break;
    }

    case WAND_LED_PROVISIONING:
    {
        uint8_t v = (uint8_t)(8 + (int)(120.0f * breath_slow));
        hw_set_rgb(0, (uint8_t)(v * 0.25f), v); // Slow blue breathing
        break;
    }

    case WAND_LED_CALIBRATING:
    {
        uint8_t v = (uint8_t)(20 + (int)(150.0f * pulse_fast));
        hw_set_rgb(v, 0, v); // Magenta pulse
        break;
    }

    case WAND_LED_LOW_BATTERY:
    {
        uint32_t slot = (phase_ms / 140u) % 4u;
        if (slot == 0 || slot == 2)
            hw_set_rgb(180, 0, 0);
        else
            hw_set_rgb(0, 0, 0);
        break;
    }
    }
}

// Owns all LED hardware writes. Decides whether a flash notification or the base
// state is showing, redraws when it changes or is animating, then sleeps for
// exactly as long as nothing can change: one animation frame, the remaining
// flash time, or indefinitely until led_status_set()/flash() wakes it.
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
        WandLedState active = in_flash                          ? s_flash_state
                              : (s_overlay_state != WAND_LED_OFF) ? s_overlay_state
                                                                  : s_base_state;
        int64_t flash_rem_us = in_flash ? (s_flash_until_us - now) : 0;
        bool powered_off = s_powered_off;
        if (!powered_off)
        {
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
        }
        xSemaphoreGive(s_led_lock);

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

// Unpowers the OMGS3's onboard addressable LED. It is unused, and powered it
// draws current even when showing black, so it stays off for good.
static void gate_omgs3_onboard_rgb_off(void)
{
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

// =========================================================================
// Public API
// =========================================================================
void led_status_init(void)
{
    s_led_lock = xSemaphoreCreateMutex();
    configASSERT(s_led_lock != NULL);

    // Release any per-pin deep-sleep holds before reconfiguring outputs
    gpio_hold_dis(OMGS3_ONBOARD_RGB_DATA_GPIO);
    gpio_hold_dis(OMGS3_ONBOARD_RGB_PWR_GPIO);
    gate_omgs3_onboard_rgb_off();

    hw_init();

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
    hw_protect_from_light_sleep();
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

void led_status_set_overlay(WandLedState state)
{
    if (!s_led_lock || s_powered_off)
        return;

    xSemaphoreTake(s_led_lock, portMAX_DELAY);
    s_overlay_state = state;
    xSemaphoreGive(s_led_lock);

    if (s_led_task_hdl)
        xTaskNotifyGive(s_led_task_hdl);
}

const char *led_status_hw_state(void)
{
#if CONFIG_WAND_LED_BACKEND_LP5813
    return s_hw_ready ? "ok" : "fault";
#elif CONFIG_WAND_LED_BACKEND_GPIO_PWM
    return "ok";
#else
    return "none";
#endif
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
        // Taking the lock guarantees the LED task is not mid-render (I2C/LEDC write)
        xSemaphoreTake(s_led_lock, portMAX_DELAY);
        s_powered_off = true;
        s_base_state = WAND_LED_OFF;
        s_overlay_state = WAND_LED_OFF;
        s_flash_until_us = 0;
        hw_power_off();
        xSemaphoreGive(s_led_lock);
    }
    else
    {
        s_powered_off = true;
        hw_power_off();
    }

    // Drive and hold OMGS3 onboard WS2812B pins LOW through deep sleep
    // (requires gpio_deep_sleep_hold_en() before esp_deep_sleep_start() since IO34/IO35 are non-RTC)
    gpio_set_level(OMGS3_ONBOARD_RGB_DATA_GPIO, 0);
    gpio_set_level(OMGS3_ONBOARD_RGB_PWR_GPIO, 0);
    gpio_hold_en(OMGS3_ONBOARD_RGB_DATA_GPIO);
    gpio_hold_en(OMGS3_ONBOARD_RGB_PWR_GPIO);
}
