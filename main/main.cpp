#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "driver/gpio.h"
#include "sdkconfig.h"

#include "queues.h"
#include "data_types.h"
#include "battery_fg.h"
#include "battery_guard.h"
#include "led_status.h"
#include "haptic.h"
#include "spell_feedback.h"
#include "wifi_mgr.h"
#include "wand_stats.h"
#include "wand_settings.h"
#include "gesture_task.h"
#include "inference_task.h"
#include "ha_task.h"
#include "collector_link.h"
#include "wifi_capture_task.h"
#include "ota_update.h"
#include "usb_log.h"
#include "boot_profile.h"
#include "power_log.h"

// =========================================================================
// Firmware Build Mode: chooses only where each captured spell goes. Everything
// else (Home Assistant, diagnostics, deep sleep, firmware updates) runs in both.
//   1 = Capture: stream the normalized 64-pt 2D spell to the PC over TCP
//       (tools/capture_server.py) for live viewing or training data
//   0 = Recognize: run the TFLite Micro model and send recognized spells to
//       Home Assistant
// =========================================================================
#define WAND_CAPTURE_MODE 1

static const char *TAG = "main";

// Exempts active peripheral GPIOs from CONFIG_PM_SLP_DISABLE_GPIO automatic
// light-sleep isolation (which stays enabled via ESP_SLEEP_GPIO_RESET_WORKAROUND
// to save ~200-300 uA on unused pins). Call AFTER all peripheral drivers finish
// initializing their GPIOs and BEFORE enabling Auto Light-Sleep.
static void protect_active_pins_from_light_sleep(void)
{
    const gpio_num_t active_pins[] = {
        // BNO085 SPI + Control (keep live across 100 Hz auto light-sleep)
        static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_SCLK),  // IO4
        static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_MISO),  // IO5
        static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_MOSI),  // IO6
        static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_CS),    // IO10
        static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_WAKE),  // IO12
        static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_RST),   // IO13
        static_cast<gpio_num_t>(CONFIG_WAND_BNO_PIN_HINTN), // IO14

        // OMGS3 MAX17048 fuel gauge I2C bus
        GPIO_NUM_8, // I2C SDA
        GPIO_NUM_9, // I2C SCL
    };

    for (gpio_num_t pin : active_pins)
    {
        ESP_ERROR_CHECK(gpio_sleep_sel_dis(pin));
    }

    // Protect OMGS3 onboard RGB pins (IO34/IO35), the status LED backend pins
    // (LP5813 EN or the GPIO PWM pins), and the haptic motor gate
    led_status_protect_from_light_sleep();
    haptic_protect_from_light_sleep();
}

static void configure_power_management(void)
{
#if CONFIG_PM_ENABLE
    const bool usb_connected = battery_fg_is_vbus_present();
    esp_pm_config_t pm_cfg = {
        .max_freq_mhz = 160, // Plenty for 100 Hz BNO085 + <5 ms INT8 TFLite inference
        .min_freq_mhz = 40,
#if CONFIG_FREERTOS_USE_TICKLESS_IDLE
        .light_sleep_enable = !usb_connected,
#else
        .light_sleep_enable = false,
#endif
    };
    esp_err_t err = esp_pm_configure(&pm_cfg);
    if (err == ESP_OK)
    {
        ESP_LOGI(TAG, "ESP-IDF Power Management enabled (DFS 40-160 MHz, light_sleep=%d, vbus=%d)",
                 pm_cfg.light_sleep_enable, (int)usb_connected);
    }
    else
    {
        ESP_LOGW(TAG, "esp_pm_configure() failed: %s", esp_err_to_name(err));
    }
#else
    ESP_LOGI(TAG, "CONFIG_PM_ENABLE not set; running at default CPU frequency");
#endif
}

extern "C" void app_main(void)
{
    // Boot timing: why the chip woke and the first milestone (boot_profile.h).
    boot_profile_early();
    power_log_init(); // Before battery_guard: a battery check is logged too

    // Logging only on USB power: decided before anything prints, so a wake on
    // battery writes nothing to a console nobody can read (usb_log.h).
    usb_log_update();

    // After a battery-check timer wake: back to sleep unless the wand should
    // boot. Runs before anything releases the deep-sleep pin holds.
    battery_guard_early_boot();

    ESP_LOGI(TAG, "Entering app_main (mode=%s)",
             WAND_CAPTURE_MODE ? "CAPTURE_TO_PC" : "RECOGNIZE");

    // 0. Release global digital GPIO deep-sleep hold first (unlocks non-RTC pins
    //    such as OMGS3 IO34/IO35 and any future digital tip LEDs after deep sleep).
    gpio_deep_sleep_hold_dis();

    // The IMU before anything else: after its reports are turned on it takes
    // ~90 ms to send the first one, time the setup below would otherwise add
    // to the wake (NVS alone takes ~30 ms). gesture_task_start() finishes it.
    gesture_imu_start();

    // NVS first: Wi-Fi settings, the known-AP table, calibration state and the
    // boot/wake/spell counters all live there, and gesture_task reads them.
    wand_stats_init();
    wand_settings_load(); // Wi-Fi, Home Assistant and tuning settings (setup portal)

    // 1. Initialize hardware peripherals while Auto Light-Sleep is still disabled
    //    so reset delays and SPI/I2C handshakes on battery cannot glitch.
    battery_fg_init(); // Creates the shared OMGS3 I2C bus (MAX17048 + LP5813)
    power_log_wake();  // Charge at wake (power_log.h)
    led_status_init();
    haptic_init();
    // Status lights for capture builds (the person recording needs them) or when
    // enabled for debugging; otherwise the wand stays dark between spells.
#if CONFIG_WAND_STATUS_LIGHTS
    spell_feedback_init(true);
#else
    spell_feedback_init(WAND_CAPTURE_MODE);
#endif
    queues_init();

    // Start the gesture pipeline (Core 1) before Wi-Fi so pickup settle
    // overlaps with Wi-Fi reconnect on Core 0.
    gesture_task_start();

    // 2. Exempt all active peripheral pins from light-sleep isolation, THEN
    //    enable DFS + Auto Light-Sleep.
    protect_active_pins_from_light_sleep();
    configure_power_management();

    // 3. Start networking (both firmware modes); non-blocking.
    ESP_ERROR_CHECK(wifi_mgr_init(false));

    // Firmware updates: confirms a just-uploaded firmware once it is back online
    // (Wi-Fi and MQTT), or rolls it back. (Uploads arrive through the web server
    // in wifi_mgr.)
    ota_update_start(true);

    // 4. Home Assistant: diagnostics, buttons and spell events, in both modes.
    ha_task_start();

    // Data-collection server link (development builds with a server set in the
    // portal; collector_link.h): captures and the raw stream over the internet.
    collector_link_start();

    // 5. The one mode-specific task: the consumer of g_fusion_queue.
#if WAND_CAPTURE_MODE
    wifi_capture_task_start(); // spells to the PC
#else
    inference_task_start(); // spells to the recognizer, then to Home Assistant
#endif

    ESP_LOGI(TAG, "Exiting app_main");
    vTaskDelete(NULL);
}
