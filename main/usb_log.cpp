// Logging only while on USB power. See usb_log.h.
#include "usb_log.h"
#include "battery_fg.h"

#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "usb_log";

// -1 = not decided yet (boot), 0 = battery, 1 = USB power
static int s_usb = -1;

void usb_log_update(void)
{
    const int usb = battery_fg_is_vbus_present() ? 1 : 0;
    if (usb == s_usb)
        return;
    const bool was_usb = (s_usb == 1);
    s_usb = usb;

    if (usb)
    {
        esp_log_level_set("*", (esp_log_level_t)CONFIG_LOG_DEFAULT_LEVEL);
        ESP_LOGI(TAG, "USB power: logging on");
    }
    else
    {
        // Say so only if a computer may have been reading until now; at a boot
        // on battery, print nothing at all.
        if (was_usb)
            ESP_LOGI(TAG, "On battery: logging off until USB power returns");
        esp_log_level_set("*", ESP_LOG_NONE);
    }
}
