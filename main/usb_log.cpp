// Logging only while on USB power. See usb_log.h.
#include "usb_log.h"
#include "battery_fg.h"
#include "boot_profile.h"

#include "esp_log.h"
#include "sdkconfig.h"

static const char *TAG = "usb_log";

// -1 = not decided yet (boot), 0 = battery, 1 = USB power
static int s_usb = -1;

void usb_log_update(void)
{
    // A "quiet" sleep-test boot logs nothing, as on battery, so it is timed
    // without the cost of printing (boot_profile.h).
    const int usb = (battery_fg_is_vbus_present() && !boot_profile_quiet()) ? 1 : 0;
    if (usb == s_usb)
        return;
    const bool was_usb = (s_usb == 1);
    s_usb = usb;

    if (usb)
    {
        // The most the build allows: the default (sdkconfig.defaults) keeps
        // start-up before app_main quiet, which is wake time.
        esp_log_level_set("*", (esp_log_level_t)CONFIG_LOG_MAXIMUM_LEVEL);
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
