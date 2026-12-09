// Battery state and time to full (see battery_state.h).
#include "battery_state.h"

#include <math.h>

battery_state_t battery_state_classify(bool usb, int percent, float rate_pct_per_h, uint32_t usb_secs)
{
    if (!usb)
        return BATTERY_STATE_ON_BATTERY;
    if (percent < 0)
        return BATTERY_STATE_UNKNOWN;
    if (percent >= BATTERY_FULL_PERCENT)
        return BATTERY_STATE_FULL;

    bool filling = !isnan(rate_pct_per_h) && rate_pct_per_h >= BATTERY_MIN_CHARGE_RATE;
    if (filling)
        return BATTERY_STATE_CHARGING;

    // Charger done: the gauge can stop a few percent short of 100.
    if (percent >= BATTERY_DONE_PERCENT && !isnan(rate_pct_per_h))
        return BATTERY_STATE_FULL;

    // Just plugged in, or the rate is unknown: USB power below full means the
    // charger is running; the rate catches up within a few minutes.
    if (usb_secs < BATTERY_RATE_SETTLE_SECS || isnan(rate_pct_per_h))
        return BATTERY_STATE_CHARGING;

    return BATTERY_STATE_NOT_CHARGING;
}

const char *battery_state_name(battery_state_t state)
{
    switch (state)
    {
    case BATTERY_STATE_ON_BATTERY:
        return "On battery";
    case BATTERY_STATE_CHARGING:
        return "Charging";
    case BATTERY_STATE_FULL:
        return "Full";
    case BATTERY_STATE_NOT_CHARGING:
        return "Not charging";
    case BATTERY_STATE_UNKNOWN:
    default:
        return "Unknown";
    }
}

int battery_time_to_full_min(battery_state_t state, int percent, float rate_pct_per_h)
{
    if (state != BATTERY_STATE_CHARGING || percent < 0 || percent > BATTERY_TTF_MAX_PERCENT)
        return -1;
    if (isnan(rate_pct_per_h) || rate_pct_per_h < BATTERY_MIN_CHARGE_RATE)
        return -1;

    float minutes = (float)(100 - percent) * 60.0f / rate_pct_per_h;
    if (minutes > (float)BATTERY_TTF_MAX_MIN)
        return BATTERY_TTF_MAX_MIN;
    if (minutes < 1.0f)
        return 1;
    return (int)(minutes + 0.5f);
}
