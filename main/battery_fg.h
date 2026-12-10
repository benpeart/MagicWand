#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

// =========================================================================
// OMGS3 Onboard MAX17048G+T10 LiPo Fuel Gauge Driver (I2C)
//
// Hardware (verified from OMGS3 schematic P1):
//   - I2C SDA : GPIO 8 (onboard 10 kOhm pull-up R5 to 3.3V)
//   - I2C SCL : GPIO 9 (onboard 10 kOhm pull-up R6 to 3.3V)
//   - Address : 0x36 (7-bit)
//   - VBUS    : GPIO 33 (HIGH when 5V USB power is present)
// =========================================================================

// Initializes the OMGS3 I2C master bus (IO8/IO9) and probes MAX17048 (0x36).
// Safe to call multiple times; returns ESP_OK on success or ESP_ERR_NOT_FOUND
// if the fuel gauge does not ACK (e.g., running on a non-OMGS3 dev board).
esp_err_t battery_fg_init(void);

// Reads integer battery state-of-charge clamped to [0, 100].
// Returns -1 if the fuel gauge is not present or the I2C read fails.
int battery_fg_read_percent(void);

// Reads cell voltage in volts (78.125 uV / LSB). Returns -1.0f on failure.
float battery_fg_read_voltage(void);

// Raw SOC (1/256 %, unclamped) and VCELL (78.125 uV / LSB) registers, for the
// power log, which needs the full resolution. False on failure.
bool battery_fg_read_raw(uint16_t *soc, uint16_t *vcell);

// Charge (+) or discharge (-) rate in %/hour from the MAX17048 CRATE register,
// for Home Assistant diagnostics (battery health, standby drain). NAN on failure.
float battery_fg_read_charge_rate(void);

// Returns true if 5V VBUS (USB charging/power) is detected on OMGS3 IO33.
// Works before battery_fg_init() and never logs (usb_log reads it first).
bool battery_fg_is_vbus_present(void);

// Returns the shared OMGS3 I2C master bus (IO8/IO9, 10 kOhm onboard pull-ups),
// initializing it if needed, so other devices (e.g. the LP5813 LED driver) can
// attach to it. Returns NULL if the bus could not be created.
i2c_master_bus_handle_t battery_fg_get_i2c_bus(void);

// Forces the MAX17048 into hibernate (HIBRT = 0xFFFF: 3 uA, still fuel-gauging)
// just before ESP32-S3 deep sleep. battery_fg_init() restores auto-hibernate.
void battery_fg_prepare_deep_sleep(void);

#ifdef __cplusplus
}
#endif
