#include "battery_fg.h"
#include <math.h>

#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "battery_fg";

// OMGS3 fixed onboard wiring (verified from schematic-omgs3.pdf & pins_arduino.h)
#define OMGS3_I2C_SDA_GPIO        GPIO_NUM_8
#define OMGS3_I2C_SCL_GPIO        GPIO_NUM_9
#define OMGS3_VBUS_SENSE_GPIO     GPIO_NUM_33

#define MAX17048_I2C_ADDR         0x36
#define MAX17048_I2C_FREQ_HZ      100000
#define MAX17048_XFER_TIMEOUT_MS  50

// MAX17048 16-bit big-endian registers
#define MAX17048_REG_VCELL        0x02 // 78.125 uV / LSB
#define MAX17048_REG_SOC          0x04 // MSB = integer %, LSB = 1/256 %
#define MAX17048_REG_VERSION      0x08 // IC production version
#define MAX17048_REG_HIBRT        0x0A // Hibernate thresholds (ActThr:HibThr)
#define MAX17048_REG_CRATE        0x16 // Signed charge rate, 0.208 %/hr per LSB

// HIBRT = 0x8030 is the MAX17048 power-on default (auto-hibernate after the cell
// voltage has been quiet for ~6 min). 0xFFFF forces hibernate immediately (3 uA
// instead of 23 uA) while still fuel-gauging, used just before deep sleep.
#define MAX17048_HIBRT_AUTO       0x8030
#define MAX17048_HIBRT_ALWAYS     0xFFFF

static i2c_master_bus_handle_t s_bus_hdl = NULL;
static i2c_master_dev_handle_t s_dev_hdl = NULL;
static SemaphoreHandle_t s_fg_lock = NULL;
static bool s_fg_present = false;
static bool s_initialized = false;

static esp_err_t max17048_read_u16(uint8_t reg, uint16_t *out_val)
{
    if (!s_dev_hdl || !out_val)
        return ESP_ERR_INVALID_STATE;

    uint8_t rx[2] = {0, 0};
    esp_err_t err = i2c_master_transmit_receive(
        s_dev_hdl, &reg, 1, rx, sizeof(rx), MAX17048_XFER_TIMEOUT_MS);
    if (err != ESP_OK)
        return err;

    *out_val = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    return ESP_OK;
}

static esp_err_t max17048_write_u16(uint8_t reg, uint16_t val)
{
    if (!s_dev_hdl)
        return ESP_ERR_INVALID_STATE;

    const uint8_t tx[3] = {reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF)};
    return i2c_master_transmit(s_dev_hdl, tx, sizeof(tx), MAX17048_XFER_TIMEOUT_MS);
}

// USB power sense on IO33 (external divider + pull-down on the OMGS3). Kept
// separate from the fuel gauge so USB power can be read before anything else
// starts (usb_log decides whether to log at all), without I2C or log output.
static void vbus_sense_init(void)
{
    static bool s_vbus_ready = false;
    if (s_vbus_ready)
        return;
    gpio_config_t vbus_cfg = {};
    vbus_cfg.pin_bit_mask = (1ULL << OMGS3_VBUS_SENSE_GPIO);
    vbus_cfg.mode = GPIO_MODE_INPUT;
    vbus_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    vbus_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    vbus_cfg.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&vbus_cfg);
    s_vbus_ready = true;
}

esp_err_t battery_fg_init(void)
{
    if (s_initialized)
        return s_fg_present ? ESP_OK : ESP_ERR_NOT_FOUND;

    s_fg_lock = xSemaphoreCreateMutex();
    configASSERT(s_fg_lock != NULL);

    vbus_sense_init();

    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = I2C_NUM_0;
    bus_cfg.sda_io_num = OMGS3_I2C_SDA_GPIO;
    bus_cfg.scl_io_num = OMGS3_I2C_SCL_GPIO;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = false; // OMGS3 has external 10k pull-ups R5/R6

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus_hdl);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "i2c_new_master_bus(SDA=%d, SCL=%d) failed: %s",
                 (int)OMGS3_I2C_SDA_GPIO, (int)OMGS3_I2C_SCL_GPIO, esp_err_to_name(err));
        s_initialized = true;
        return err;
    }

    err = i2c_master_probe(s_bus_hdl, MAX17048_I2C_ADDR, MAX17048_XFER_TIMEOUT_MS);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "MAX17048 not found at 0x%02X on IO%d/IO%d (%s)",
                 MAX17048_I2C_ADDR, (int)OMGS3_I2C_SDA_GPIO, (int)OMGS3_I2C_SCL_GPIO,
                 esp_err_to_name(err));
        s_initialized = true;
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = MAX17048_I2C_ADDR;
    dev_cfg.scl_speed_hz = MAX17048_I2C_FREQ_HZ;

    err = i2c_master_bus_add_device(s_bus_hdl, &dev_cfg, &s_dev_hdl);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register MAX17048 I2C device: %s", esp_err_to_name(err));
        s_initialized = true;
        return err;
    }

    s_fg_present = true;
    s_initialized = true;

    // Restore default auto-hibernate after a deep sleep forced HIBRT = 0xFFFF,
    // so the gauge tracks actively while the wand is awake.
    err = max17048_write_u16(MAX17048_REG_HIBRT, MAX17048_HIBRT_AUTO);
    if (err != ESP_OK)
        ESP_LOGW(TAG, "Failed to restore MAX17048 HIBRT: %s", esp_err_to_name(err));

    uint16_t ver = 0;
    if (max17048_read_u16(MAX17048_REG_VERSION, &ver) == ESP_OK)
    {
        int pct = battery_fg_read_percent();
        float v = battery_fg_read_voltage();
        ESP_LOGI(TAG, "MAX17048 initialized (ver=0x%04X, SOC=%d%%, V=%.3fV, VBUS=%d)",
                 ver, pct, v, (int)battery_fg_is_vbus_present());
    }

    return ESP_OK;
}

int battery_fg_read_percent(void)
{
    if (!s_initialized)
        battery_fg_init();
    if (!s_fg_present || !s_fg_lock)
        return -1;

    uint16_t raw = 0;
    xSemaphoreTake(s_fg_lock, portMAX_DELAY);
    esp_err_t err = max17048_read_u16(MAX17048_REG_SOC, &raw);
    xSemaphoreGive(s_fg_lock);

    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Failed to read MAX17048 SOC: %s", esp_err_to_name(err));
        return -1;
    }

    // MAX17048 SOC is Q8.8 fixed point (high byte = integer %, low byte = 1/256 %)
    // Round to nearest integer and clamp to [0, 100] (MAX17048 can briefly report 101-105% on fresh charge).
    int pct = (int)((raw + 128u) >> 8);
    if (pct < 0)
        pct = 0;
    if (pct > 100)
        pct = 100;
    return pct;
}

bool battery_fg_read_raw(uint16_t *soc, uint16_t *vcell)
{
    if (!s_initialized)
        battery_fg_init();
    if (!s_fg_present || !s_fg_lock || !soc || !vcell)
        return false;

    xSemaphoreTake(s_fg_lock, portMAX_DELAY);
    esp_err_t err = max17048_read_u16(MAX17048_REG_SOC, soc);
    if (err == ESP_OK)
        err = max17048_read_u16(MAX17048_REG_VCELL, vcell);
    xSemaphoreGive(s_fg_lock);
    return err == ESP_OK;
}

float battery_fg_read_voltage(void)
{
    if (!s_initialized)
        battery_fg_init();
    if (!s_fg_present || !s_fg_lock)
        return -1.0f;

    uint16_t raw = 0;
    xSemaphoreTake(s_fg_lock, portMAX_DELAY);
    esp_err_t err = max17048_read_u16(MAX17048_REG_VCELL, &raw);
    xSemaphoreGive(s_fg_lock);

    if (err != ESP_OK)
        return -1.0f;

    return (float)raw * 78.125e-6f;
}

float battery_fg_read_charge_rate(void)
{
    if (!s_initialized)
        battery_fg_init();
    if (!s_fg_present || !s_fg_lock)
        return NAN;

    uint16_t raw = 0;
    xSemaphoreTake(s_fg_lock, portMAX_DELAY);
    esp_err_t err = max17048_read_u16(MAX17048_REG_CRATE, &raw);
    xSemaphoreGive(s_fg_lock);

    if (err != ESP_OK)
        return NAN;

    return (float)(int16_t)raw * 0.208f;
}

bool battery_fg_is_vbus_present(void)
{
    vbus_sense_init();
    return gpio_get_level(OMGS3_VBUS_SENSE_GPIO) != 0;
}

// The fuel gauge owns the OMGS3's only I2C bus; other chips (the LP5813) share it
// through this rather than creating a second driver instance on the same pins.
i2c_master_bus_handle_t battery_fg_get_i2c_bus(void)
{
    if (!s_initialized)
        battery_fg_init();
    return s_bus_hdl; // May be non-NULL even if the MAX17048 itself was not found
}

void battery_fg_prepare_deep_sleep(void)
{
    if (!s_fg_present || !s_fg_lock)
        return;

    xSemaphoreTake(s_fg_lock, portMAX_DELAY);
    esp_err_t err = max17048_write_u16(MAX17048_REG_HIBRT, MAX17048_HIBRT_ALWAYS);
    xSemaphoreGive(s_fg_lock);

    if (err != ESP_OK)
        ESP_LOGW(TAG, "Failed to force MAX17048 hibernate: %s", esp_err_to_name(err));
}
