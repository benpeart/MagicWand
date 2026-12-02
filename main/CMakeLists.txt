file(GLOB_RECURSE SRCS
    "*.c"
    "*.cc"
    "*.cpp"
)

idf_component_register(
    SRCS ${SRCS}
    INCLUDE_DIRS "."

    PRIV_REQUIRES
        # Core ESP-IDF subsystems
        esp_wifi
        esp_event
        esp_netif
        esp_http_server
        esp_pm
        mqtt
        nvs_flash
        esp_timer
        driver
        spi_flash

        # Third-party libs
        esp-tflite-micro
        esp32_BNO08x
)

# Define external tip LED GPIO numbers here once wired (leave unset for logical-only mode;
# the OMGS3 onboard WS2812B power rail IO34 is always gated LOW to eliminate sleep leakage):
#   WAND_LED_R_GPIO=GPIO_NUM_...
#   WAND_LED_G_GPIO=GPIO_NUM_...
#   WAND_LED_B_GPIO=GPIO_NUM_...
#   WAND_LED_PWR_GPIO=GPIO_NUM_...

# Relax warnings for TFLM and third-party headers
target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-maybe-uninitialized
    -Wno-missing-field-initializers
    -Wno-error=sign-compare
    -Wno-error=double-promotion
    -Wno-type-limits
)
