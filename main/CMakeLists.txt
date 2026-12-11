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
        wpa_supplicant  # esp_wnm.h: 802.11v BSS transition queries when roaming
        # Firmware upload (ota_update.cpp)
        app_update
        esp_app_format
        bootloader_support
        # Last crash summary for Home Assistant (crash_report.cpp)
        espcoredump
        esp_partition
        # Data-collection server link (collector_link.cpp)
        json
        mbedtls
        esp_websocket_client

        # Third-party libs
        esp-tflite-micro
        esp-bno08x-sh2
)

# Status LED backend (LP5813 custom PCB / OMGS3 onboard LED / GPIO PWM / none), its options,
# and the haptic motor GPIO are configured in main/Kconfig.projbuild
# (idf.py menuconfig -> "Magic Wand Hardware"); defaults live in sdkconfig.defaults.

# Relax warnings for TFLM and third-party headers
target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-maybe-uninitialized
    -Wno-missing-field-initializers
    -Wno-error=sign-compare
    -Wno-error=double-promotion
    -Wno-type-limits
)
