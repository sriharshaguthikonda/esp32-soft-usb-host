idf_component_register(
    SRCS
        "usb_phy.c"
        "usb_line.c"
        "usb_host.c"
        "uh_console.c"
        "trace.c"
        "selftest.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_rmt esp_hw_support esp_timer esp_rom hal soc
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-function)
if(NOT CONFIG_IDF_TARGET_ESP32C3)
    message(WARNING "soft_usb_host is only tested on ESP32-C3 (GPSPI2 + the native USB pins)")
endif()
