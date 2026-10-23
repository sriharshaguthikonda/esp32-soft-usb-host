idf_component_register(
    SRCS "app_main.c" "netlog.c" "ota.c" "panicrec.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        soft_usb_host usbip_server
        esp_wifi nvs_flash esp_netif esp_event esp_http_server app_update esp_timer lwip esp_system
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-function)
# the panic report is written to RTC memory (panicrec.c)
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")
