idf_component_register(
    SRCS "usbip.c"
    INCLUDE_DIRS "."
    REQUIRES soft_usb_host
    PRIV_REQUIRES lwip esp_timer freertos
)
