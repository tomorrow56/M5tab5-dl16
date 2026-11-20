idf_component_register(
    SRCS "dl16_usb.c"
    INCLUDE_DIRS "include"
    REQUIRES usb m5stack_tab5 protocol freertos esp_common
)
