idf_component_register(
    SRCS "main.c" "capture_store.c" "capture_engine.c"
         "capture_storage.c" "uart_decode.c" "i2c_decode.c"
         "spi_decode.c" "usb_pd_decode.c" "ui.c"
    INCLUDE_DIRS "."
    REQUIRES dl16_usb protocol m5stack_tab5 lvgl
    PRIV_REQUIRES esp_psram esp_timer heap freertos esp_common
)
