idf_component_register(
    SRCS "display_hub.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_lcd driver esp_driver_spi esp_driver_gpio
)
