idf_component_register(
    SRCS "ap33772s.cpp"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c esp_timer freertos
)
