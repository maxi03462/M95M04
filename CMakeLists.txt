idf_component_register(
    SRCS "M95M04.c" "M95M04_hal.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_spi esp_timer
)
