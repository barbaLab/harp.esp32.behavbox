idf_component_register(
    SRC_DIRS "."
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio
    PRIV_REQUIRES
        esp_timer
)