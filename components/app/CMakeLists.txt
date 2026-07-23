idf_component_register(
    SRC_DIRS "."
    INCLUDE_DIRS "include"
    PRIV_REQUIRES
        harp_core_esp32
        localizer
        servo
        status_led
)