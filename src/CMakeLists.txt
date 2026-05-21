idf_component_register(
    SRCS
        # App-layer sources only. Core sources (harp_core, harp_c_app,
        # harp_synchronizer, core_registers) are compiled by the harp.core.esp32
        # dependency declared in idf_component.yml.
        main.cpp
        bb_statusLED.cpp
        app_statusLED.cpp
        bb_loadcell.cpp
        app_loadcell.cpp
        app_door.cpp
        bb_door.cpp
    INCLUDE_DIRS
        ${CMAKE_CURRENT_SOURCE_DIR}/../inc
    REQUIRES
        driver        # uart_driver_install, uart_param_config, etc.
        esp_timer     # esp_timer_get_time()
        esp_system    # esp_restart(), esp_efuse_mac_get_default()
        tinyusb       # TinyUSB stack (espressif/esp_tinyusb managed component)
        led_strip     # Adafruit NeoPixel library (espressif/led_strip managed component)
        harp          # harp.core.esp32 core component (git dependency)
        )

# # ESP-IDF adds -Wno-old-style-declaration (C-only) to all compile units including
# # C++, and -fuse-cxa-atexit (C++-only) to all units including C. With -Werror these
# # become fatal. Suppress -Werror per language to work around this.
target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-Wno-error>
)
set_source_files_properties(usb_descriptors.c PROPERTIES
    COMPILE_FLAGS "-Wno-error"
)
