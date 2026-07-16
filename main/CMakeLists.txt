idf_component_register(
    SRCS
        "main.c"
        "ble_keyboard.c"
        "keyboard_matrix.c"
        "mic_i2s.c"
        "rgb_status.c"
        "usb_audio.c"
        "usb_keyboard.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_gpio
        esp_driver_i2s
        esp_driver_rmt
        esp_timer
        esp_hid
        bt
        nvs_flash
        esp_tinyusb
        efuse
)

idf_build_get_property(build_components BUILD_COMPONENTS)

if(espressif__tinyusb IN_LIST build_components)
    idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
    target_include_directories(${tusb_lib} BEFORE PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
endif()

if(tinyusb IN_LIST build_components)
    idf_component_get_property(tusb_lib tinyusb COMPONENT_LIB)
    target_include_directories(${tusb_lib} BEFORE PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
endif()

if(espressif__esp_tinyusb IN_LIST build_components)
    idf_component_get_property(esp_tinyusb_lib espressif__esp_tinyusb COMPONENT_LIB)
    target_include_directories(${esp_tinyusb_lib} BEFORE PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
endif()
