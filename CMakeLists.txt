set(SPWM_SRCS
    "src/spwm_chip_specs.cpp"
    "src/spwm_profiles.cpp"
    "src/spwm_encoder.cpp"
    "src/spwm_matrix.cpp"
    "src/spwm_register_finder.cpp"
)

if(IDF_TARGET STREQUAL "esp32s3")
    list(APPEND SPWM_SRCS "src/hal/spwm_hal_s3_lcd_cam.cpp")
elseif(IDF_TARGET STREQUAL "esp32p4")
    list(APPEND SPWM_SRCS "src/hal/spwm_hal_p4_parlio.cpp")
elseif(IDF_TARGET STREQUAL "esp32s2")
    list(APPEND SPWM_SRCS "src/hal/spwm_hal_s2_i2s.cpp")
elseif(IDF_TARGET STREQUAL "esp32")
    list(APPEND SPWM_SRCS "src/hal/spwm_hal_esp32_i2s.cpp")
endif()

idf_component_register(
    SRCS ${SPWM_SRCS}
    INCLUDE_DIRS "include"
    REQUIRES driver esp_timer esp_hw_support esp_mm nvs_flash
)
