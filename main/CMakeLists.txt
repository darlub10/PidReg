idf_build_get_property(target IDF_TARGET)

# Define required components
set(requires esp_wifi esp_eth cjson driver nvs_flash esp_netif esp_http_server esp_timer)
if(IDF_VERSION_MAJOR GREATER_EQUAL 6)
    list(APPEND requires
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_ledc
        esp_driver_pcnt
        esp_driver_spi
    )
endif()

# Base sources (always included)
set(SRCS
    "app/temp_reg.c" "platform/http_serv.c" "platform/nvm_param.c" "main.c" "app/app_wdg.c" "app/config_store.c"
    "drivers/relay_control.c"
    "domain/pid_controller.c" "domain/pid_autotune.c" "domain/profile_engine.c" "drivers/temp_measurement.c"
    "app/pid_log.c" "platform/log_ws.c" "presentation/web_pages.c" "presentation/api_handlers.c"
    "platform/wifi.c"
)

# Conditionally add LED control if enabled
if(CONFIG_LED_ENABLE)
    list(APPEND SRCS "drivers/led_control.c")
    message(STATUS "PidReg: LED indicators enabled")
else()
    message(STATUS "PidReg: LED indicators disabled")
endif()

# Conditionally add OLED display if enabled
if(CONFIG_OLED_ENABLE)
    list(APPEND SRCS "hal/hal_display.c" "presentation/app_display.c")
    message(STATUS "PidReg: OLED display enabled")

    # Display controller is fixed to SH1106.
    list(APPEND SRCS "drivers/SH1106_oledDriver.c")
    message(STATUS "PidReg: Using SH1106 OLED display driver")
else()
    message(STATUS "PidReg: OLED display disabled")
endif()

# Conditionally add EC11 encoder driver if enabled (requires OLED for menu)
if(CONFIG_EC11_ENABLE AND CONFIG_OLED_ENABLE)
    list(APPEND SRCS "presentation/app_menu.c" "drivers/EC11_EncoderDriver.c")
    message(STATUS "PidReg: EC11 Rotary Encoder enabled (PCNT hardware mode)")
endif()

# Temperature sensor driver (MAX6675 only)
list(APPEND SRCS "drivers/MAX6675_TempSensor.c")
message(STATUS "PidReg: Using MAX6675 thermocouple sensor")

# Layered folders inside the main component: app (services), domain (pure
# logic), hal (hardware seams), drivers (devices), platform (ESP-IDF/NVS/
# HTTP/WS infrastructure), presentation (web pages/API + OLED menu). All are
# on the include path so existing #include "x.h" names keep working.
set(INC_DIRS "." "app" "domain" "hal" "drivers" "platform" "presentation" "${CMAKE_BINARY_DIR}/generated")
set(PRIV_REQ ${requires})

# Conditionally add led_strip component if LED is enabled
if(CONFIG_LED_ENABLE)
    list(APPEND PRIV_REQ led_strip)
endif()

idf_component_register(
    SRCS ${SRCS}
    INCLUDE_DIRS ${INC_DIRS}
    PRIV_REQUIRES ${PRIV_REQ}
)


target_compile_options(${COMPONENT_LIB} PRIVATE -Werror=unused-variable -Werror=unused-but-set-variable)
