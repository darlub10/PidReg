# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.18)

set(PIDREG_WIFI_MODE "AP")
set(PIDREG_WIFI_SSID "")
set(PIDREG_WIFI_PASSWORD "")
set(PIDREG_ENV_FILE "${CMAKE_CURRENT_LIST_DIR}/.env")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${PIDREG_ENV_FILE}")

if(EXISTS "${PIDREG_ENV_FILE}")
    file(READ "${PIDREG_ENV_FILE}" PIDREG_ENV_CONTENT)
    foreach(PIDREG_ENV_KEY WIFI_MODE WIFI_SSID WIFI_PASSWORD)
        string(REGEX MATCH "(^|\n)[ \t]*${PIDREG_ENV_KEY}[ \t]*=[ \t]*([^\r\n]*)"
               PIDREG_ENV_MATCH "${PIDREG_ENV_CONTENT}")
        if(NOT PIDREG_ENV_MATCH STREQUAL "")
            set(PIDREG_ENV_VALUE "${CMAKE_MATCH_2}")
            string(STRIP "${PIDREG_ENV_VALUE}" PIDREG_ENV_VALUE)
            if(PIDREG_ENV_VALUE MATCHES "^\"(.*)\"$")
                set(PIDREG_ENV_VALUE "${CMAKE_MATCH_1}")
            elseif(PIDREG_ENV_VALUE MATCHES "^'(.*)'$")
                set(PIDREG_ENV_VALUE "${CMAKE_MATCH_1}")
            endif()
            set(PIDREG_${PIDREG_ENV_KEY} "${PIDREG_ENV_VALUE}")
        endif()
    endforeach()
endif()

string(TOUPPER "${PIDREG_WIFI_MODE}" PIDREG_WIFI_MODE)
if(NOT PIDREG_WIFI_MODE STREQUAL "AP" AND NOT PIDREG_WIFI_MODE STREQUAL "STA")
    message(WARNING "WIFI_MODE must be AP or STA; using AP defaults")
    set(PIDREG_WIFI_MODE "AP")
    set(PIDREG_WIFI_SSID "")
    set(PIDREG_WIFI_PASSWORD "")
endif()

if(PIDREG_WIFI_MODE STREQUAL "STA")
    if(PIDREG_WIFI_SSID STREQUAL "" OR
       PIDREG_WIFI_SSID MATCHES "YOUR_WIFI" OR
       PIDREG_WIFI_PASSWORD MATCHES "YOUR_WIFI")
        message(WARNING "WIFI_SSID or WIFI_PASSWORD is missing or still a placeholder; using AP defaults")
        set(PIDREG_WIFI_MODE "AP")
        set(PIDREG_WIFI_SSID "")
        set(PIDREG_WIFI_PASSWORD "")
    else()
        string(LENGTH "${PIDREG_WIFI_SSID}" PIDREG_WIFI_SSID_LENGTH)
        string(LENGTH "${PIDREG_WIFI_PASSWORD}" PIDREG_WIFI_PASSWORD_LENGTH)
        if(PIDREG_WIFI_SSID_LENGTH GREATER 32 OR PIDREG_WIFI_PASSWORD_LENGTH GREATER 63 OR
           (PIDREG_WIFI_PASSWORD_LENGTH GREATER 0 AND PIDREG_WIFI_PASSWORD_LENGTH LESS 8))
            message(FATAL_ERROR "Wi-Fi SSID must be at most 32 characters and password must be empty or 8-63 characters")
        endif()
    endif()
endif()

string(HEX "${PIDREG_WIFI_SSID}" PIDREG_WIFI_SSID_HEX)
string(HEX "${PIDREG_WIFI_PASSWORD}" PIDREG_WIFI_PASSWORD_HEX)
foreach(PIDREG_VALUE_NAME WIFI_SSID WIFI_PASSWORD)
    set(PIDREG_HEX_VALUE "${PIDREG_${PIDREG_VALUE_NAME}_HEX}")
    string(LENGTH "${PIDREG_HEX_VALUE}" PIDREG_HEX_LENGTH)
    set(PIDREG_BYTE_LIST "0")
    if(PIDREG_HEX_LENGTH GREATER 0)
        math(EXPR PIDREG_LAST_BYTE "${PIDREG_HEX_LENGTH} - 2")
        set(PIDREG_BYTE_LIST "")
        foreach(PIDREG_BYTE_INDEX RANGE 0 ${PIDREG_LAST_BYTE} 2)
            string(SUBSTRING "${PIDREG_HEX_VALUE}" ${PIDREG_BYTE_INDEX} 2 PIDREG_BYTE)
            if(PIDREG_BYTE_LIST STREQUAL "")
                set(PIDREG_BYTE_LIST "0x${PIDREG_BYTE}")
            else()
                string(APPEND PIDREG_BYTE_LIST ", 0x${PIDREG_BYTE}")
            endif()
        endforeach()
        string(APPEND PIDREG_BYTE_LIST ", 0")
    endif()
    set(PIDREG_${PIDREG_VALUE_NAME}_BYTES "${PIDREG_BYTE_LIST}")
endforeach()
set(PIDREG_WIFI_MODE_STA 0)
if(PIDREG_WIFI_MODE STREQUAL "STA")
    set(PIDREG_WIFI_MODE_STA 1)
endif()

file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/generated")
configure_file(
    "${CMAKE_CURRENT_LIST_DIR}/main/platform/wifi_build_config.h.in"
    "${CMAKE_BINARY_DIR}/generated/wifi_build_config.h"
    @ONLY
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# "Trim" the build. Include the minimal set of components, main, and anything it depends on.
idf_build_set_property(MINIMAL_BUILD ON)
project(PidReg)
