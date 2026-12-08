# Set minimum required version of CMake
cmake_minimum_required(VERSION 3.12)

# Set board type because we are building for Pico W
set(PICO_BOARD pico_w)

# Include build functions from Pico SDK
#include(pico_sdk_import.cmake)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

# Set name of project (as PROJECT_NAME) and C/C++ standards
project(PillDispenser C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Creates a pico-sdk subdirectory in our project for the libraries
pico_sdk_init()

add_compile_options(-Wall
        -Wno-format          # int != int32_t as far as the compiler is concerned because gcc has int32_t as long int
        -Wno-unused-function # we have some for the docs that aren't called
        -Wno-maybe-uninitialized
)

# Tell CMake where to find the executable source file
add_executable(${PROJECT_NAME}
        dispenser_controller.c
        dispenser_board.c
        dispenser_board.c
)

target_compile_definitions(${PROJECT_NAME} PRIVATE PILL_DISPENSER_ENABLE_EEPROM)

option(PILL_DISPENSER_ENABLE_LORA "Enable LoRaWAN for the bench demo" ON)
if(PILL_DISPENSER_ENABLE_LORA)
    set(app_key "$ENV{PILL_DISPENSER_LORA_APP_KEY}")
    string(LENGTH "${app_key}" app_key_length)
    if(NOT app_key_length EQUAL 32 OR NOT app_key MATCHES "^[0-9A-Fa-f]+$")
        message(FATAL_ERROR "Set PILL_DISPENSER_LORA_APP_KEY to the provisioned 32-digit hex key")
    endif()

    target_sources(${PROJECT_NAME} PRIVATE lora_telemetry.c)
    target_link_libraries(${PROJECT_NAME} hardware_uart)
    target_compile_definitions(${PROJECT_NAME} PRIVATE
            PILL_DISPENSER_ENABLE_LORA
            "PILL_DISPENSER_LORA_APP_KEY=\"${app_key}\""
    )
endif()

# Allow headers in the project root (such as lora_telemetry.h) to be included directly
target_include_directories(${PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

# The course programs the ELF using SWD and OpenOCD.
set(PICO_NO_UF2 ON)
pico_add_extra_outputs(${PROJECT_NAME})

# Link to pico_stdlib and hardware libraries
target_link_libraries(${PROJECT_NAME}
        pico_stdlib
        hardware_pwm
        hardware_gpio
        hardware_i2c
)

# Disable usb output, enable uart output
pico_enable_stdio_usb(${PROJECT_NAME} 0)
pico_enable_stdio_uart(${PROJECT_NAME} 1)