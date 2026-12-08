cmake_minimum_required(VERSION 3.12)

set(PICO_BOARD pico_w)
set(PICO_NO_PICOTOOL ON)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(PillsBoardTester C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

set(app_key "$ENV{PILL_DISPENSER_LORA_APP_KEY}")
string(LENGTH "${app_key}" app_key_length)
if(NOT app_key_length EQUAL 32 OR NOT app_key MATCHES "^[0-9A-Fa-f]+$")
    message(FATAL_ERROR "Set PILL_DISPENSER_LORA_APP_KEY locally to the assigned 32-digit hex key")
endif()

set(project_root "${CMAKE_CURRENT_LIST_DIR}/../..")
add_executable(PillsBoardTester
    "${project_root}/dispenser_controller.c"
    "${project_root}/lora_telemetry.c"
    board_test.c
)
target_include_directories(PillsBoardTester PRIVATE "${CMAKE_CURRENT_LIST_DIR}" "${project_root}")
target_compile_definitions(PillsBoardTester PRIVATE
    PILL_DISPENSER_ENABLE_LORA
    "PILL_DISPENSER_LORA_APP_KEY=\"${app_key}\""
)
target_compile_options(PillsBoardTester PRIVATE -Wall -Wextra -Werror)
target_link_libraries(PillsBoardTester PRIVATE pico_stdlib hardware_gpio hardware_uart)
pico_enable_stdio_usb(PillsBoardTester 1)
pico_enable_stdio_uart(PillsBoardTester 1)
pico_add_extra_outputs(PillsBoardTester)
