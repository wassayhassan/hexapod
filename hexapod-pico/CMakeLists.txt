cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(hexapod C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

if(DEFINED ENV{PIMORONI_PICO_PATH})
    set(PIMORONI_PICO_PATH $ENV{PIMORONI_PICO_PATH})
else()
    set(PIMORONI_PICO_PATH ${CMAKE_CURRENT_LIST_DIR}/../pimoroni-pico)
endif()
message("Using PIMORONI_PICO_PATH: ${PIMORONI_PICO_PATH}")

include(${PIMORONI_PICO_PATH}/pimoroni_pico_import.cmake)

add_executable(hexapod hexapod.cpp)

# The servo2040 board library brings in its own dependencies (servo,
# analog, analogmux, pwm, ws2812/plasma, button, led...). Including ITS
# cmake is the cleanest way to get them all wired correctly.
include(${PIMORONI_PICO_PATH}/libraries/servo2040/servo2040.cmake)

# servo2040.cmake does not pull these in as link targets, so include
# their driver cmakes explicitly (creates the analog/analogmux targets).
include(${PIMORONI_PICO_PATH}/drivers/analog/analog.cmake)
include(${PIMORONI_PICO_PATH}/drivers/analogmux/analogmux.cmake)

# Belt-and-suspenders: add the driver/library roots so every sibling
# header (ws2812.hpp etc.) resolves regardless of nesting.
target_include_directories(hexapod PRIVATE
    ${PIMORONI_PICO_PATH}
    ${PIMORONI_PICO_PATH}/drivers
    ${PIMORONI_PICO_PATH}/libraries
    ${PIMORONI_PICO_PATH}/libraries/servo2040
    ${PIMORONI_PICO_PATH}/drivers/servo
    ${PIMORONI_PICO_PATH}/drivers/analog
    ${PIMORONI_PICO_PATH}/drivers/analogmux
    ${PIMORONI_PICO_PATH}/drivers/pwm
    ${PIMORONI_PICO_PATH}/drivers/plasma
)

target_link_libraries(hexapod
    pico_stdlib
    pico_multicore
    hardware_pio
    hardware_uart
    hardware_adc
    servo2040          # board library; pulls servo/pwm/plasma
    analog             # Analog::read_current / read_voltage
    analogmux          # AnalogMux::select / ctor
)

pico_enable_stdio_usb(hexapod 1)
pico_enable_stdio_uart(hexapod 0)

pico_add_extra_outputs(hexapod)
