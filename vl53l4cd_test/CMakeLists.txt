# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(VL53L4CD_Test C CXX ASM)

pico_sdk_init()

# shared VL53L4CD driver (also used by scanner_display)
set(VL53L4CD_DIR ${CMAKE_CURRENT_LIST_DIR}/../lib/vl53l4cd)

add_executable(VL53L4CD_Test tof_test.c ${VL53L4CD_DIR}/vl53l4cd.c)
target_include_directories(VL53L4CD_Test PRIVATE ${VL53L4CD_DIR})

target_link_libraries(VL53L4CD_Test
                      pico_stdlib
                      hardware_i2c)

# printf over USB serial (and UART0 on GPIO 0/1). USB also lets picotool
# reboot the board into BOOTSEL without pressing the button.
pico_enable_stdio_usb(VL53L4CD_Test 1)
pico_enable_stdio_uart(VL53L4CD_Test 1)

pico_add_extra_outputs(VL53L4CD_Test)
