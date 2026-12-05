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
# RP2350 only -- the double-buffered VGA driver needs ~307 kB of RAM
set(PICO_BOARD pico2 CACHE STRING "Board type")

# cmake version
cmake_minimum_required(VERSION 3.13)

# include the sdk.cmake file
include(pico_sdk_import.cmake)

# give the project a name (anything you want)
project(ToF_3D_Scanner C CXX ASM)

# initialize the sdk
pico_sdk_init()

add_executable(ToF_3D_Scanner)

target_compile_options(ToF_3D_Scanner PRIVATE -O2)

# must match with pio filename and executable name from above
pico_generate_pio_header(ToF_3D_Scanner ${CMAKE_CURRENT_LIST_DIR}/VGA/hsync.pio)
pico_generate_pio_header(ToF_3D_Scanner ${CMAKE_CURRENT_LIST_DIR}/VGA/vsync.pio)
pico_generate_pio_header(ToF_3D_Scanner ${CMAKE_CURRENT_LIST_DIR}/VGA/rgb.pio)

# shared VL53L4CD driver (also used by vl53l4cd_test)
set(VL53L4CD_DIR ${CMAKE_CURRENT_LIST_DIR}/../lib/vl53l4cd)

# must match with executable name and source file names
target_sources(ToF_3D_Scanner PRIVATE
               scanner.c
               tof_sensor.c
               turntable.c
               carriage.c
               VGA/vga16_graphics_v3.c
               ${VL53L4CD_DIR}/vl53l4cd.c)
target_include_directories(ToF_3D_Scanner PRIVATE ${VL53L4CD_DIR})

# printf/getchar go to USB serial (ToF stream); UART0 stays the display
# command console. USB also lets picotool reboot the board for flashing.
pico_enable_stdio_usb(ToF_3D_Scanner 1)
pico_enable_stdio_uart(ToF_3D_Scanner 1)

# must match with executable name
target_link_libraries(  ToF_3D_Scanner
                        PRIVATE
                        pico_stdlib
                        pico_divider
                        pico_multicore
                        pico_sync
                        pico_bootsel_via_double_reset
                        hardware_sync
                        hardware_i2c
                        hardware_pwm
                        hardware_pio
                        hardware_dma
                        hardware_adc
                        hardware_irq
                        hardware_clocks
                        hardware_pll)

# must match with executable name
pico_add_extra_outputs(ToF_3D_Scanner)
