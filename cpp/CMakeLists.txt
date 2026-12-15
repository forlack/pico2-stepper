cmake_minimum_required(VERSION 3.13...3.31)
set(PICO_BOARD pico2 CACHE STRING "Board type")
include(pico_sdk_import.cmake)
project(stepper C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(stepper src/main.cpp src/planner.cpp src/merged_packer.cpp
    src/path_planner.cpp motion/path.cpp motion/a2_packer.cpp src/pio_batch_stepper.cpp
    src/xy_stepper.cpp src/machine.cpp src/saved_config.cpp motion/multi_axis.cpp
    motion/gcode.cpp motion/gcode_runner.cpp)
target_include_directories(stepper PRIVATE ${CMAKE_CURRENT_LIST_DIR}/motion ${CMAKE_CURRENT_LIST_DIR}/src)
pico_generate_pio_header(stepper ${CMAKE_CURRENT_LIST_DIR}/src/stepper.pio)
target_compile_options(stepper PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra>)
target_link_libraries(stepper PRIVATE pico_stdlib pico_multicore hardware_pio hardware_dma hardware_irq hardware_sync
    hardware_flash pico_flash)
# Run from RAM. Waiting for flash makes refills slower, and moving code around in
# flash changes how slow.
pico_set_binary_type(stepper copy_to_ram)
pico_enable_stdio_usb(stepper 1)
pico_enable_stdio_uart(stepper 0)
pico_add_extra_outputs(stepper)
