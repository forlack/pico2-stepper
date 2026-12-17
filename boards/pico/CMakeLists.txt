cmake_minimum_required(VERSION 3.13...3.31)
set(PICO_BOARD pico2 CACHE STRING "Board type")
include(pico_sdk_import.cmake)
project(stepper C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

# The shared core lives in ../../core.
set(CORE ${CMAKE_CURRENT_LIST_DIR}/../../core)
add_executable(stepper src/main.cpp src/planner.cpp src/merged_packer.cpp
    src/path_planner.cpp ${CORE}/motion/path.cpp ${CORE}/motion/a2_packer.cpp src/pio_batch_stepper.cpp
    src/xy_stepper.cpp ${CORE}/machine/machine.cpp ${CORE}/machine/saved_config.cpp ${CORE}/motion/multi_axis.cpp
    ${CORE}/motion/gcode.cpp ${CORE}/motion/gcode_runner.cpp ${CORE}/motion/wall_plotter.cpp)
target_include_directories(stepper PRIVATE ${CORE}/motion ${CORE}/machine ${CMAKE_CURRENT_LIST_DIR}/src)
pico_generate_pio_header(stepper ${CMAKE_CURRENT_LIST_DIR}/src/stepper.pio)
target_compile_options(stepper PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra>)
# The G-code maths is float, and must give gcode.py's bits: no fused multiply-adds.
set_source_files_properties(${CORE}/motion/gcode.cpp ${CORE}/motion/wall_plotter.cpp
    PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
target_link_libraries(stepper PRIVATE pico_stdlib pico_multicore hardware_pio hardware_dma hardware_irq hardware_sync
    hardware_flash pico_flash)
# Run from RAM. Waiting for flash makes refills slower, and moving code around in
# flash changes how slow.
pico_set_binary_type(stepper copy_to_ram)
pico_enable_stdio_usb(stepper 1)
pico_enable_stdio_uart(stepper 0)
pico_add_extra_outputs(stepper)
