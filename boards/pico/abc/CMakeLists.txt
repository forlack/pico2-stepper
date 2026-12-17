cmake_minimum_required(VERSION 3.13...3.31)
set(PICO_BOARD pico2 CACHE STRING "Board type")
include(pico_sdk_import.cmake)
project(abc_bench C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

add_executable(abc_bench main.cpp motion.cpp ../../../core/motion/path.cpp ../../../core/motion/a2_packer.cpp)
target_include_directories(abc_bench PRIVATE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/../src ${CMAKE_CURRENT_LIST_DIR}/../../../core/motion)
pico_generate_pio_header(abc_bench ${CMAKE_CURRENT_LIST_DIR}/abc.pio)
target_compile_options(abc_bench PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-Wall -Wextra>)
target_link_libraries(abc_bench PRIVATE pico_stdlib pico_multicore hardware_pio hardware_dma hardware_irq hardware_exception hardware_sync)
# Run from RAM. Otherwise flash cache misses change the CPU results whenever the
# code moves, which would make comparisons unfair.
pico_set_binary_type(abc_bench copy_to_ram)
pico_enable_stdio_usb(abc_bench 1)
pico_enable_stdio_uart(abc_bench 0)
pico_add_extra_outputs(abc_bench)
