# The shared core, from ../../../core. Only plain C++ files: none of the Pico's.
set(CORE ${CMAKE_CURRENT_LIST_DIR}/../../../core)
idf_component_register(
    SRCS "main.cpp" "net.cpp"
         "${CORE}/control/controller.cpp" "${CORE}/control/timer_stepper.cpp" "${CORE}/control/protocol.cpp"
         "${CORE}/motion/gcode.cpp" "${CORE}/motion/gcode_runner.cpp" "${CORE}/motion/multi_axis.cpp"
         "${CORE}/motion/path.cpp" "${CORE}/motion/a2_packer.cpp" "${CORE}/motion/wall_plotter.cpp"
         "${CORE}/machine/machine.cpp" "${CORE}/machine/saved_config.cpp"
    INCLUDE_DIRS "." "${CORE}/control" "${CORE}/motion" "${CORE}/machine"
    REQUIRES esp_driver_gpio esp_driver_gptimer esp_driver_ledc esp_driver_uart esp_timer nvs_flash
             esp_wifi esp_netif esp_event esp_http_server lwip)
# Room for 3 axes (2 used) and 256 planned moves: the planner needs about 64 KB of RAM. (2 would
# save 12 KB, but LookAhead<2> has the Pico's own move type: not yet.)
target_compile_definitions(${COMPONENT_LIB} PRIVATE MOTION_AXES=3 MOTION_QUEUE=256)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wno-missing-field-initializers)
# The G-code maths is float, and must give gcode.py's bits: no fused multiply-adds (madd.s).
set_source_files_properties("${CORE}/motion/gcode.cpp" "${CORE}/motion/wall_plotter.cpp"
    PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
