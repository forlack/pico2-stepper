# The shared core, from ../../cpp. Only plain C++ files: none of the Pico's.
set(CPP ${CMAKE_CURRENT_LIST_DIR}/../../cpp)
idf_component_register(
    SRCS "main.cpp"
         "${CPP}/core/controller.cpp" "${CPP}/core/timer_stepper.cpp"
         "${CPP}/motion/gcode.cpp" "${CPP}/motion/gcode_runner.cpp" "${CPP}/motion/multi_axis.cpp"
         "${CPP}/motion/path.cpp" "${CPP}/motion/a2_packer.cpp"
         "${CPP}/src/machine.cpp" "${CPP}/src/saved_config.cpp"
    INCLUDE_DIRS "." "${CPP}/core" "${CPP}/motion" "${CPP}/src"
    REQUIRES esp_driver_gpio esp_driver_gptimer esp_driver_uart esp_timer nvs_flash)
# Room for 3 axes (2 used) and 256 planned moves: the planner needs about 64 KB of RAM.
target_compile_definitions(${COMPONENT_LIB} PRIVATE MOTION_AXES=3 MOTION_QUEUE=256)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wno-missing-field-initializers)
