#!/usr/bin/env bash
# ./build.sh         build firmware
# ./build.sh test    run the pin, saved config, G-code (C++ against gcode.py), kinematics, planner, joined-move and several-axis tests on this computer
# ./build.sh flash   build, then flash over USB (overwrites the Pico's program)
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
tools="$HOME/.pico-sdk"
export PICO_SDK_PATH="${PICO_SDK_PATH:-$tools/sdk}"
export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-$tools/gcc}"

if [[ "${1:-}" == test ]]; then
    mkdir -p build-test
    g++ -std=c++17 -O2 -Wall -Wextra -Isrc tests/planner_test.cpp src/planner.cpp src/merged_packer.cpp -o build-test/planner_test
    g++ -std=c++17 -O2 -Wall -Wextra -pthread -Isrc -Imotion tests/path_test.cpp src/path_planner.cpp motion/path.cpp motion/a2_packer.cpp -o build-test/path_test
    g++ -std=c++17 -O2 -Wall -Wextra -pthread -Imotion tests/multi_test.cpp motion/multi_axis.cpp motion/path.cpp motion/a2_packer.cpp -o build-test/multi_test
    g++ -std=c++17 -O2 -Wall -Wextra -Isrc tests/machine_test.cpp src/machine.cpp -o build-test/machine_test
    g++ -std=c++17 -O2 -Wall -Wextra -Isrc tests/saved_config_test.cpp src/saved_config.cpp -o build-test/saved_config_test
    g++ -std=c++17 -O2 -Wall -Wextra -Imotion tests/kinematics_test.cpp motion/gcode.cpp -o build-test/kinematics_test
    g++ -std=c++17 -O2 -Wall -Wextra -Imotion tests/gcode_cli.cpp motion/gcode.cpp -o build-test/gcode_cli
    g++ -std=c++17 -O2 -Wall -Wextra -Isrc -Imotion tests/gcode_runner_test.cpp motion/gcode_runner.cpp motion/gcode.cpp src/machine.cpp -o build-test/gcode_runner_test
    # The simulated ESP32, built as the ESP32 is (3 axes, 256 planned moves): tests/sim_test.py
    g++ -std=c++17 -O2 -Wall -Wextra -DMOTION_AXES=3 -DMOTION_QUEUE=256 -Isrc -Imotion -Icore sim/sim_board.cpp \
        core/controller.cpp core/timer_stepper.cpp motion/*.cpp src/machine.cpp src/saved_config.cpp -o build-test/sim_board
    ./build-test/machine_test
    ./build-test/gcode_runner_test
    ./build-test/kinematics_test
    python3 tests/gcode_cross_test.py
    ./build-test/saved_config_test
    ./build-test/planner_test
    ./build-test/path_test
    exec ./build-test/multi_test
fi

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -Dpicotool_DIR="$tools/picotool/picotool"
cmake --build build
if [[ "${1:-}" == flash ]]; then
    "$tools/picotool/picotool/picotool" load -f -v -x build/stepper.uf2
fi
