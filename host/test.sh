#!/usr/bin/env bash
# ./test.sh    build and run the PC tests of the shared core and the Pico's planner: pins, saved
#              config, G-code (C++ against gcode.py), kinematics, planner, joined moves and several
#              axes. Also builds build-test/sim_board, the simulated ESP32 that tests/sim_test.py uses.
#              No board needed.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
core=../core
pico=../boards/pico/src
mkdir -p build-test
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -I$pico tests/planner_test.cpp $pico/planner.cpp $pico/merged_packer.cpp -o build-test/planner_test
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -pthread -I$pico -I$core/motion tests/path_test.cpp $pico/path_planner.cpp $core/motion/path.cpp $core/motion/a2_packer.cpp -o build-test/path_test
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -pthread -I$core/motion tests/multi_test.cpp $core/motion/multi_axis.cpp $core/motion/path.cpp $core/motion/a2_packer.cpp -o build-test/multi_test
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -I$core/machine tests/machine_test.cpp $core/machine/machine.cpp -o build-test/machine_test
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -I$core/machine tests/saved_config_test.cpp $core/machine/saved_config.cpp -o build-test/saved_config_test
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -I$core/motion tests/kinematics_test.cpp $core/motion/gcode.cpp $core/motion/wall_plotter.cpp -o build-test/kinematics_test
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -I$core/motion tests/number_test.cpp $core/motion/gcode.cpp $core/motion/wall_plotter.cpp -o build-test/number_test
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -I$core/motion tests/gcode_cli.cpp $core/motion/gcode.cpp $core/motion/wall_plotter.cpp -o build-test/gcode_cli
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -I$core/machine -I$core/motion tests/gcode_runner_test.cpp $core/motion/gcode_runner.cpp $core/motion/gcode.cpp $core/motion/wall_plotter.cpp $core/machine/machine.cpp -o build-test/gcode_runner_test
# The simulated ESP32, built as the ESP32 is (3 axes, 256 planned moves, zero G-code parser): tests/sim_test.py
g++ -std=c++17 -O2 -ffp-contract=off -Wall -Wextra -DMOTION_AXES=3 -DMOTION_QUEUE=256 -I$core/machine -I$core/motion -I$core/control sim/sim_board.cpp \
    $core/control/controller.cpp $core/control/timer_stepper.cpp $core/control/protocol.cpp \
    $core/motion/motion_runner.cpp $core/motion/multi_axis.cpp $core/motion/path.cpp $core/motion/a2_packer.cpp $core/motion/wall_plotter.cpp \
    $core/machine/machine.cpp $core/machine/saved_config.cpp -o build-test/sim_board
./build-test/machine_test
./build-test/gcode_runner_test
./build-test/kinematics_test
./build-test/number_test
python3 tests/gcode_cross_test.py
python3 tests/kinematics_js_test.py
./build-test/saved_config_test
./build-test/planner_test
./build-test/path_test
exec ./build-test/multi_test
