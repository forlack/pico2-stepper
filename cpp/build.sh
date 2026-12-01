#!/usr/bin/env bash
# ./build.sh         build firmware
# ./build.sh test    run the planner tests on this computer
# ./build.sh flash   build, then flash over USB (overwrites the Pico's program)
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
tools="$HOME/.pico-sdk"
export PICO_SDK_PATH="${PICO_SDK_PATH:-$tools/sdk}"
export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-$tools/gcc}"

if [[ "${1:-}" == test ]]; then
    mkdir -p build-test
    g++ -std=c++17 -O2 -Wall -Wextra -Isrc tests/planner_test.cpp src/planner.cpp src/merged_packer.cpp -o build-test/planner_test
    exec ./build-test/planner_test
fi

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -Dpicotool_DIR="$tools/picotool/picotool"
cmake --build build
if [[ "${1:-}" == flash ]]; then
    "$tools/picotool/picotool/picotool" load -f -v -x build/stepper.uf2
fi
