#!/usr/bin/env bash
# ./build.sh         build firmware
# ./build.sh test    run the motion tests on this computer
# ./build.sh flash   build, then flash. Put the motor firmware back with ../build.sh flash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
tools="$HOME/.pico-sdk"
export PICO_SDK_PATH="${PICO_SDK_PATH:-$tools/sdk}"
export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-$tools/gcc}"

if [[ "${1:-}" == test ]]; then
    mkdir -p build-test
    g++ -std=c++17 -O2 -Wall -Wextra -pthread -I. -I../../../core/motion motion_test.cpp motion.cpp ../../../core/motion/path.cpp ../../../core/motion/a2_packer.cpp -o build-test/motion_test
    exec ./build-test/motion_test
fi

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -Dpicotool_DIR="$tools/picotool/picotool"
cmake --build build
if [[ "${1:-}" == flash ]]; then
    "$tools/picotool/picotool/picotool" load -f -v -x build/abc_bench.uf2
fi
