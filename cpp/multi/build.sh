#!/usr/bin/env bash
# ./build.sh         build the four-axis benchmark firmware
# ./build.sh flash   build, then flash. Put the motor firmware back with ../build.sh flash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
tools="$HOME/.pico-sdk"
export PICO_SDK_PATH="${PICO_SDK_PATH:-$tools/sdk}"
export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-$tools/gcc}"

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -Dpicotool_DIR="$tools/picotool/picotool"
cmake --build build
if [[ "${1:-}" == flash ]]; then
    "$tools/picotool/picotool/picotool" load -f -v -x build/multi_bench.uf2
fi
