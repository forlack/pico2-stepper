# Compare D's packing with Klipper's compressor (PC only)

Tested with Klipper commit `e6c3e65fd583f2759f60dbec20a559e45d08fbd3`. Run these in
**bash** from `boards/pico/abc`. Klipper's GPLv3 files go in a separate temporary folder.

    K=$(mktemp -d); OUT=$(mktemp -d); SHA=e6c3e65fd583f2759f60dbec20a559e45d08fbd3
    for f in stepcompress.c stepcompress.h compiler.h pyhelper.h serialqueue.h list.h msgblock.h; do
      curl -fsSL https://raw.githubusercontent.com/Klipper3d/klipper/$SHA/klippy/chelper/$f -o "$K/$f"
    done
    g++ -std=c++17 -O2 -I. -I../motion motion_compare.cpp motion.cpp ../motion/*.cpp -o "$OUT/compare"
    mkdir "$OUT/steps" && "$OUT/compare" "$OUT/steps"     # D's packet counts, and step times
    gcc -O2 -w -ffunction-sections -fdata-sections -I"$K" tools/klipper_ref/ref.c \
      -o "$OUT/ref" -lm -Wl,--gc-sections -Wl,--unresolved-symbols=ignore-all
    "$OUT/ref" 10 1024 512 "$OUT"/steps/*.txt             # limit in us, window, most steps

Pass a file of `dx dy speed` lines (microsteps, microsteps/s) as the second argument
to `compare` to add a G-code job. With matching limits, D was within about 5% of
Klipper's packet counts at 2 and 25 us. The 10 us comparison has not been run.
