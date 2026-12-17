#pragma once
// The ESP32's pin rules for axes, shared by its firmware and the PC simulator. They must
// match BOARDS["esp32"] in machine.py. Left out: GPIO 6-11 (the flash), 34-39 (inputs
// only), 1 and 3 (the USB serial) and 0, 2, 12 and 15 (they set the boot mode).
#include "machine.hpp"

namespace esp32_pins {
inline bool usable(int pin) {
    switch (pin) {
        case 4: case 5: case 13: case 14: case 16: case 17: case 18: case 19: case 21: case 22:
        case 23: case 25: case 26: case 27: case 32: case 33:
            return true;
        default:
            return false;
    }
}

inline void use_rules() {
    machine::set_board({usable, false, "pins must be GPIO 4, 5, 13, 14, 16-19, 21-23, 25-27, 32 or 33"});
}
}  // namespace esp32_pins
