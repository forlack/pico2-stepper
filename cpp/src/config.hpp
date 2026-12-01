#pragma once
#include <cstdint>

namespace config {
// Physical pins 4, 5 and 6. Driver V -> 3V3 OUT (36), G -> GND (38).
constexpr unsigned kEnablePin = 2;  // active low
constexpr unsigned kStepPin = 3;
constexpr unsigned kDirPin = 4;

// A4988 needs 1 us high and low, DRV8825 needs 1.9 us. 3 us covers both.
constexpr uint32_t kPulseHighUs = 3;
constexpr uint32_t kPulseLowUs = 3;
constexpr uint32_t kDirSetupUs = 5;
constexpr uint32_t kEnableDelayUs = 2000;

constexpr int32_t kRefillPeriodUs = 1000;
}  // namespace config
