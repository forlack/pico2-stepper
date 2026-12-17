#pragma once
#include <cstdint>

namespace config {
// Physical pins 4, 5 and 6. Driver V -> 3V3 OUT (36), G -> GND (38).
constexpr unsigned kEnablePin = 2;  // active low
constexpr unsigned kStepPin = 3;
constexpr unsigned kDirPin = 4;
// ULN2003 board (28BYJ-48 motor): IN1-IN4 = GP6-GP9, physical pins 9, 10, 11 and 12.
constexpr unsigned kCoilPin = 6;
constexpr unsigned kCoilPins = 4;
// Coil patterns, 4 bits each with IN1 = bit 0. A step moves to the next one.
constexpr uint32_t kHalfStepCoils = 0x98C46231;  // 1, 1+2, 2, 2+3, 3, 3+4, 4, 4+1
constexpr uint32_t kFullStepCoils = 0x9C639C63;  // 1+2, 2+3, 3+4, 4+1, twice

// A4988 needs 1 us high and low, DRV8825 needs 1.9 us. 3 us covers both.
constexpr uint32_t kPulseHighUs = 3;
constexpr uint32_t kPulseLowUs = 3;
constexpr uint32_t kDirSetupUs = 5;
constexpr uint32_t kEnableDelayUs = 2000;

constexpr int32_t kRefillPeriodUs = 1000;

// A2: only send the next packet to DMA and PIO when less than this much motion is
// left there. Stop can't take packets back from them. This must cover a late refill.
constexpr uint32_t kCommitUs = 5000;
// A2: a refill stops planning after this long, so refills don't run back to back. The
// last packet can go over, so keep this well below kRefillPeriodUs.
constexpr uint32_t kMaxPlanUs = 500;

// Joined moves: start when the queue is full, there are no more to come, or this long
// after the first move arrived. Starting sooner with a few tiny moves could finish
// them all before the rest arrive, so the motor would start, stop and start again.
constexpr uint32_t kStartDelayUs = 100000;
constexpr uint32_t kMinJoinedQueueUs = 10000;
// Joined moves: slow down and stop if no command arrives for this long.
constexpr uint32_t kHostTimeoutUs = 1000000;
}  // namespace config
