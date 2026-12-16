#pragma once

#include <cstdint>

namespace hardware_pins {
constexpr uint8_t kMotorCw = 18;
constexpr uint8_t kMotorCcw = 19;
constexpr uint8_t kI2cSda = 21;
constexpr uint8_t kI2cScl = 22;
constexpr uint32_t kI2cClockHz = 100000;
constexpr uint8_t kAds1115Address = 0x48;
constexpr uint8_t kMovementLed = 25;
constexpr uint8_t kHeartbeatLed = 26;
}
