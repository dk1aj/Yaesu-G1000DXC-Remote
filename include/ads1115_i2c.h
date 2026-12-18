#pragma once

#include <cstdint>

#include "hardware_pins.h"

namespace ads1115_i2c {
struct Measurement {
  int16_t raw = 0;
  float median = 0;
  uint8_t count = 0;
  float volts = 0.0f;
  unsigned long sampledAt = 0;
  bool valid = false;
};

constexpr bool acknowledged(uint8_t status) { return status == 0; }
constexpr uint16_t kConversionConfig = 0xC183;  // A0, +/-6.144 V, single-shot, 128 SPS.
constexpr unsigned long kSampleIntervalMs = 20;
constexpr unsigned long kMaximumSampleAgeMs = 100;
constexpr float rawToVolts(float raw) {
  return static_cast<float>(raw) * 6.144f / 32768.0f;
}
static_assert(kConversionConfig == 0xC183, "ADS1115 conversion configuration changed");
static_assert(rawToVolts(16384) > 3.0719f && rawToVolts(16384) < 3.0721f,
              "ADS1115 voltage conversion scale changed");

void begin();
void update(unsigned long now);
bool detected();
Measurement measurement(unsigned long now);
}
