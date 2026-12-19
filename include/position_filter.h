#pragma once

#include "ads1115_i2c.h"
#include "position_calibration.h"

namespace ads1115_i2c {
constexpr uint8_t kWindow = 10;

class PositionFilter {
 public:
  void clear() {
    sample = Measurement{};
    next = 0;
  }

  void expire(unsigned long now) {
    if (sample.count && now - sample.sampledAt > kMaximumSampleAgeMs) clear();
  }

  bool push(int16_t raw, unsigned long now) {
    expire(now);
    if (raw < position_calibration::kLowerEndpointMinimumRaw ||
        rawToVolts(raw) > position_calibration::kUpperLimitVolts) {
      clear();
      sample.raw = raw;
      return false;
    }
    sample.raw = raw;
    // Every successful conversion advances freshness, including identical codes.
    sample.sampledAt = now;
    ring[next] = raw;
    next = (next + 1) % kWindow;
    if (sample.count < kWindow) ++sample.count;
    if (sample.count < kWindow) return true;

    int16_t sorted[kWindow];
    for (int i = 0; i < kWindow; ++i) {
      int j = i;
      while (j && sorted[j - 1] > ring[i]) {
        sorted[j] = sorted[j - 1];
        --j;
      }
      sorted[j] = ring[i];
    }
    sample.median = (static_cast<int32_t>(sorted[4]) + sorted[5]) * 0.5f;
    sample.volts = rawToVolts(sample.median);
    sample.valid = true;
    return true;
  }

  const Measurement& reading() const { return sample; }

 private:
  int16_t ring[kWindow];
  uint8_t next = 0;
  Measurement sample;
};
}
