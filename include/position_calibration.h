#pragma once

#include <cstddef>

namespace position_calibration {
struct Point {
  float volts;
  int millidegrees;
};

constexpr Point kReference[] = {
    {0.057f, 0},       {0.327f, 30000},   {0.627f, 60000},
    {0.943f, 90000},   {1.243f, 120000},  {1.559f, 150000},
    {1.859f, 180000},  {2.159f, 210000}, {2.460f, 240000},
    {2.761f, 270000},  {3.062f, 300000}, {3.360f, 330000},
    {3.650f, 360000},  {3.930f, 390000}, {4.230f, 420000},
    {4.540f, 450000},
};
constexpr std::size_t kReferenceCount = sizeof(kReference) / sizeof(kReference[0]);
constexpr float kEndpointToleranceVolts = 0.0005f;  // Half of the reference table's 1 mV precision.
// Operator-authorized control flag; it does not certify electrical readiness.
constexpr bool kInputQualified = true;

inline bool voltageToMillidegrees(float volts, int& millidegrees) {
  if (volts < kReference[0].volts - kEndpointToleranceVolts ||
      volts > kReference[kReferenceCount - 1].volts + kEndpointToleranceVolts) {
    return false;
  }
  if (volts <= kReference[0].volts) {
    millidegrees = kReference[0].millidegrees;
    return true;
  }
  if (volts >= kReference[kReferenceCount - 1].volts) {
    millidegrees = kReference[kReferenceCount - 1].millidegrees;
    return true;
  }
  for (std::size_t i = 1; i < kReferenceCount; ++i) {
    const Point& upper = kReference[i];
    if (volts <= upper.volts) {
      const Point& lower = kReference[i - 1];
      const float fraction = (volts - lower.volts) / (upper.volts - lower.volts);
      millidegrees = lower.millidegrees +
                     static_cast<int>((upper.millidegrees - lower.millidegrees) * fraction + 0.5f);
      return true;
    }
  }
  return false;
}
}
