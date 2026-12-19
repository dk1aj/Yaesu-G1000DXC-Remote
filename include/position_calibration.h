#pragma once

#include <cstddef>
#include <cstdint>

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
    {4.548f, 450000},
};
constexpr std::size_t kReferenceCount = sizeof(kReference) / sizeof(kReference[0]);
constexpr float kNominalMinimumVoltage = 0.0f;
// The operator-confirmed 0-degree measurement is ADC raw 240 (0.0450 V).
// The first calibration reference, 0.0570 V, is ADC raw 304.
constexpr int16_t kLowerEndpointMinimumRaw = 240;
constexpr int16_t kLowerEndpointReferenceRaw = 304;
// The measured mechanical stop spans 4.5480 to 4.5510 V. Allow one small
// rounding margin above that observation, only at the upper endpoint.
constexpr float kUpperEndpointToleranceVolts = 0.0031f;
constexpr float kUpperReferenceVolts = kReference[kReferenceCount - 1].volts;
constexpr float kUpperLimitVolts = kUpperReferenceVolts + kUpperEndpointToleranceVolts;
// Operator-authorized control flag; it does not certify electrical readiness.
constexpr bool kInputQualified = true;

constexpr bool lowerEndpointQualified(int16_t raw) {
  return raw >= kLowerEndpointMinimumRaw && raw <= kLowerEndpointReferenceRaw;
}

constexpr bool feedbackQualified(int16_t raw) {
  return kInputQualified && (raw >= kLowerEndpointReferenceRaw || lowerEndpointQualified(raw));
}

static_assert(!feedbackQualified(239) && lowerEndpointQualified(240) &&
                  lowerEndpointQualified(241) && lowerEndpointQualified(304) &&
                  !lowerEndpointQualified(305),
              "Operator-confirmed lower endpoint must use inclusive ADC count boundaries");

inline bool voltageToMillidegrees(float volts, float raw, int& millidegrees) {
  // Compare ADC counts directly to avoid voltage-threshold rounding.
  // Keep half-count medians intact for interpolation above raw 304.
  if (raw < kLowerEndpointMinimumRaw) return false;
  if (volts < kNominalMinimumVoltage ||
      volts > kUpperLimitVolts) {
    return false;
  }
  if (raw <= kLowerEndpointReferenceRaw) {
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
