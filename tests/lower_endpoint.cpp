#include "position_filter.h"
#include "azimuth_control.h"

using namespace virtual_rotor;

// Software-only regression. Link with src/azimuth_control.cpp.
int main() {
  static_assert(kTargetToleranceMillidegrees == 2500, "Keep positioning tolerance");
  ads1115_i2c::PositionFilter filter;
  const int16_t codes[] = {239, 240, 241, 304, 305, 1024, 24256, 24272, 24273, -1};
  const int expected[] = {-1, 0, 0, 0, 21, 15000, 450000, 450000, -1, -1};
  for (unsigned c = 0; c < sizeof(codes) / sizeof(codes[0]); ++c) {
    filter.clear();
    for (unsigned i = 0; i < 10; ++i) {
      const bool accepted = filter.push(codes[c], i * 20);
      if (accepted != (expected[c] >= 0)) return 1;
      if (i < 9 && filter.reading().valid) return 2;
    }
    const auto sample = filter.reading();
    int angle = -1;
    const bool calibrated = sample.valid && position_calibration::voltageToMillidegrees(
        sample.volts, sample.median, angle);
    Rotor rotor{PositionSource::INVALID};
    rotor.rawLowerLimit = sample.raw <= position_calibration::kLowerEndpointReferenceRaw;
    rotor.rawUpperLimit = ads1115_i2c::rawToVolts(sample.raw) >=
                          position_calibration::kUpperReferenceVolts;
    const bool valid = rotor.setMeasuredPosition(angle, sample.sampledAt, 100,
        sample.valid, sample.valid,
        calibrated && position_calibration::feedbackQualified(sample.raw), calibrated);
    if (valid != (expected[c] >= 0) || rotor.positionValid(180) != valid) return 3;
    if (!valid) {
      if (rotor.go(90000, 180) || rotor.park(180) ||
          rotor.directionAllowed(Direction::CW, 180) ||
          rotor.directionAllowed(Direction::CCW, 180)) return 4;
      continue;
    }
    if (angle != expected[c]) return 5;
    if (angle == 0 && (rotor.directionAllowed(Direction::CCW, 180) ||
                      !rotor.directionAllowed(Direction::CW, 180))) return 6;
    if (angle == kMax && (rotor.directionAllowed(Direction::CW, 180) ||
                         !rotor.directionAllowed(Direction::CCW, 180))) return 7;
    if (rotor.positionValid(281)) return 8;
  }

  // Every integer count in the confirmed band must be exactly zero.
  for (int16_t raw = 240; raw <= 304; ++raw) {
    int angle = -1;
    if (!position_calibration::voltageToMillidegrees(
            ads1115_i2c::rawToVolts(raw), raw, angle) || angle != 0) return 9;
  }
  // Retain every reference and interpolation in every segment.
  for (unsigned i = 0; i < position_calibration::kReferenceCount; ++i) {
    const auto upper = position_calibration::kReference[i];
    int angle = -1;
    if (!position_calibration::voltageToMillidegrees(
            upper.volts, i ? upper.volts / 0.0001875f : 304, angle) ||
        angle != upper.millidegrees) return 10;
    if (!i) continue;
    const auto lower = position_calibration::kReference[i - 1];
    const float midpoint = (lower.volts + upper.volts) * 0.5f;
    if (!position_calibration::voltageToMillidegrees(midpoint, midpoint / 0.0001875f, angle) ||
        angle != (lower.millidegrees + upper.millidegrees) / 2) return 11;
  }

  constexpr char go[] = "<PST><AZIMUTH>90</AZIMUTH></PST>";
  constexpr char park[] = "<PST><PARK>1</PARK></PST>";
  constexpr char stop[] = "<PST><STOP>1</STOP></PST>";
  azimuth_control::invalidateWsTarget();
  Rotor rotor{PositionSource::INVALID};
  rotor.rawLowerLimit = true;
  if (!rotor.setMeasuredPosition(0, 180, 100, true, true, true, true)) return 12;
  if (azimuth_control::apply(reinterpret_cast<const uint8_t*>(park), sizeof(park) - 1,
          azimuth_control::kKnobIPv4, 12001, 180, rotor) != azimuth_control::Command::Park) return 13;
  rotor.update(180);
  if (rotor.state != State::STOPPED) return 14;
  if (azimuth_control::apply(reinterpret_cast<const uint8_t*>(go), sizeof(go) - 1,
          azimuth_control::kKnobIPv4, 12001, 180, rotor) != azimuth_control::Command::GoKnob) return 15;
  rotor.update(180);
  if (rotor.state != State::MOVING_CW) return 16;
  if (azimuth_control::apply(reinterpret_cast<const uint8_t*>(stop), sizeof(stop) - 1,
          0, 0, 181, rotor) != azimuth_control::Command::Stop ||
      rotor.state != State::STOPPED) return 17;
  filter.push(239, 181);
  if (filter.reading().valid || filter.reading().count) return 18;
  return 0;
}
