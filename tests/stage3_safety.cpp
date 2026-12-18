#include <cstdio>

#include "ads1115_i2c.h"
#include "position_calibration.h"
#include "virtual_rotor.h"

using virtual_rotor::Direction;
using virtual_rotor::PositionSource;
using virtual_rotor::Rotor;
using virtual_rotor::State;

static_assert(ads1115_i2c::acknowledged(0), "I2C ACK is detected");
static_assert(!ads1115_i2c::acknowledged(2), "I2C NACK is absent");
static_assert(!position_calibration::feedbackQualified(239), "raw 239 is below the lower boundary");
static_assert(position_calibration::feedbackQualified(240), "raw 240 qualifies the lower endpoint");
static_assert(position_calibration::feedbackQualified(304), "raw 304 remains qualified at reference");

int main() {
  static_assert(position_calibration::kReferenceCount == 16,
                "all operator reference points are required");
  int calibrated = -1;
  if (position_calibration::voltageToMillidegrees(ads1115_i2c::rawToVolts(239), 239, calibrated) ||
      !position_calibration::voltageToMillidegrees(ads1115_i2c::rawToVolts(240), 240, calibrated) || calibrated != 0 ||
      !position_calibration::voltageToMillidegrees(ads1115_i2c::rawToVolts(241), 241, calibrated) || calibrated != 0 ||
      !position_calibration::voltageToMillidegrees(ads1115_i2c::rawToVolts(304), 304, calibrated) || calibrated != 0 ||
      !position_calibration::voltageToMillidegrees(0.192f, 1024, calibrated) || calibrated != 15000 ||
      !position_calibration::voltageToMillidegrees(4.548f, 24256, calibrated) || calibrated != 450000 ||
      !position_calibration::voltageToMillidegrees(4.551f, 24272, calibrated) || calibrated != 450000 ||
      position_calibration::voltageToMillidegrees(4.552f, 24277, calibrated)) return 24;

  if (position_calibration::voltageToMillidegrees(-0.001f, 0, calibrated) ||
      !position_calibration::voltageToMillidegrees(0.060f, 320, calibrated) ||
      calibrated <= 0 || !position_calibration::feedbackQualified(320) ||
      !position_calibration::voltageToMillidegrees(4.5f, 24000, calibrated) ||
      calibrated < 440000) return 35;

  Rotor ambiguousLower{PositionSource::INVALID};
  if (ambiguousLower.setMeasuredPosition(0, 0, 1000, true, true,
                                         position_calibration::feedbackQualified(239), true) ||
      ambiguousLower.positionValid(0) || ambiguousLower.go(90000, 0)) return 36;
  Rotor confirmedLower{PositionSource::INVALID};
  if (!confirmedLower.setMeasuredPosition(0, 0, 1000, true, true,
                                          position_calibration::feedbackQualified(240), true) ||
      !confirmedLower.positionValid(0) ||
      confirmedLower.directionAllowed(Direction::CCW, 0) ||
      !confirmedLower.directionAllowed(Direction::CW, 0) ||
      !confirmedLower.park(0)) return 37;
  confirmedLower.update(0);
  if (confirmedLower.state != State::STOPPED || !confirmedLower.go(90000, 0)) return 38;
  confirmedLower.update(0);
  if (confirmedLower.state != State::MOVING_CW) return 39;
  confirmedLower.stopAt(0);
  if (confirmedLower.state != State::STOPPED) return 40;
  Rotor staleLower{PositionSource::INVALID};
  if (!staleLower.setMeasuredPosition(0, 0, 1, true, true, true, true) ||
      staleLower.positionValid(2) || staleLower.go(90000, 2)) return 41;
  Rotor upperEndstop{PositionSource::INVALID};
  if (!upperEndstop.setMeasuredPosition(450000, 0, 1000, true, true, true, true) ||
      upperEndstop.directionAllowed(Direction::CW, 0) ||
      !upperEndstop.directionAllowed(Direction::CCW, 0)) return 42;

  Rotor startup;
  if (startup.state != State::IDLE || startup.target != startup.actual || startup.faultLatched)
    return 1;

  if (!startup.go(90000, 0)) return 2;
  startup.stop();
  startup.update(1000);
  if (startup.actual != 0 || startup.state != State::STOPPED) return 3;

  if (!startup.go(90000, 1000)) return 4;
  startup.update(1000);
  if (startup.state != State::MOVING_CW) return 5;
  startup.update(2000);
  if (startup.actual != 9000) return 6;
  if (!startup.go(0, 2000)) return 7;
  startup.update(2000);
  if (startup.state != State::TARGET_READY || startup.actual != 9000 ||
      startup.lastDirection != Direction::CW) return 8;
  startup.update(2000);
  if (startup.state != State::MOVING_CCW || startup.actual != 9000) return 9;

  Rotor timeout(5);
  if (!timeout.go(1000, 0)) return 10;
  timeout.update(0);
  timeout.update(5);
  if (timeout.state != State::FAULT || !timeout.faultLatched || timeout.target != timeout.actual)
    return 11;
  timeout.stop();
  if (timeout.state != State::FAULT || !timeout.acknowledgeFault(5) ||
      timeout.state != State::IDLE || timeout.target != timeout.actual) return 12;
  timeout.update(6);
  if (timeout.actual != timeout.target) return 13;

  Rotor limits;
  limits.actual = virtual_rotor::kMax;
  limits.target = limits.actual;
  if (limits.go(virtual_rotor::kMax + 1, 0) || !limits.go(0, 0)) return 14;
  limits.update(0);
  limits.update(60000);
  if (limits.actual != virtual_rotor::kTurn || !limits.park(60000)) return 43;
  limits.update(60000);
  limits.update(120000);
  if (limits.actual != 0 || !virtual_rotor::valid(limits.actual)) return 15;

  Rotor position;
  if (position.setMeasuredPosition(100000, 0, 1000, true, true, true, false) ||
      position.source != PositionSource::INVALID || position.go(120000, 0)) return 16;
  position.selectSimulation();
  if (position.source != PositionSource::SIMULATED || !position.go(120000, 0)) return 17;

  Rotor measured;
  if (!measured.setMeasuredPosition(200000, 10, 100, true, true, true, true) ||
      measured.source != PositionSource::MEASURED || !measured.positionValid(110) ||
      !measured.go(210000, 110)) return 18;
  measured.update(110);
  if (measured.state != State::MOVING_CW || measured.actual != 200000) return 25;
  if (!measured.setMeasuredPosition(208500, 111, 100, true, true, true, true)) return 20;
  measured.update(111);
  if (measured.source != PositionSource::MEASURED || measured.actual != 208500 ||
      measured.state != State::STOPPED) return 26;
  if (!measured.park(112)) return 27;

  Rotor measuredTimeout;
  if (!measuredTimeout.setMeasuredPosition(0, 0, 200000, true, true, true, true) ||
      !measuredTimeout.go(450000, 0)) return 28;
  measuredTimeout.update(0);
  if (!measuredTimeout.go(440000, 100)) return 30;
  measuredTimeout.update(100);
  if (measuredTimeout.movementStartedAt != 0) return 31;
  measuredTimeout.update(virtual_rotor::kAutomaticMovementTimeoutMs);
  if (measuredTimeout.state != State::FAULT || !measuredTimeout.faultLatched) return 29;

  if (measured.setMeasuredPosition(200002, 113, 100, false, true, true, true) ||
      measured.source != PositionSource::INVALID || measured.go(210000, 0)) return 19;

  const int targets[] = {90000, 180000, 270000};
  const int deltas[] = {2499, 2500, 2501};
  const int sides[] = {-1, 1};
  for (int target : targets) {
    for (int delta : deltas) {
      for (int side : sides) {
        Rotor tolerance{PositionSource::MEASURED};
        if (!tolerance.setMeasuredPosition(target + side * delta, 0, 1000,
                                           true, true, true, true) ||
            !tolerance.go(target, 0)) return 32;
        tolerance.update(0);
        if ((delta <= 2500 && tolerance.state != State::STOPPED) ||
            (delta > 2500 && tolerance.state !=
                 (side < 0 ? State::MOVING_CW : State::MOVING_CCW))) return 33;
      }
    }
  }

  Rotor lostPosition;
  if (!lostPosition.go(9000, 0)) return 20;
  lostPosition.update(0);
  if (lostPosition.state != State::MOVING_CW ||
      lostPosition.setMeasuredPosition(0, 1, 100, false, true, true, true) ||
      lostPosition.state != State::FAULT || !lostPosition.faultLatched ||
      lostPosition.target != lostPosition.actual) return 21;

  std::puts("stage3 safety: PASS");
  return 0;
}
