#include "virtual_rotor.h"

using namespace virtual_rotor;

constexpr Rotor initial{};
static_assert(initial.actual == 0 && initial.target == 0, "Rest at zero on boot");
static_assert(positionAt(0, 90000, 0, 1000) == 9000, "Nine degrees per second CW");
static_assert(positionAt(90000, 0, 0, 1000) == 81000, "Nine degrees per second CCW");
static_assert(positionAt(0, 90000, 0, 9999) == 89991, "Still moving before 10 seconds");
static_assert(positionAt(0, 90000, 0, 10000) == 90000, "Exact arrival after 10 seconds");
static_assert(positionAt(0, 90000, 0, 10500) == 90000, "No overshoot");
static_assert(positionAt(9000, 9000, 1000, 10000) == 9000, "Rest after STOP");
static_assert(positionAt(9000, 0, 1000, 1500) == 4500, "Reverse after retargeting");
static_assert(positionAt(0, 90000, UINT32_MAX - 499, 500) == 9000, "Wrap-safe clock");
static_assert(valid(0) && valid(450000) && !valid(-1) && !valid(450001), "Mechanical limits");
static_assert(kTargetToleranceMillidegrees == 2500, "Half of the 5 degree scale division");
static_assert(positionAt(450000, 0, 0, 60000) == 0, "Lower limit");
static_assert(positionAt(0, 450000, 0, 60000) == 450000, "Upper limit");
static_assert(closestTarget(350000, 30000) == 390000, "Short path in overlap");
static_assert(closestTarget(10000, 390000) == 390000, "No overlap route below 330 degrees");
static_assert(closestTarget(350000, 100000) == 100000, "No wrapping outside mechanical limits");
static_assert(closestTarget(180000, 360000) == 360000, "No overlap route below 330 degrees");
static_assert(closestTarget(450000, 0) == 360000, "GO zero uses the overlap route");
constexpr bool limitDirections() {
  Rotor rotor{PositionSource::MEASURED};
  rotor.measuredFresh = true;
  rotor.measuredAt = 100;
  rotor.measuredMaxAgeMs = 1000;
  rotor.actual = 450000;
  if (rotor.directionAllowed(Direction::CW, 100) ||
      !rotor.directionAllowed(Direction::CCW, 100)) return false;
  rotor.actual = 0;
  if (!rotor.directionAllowed(Direction::CW, 100) ||
      rotor.directionAllowed(Direction::CCW, 100)) return false;
  return !rotor.directionAllowed(Direction::CW, 1101);
}
static_assert(limitDirections(), "Limits and stale feedback block the unsafe direction");

static_assert(positionAt(184315, 0, 0, 20493) == 0, "PARK arrives exactly from 184.315 degrees");
static_assert(positionAt(360000, 0, 0, 40000) == 0, "PARK arrives exactly from 360 degrees");
static_assert(positionAt(450000, 0, 0, 50000) == 0, "PARK arrives exactly from 450 degrees");
static_assert(positionAt(0, 0, 0, 50000) == 0, "PARK at zero remains stationary");
