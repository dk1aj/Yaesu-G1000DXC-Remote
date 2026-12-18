#include "position_filter.h"
#include "virtual_rotor.h"

using namespace ads1115_i2c;

int main() {
  PositionFilter f;
  if (f.reading().count || f.reading().valid) return 1;
  for (int i = 0; i < 30; ++i) {
    if (!f.push(20000 + i, i * 20)) return 2;
    if (i < 9 && (f.reading().valid || f.reading().count != i + 1)) return 3;
    if (i >= 9 && (!f.reading().valid || f.reading().count != 10 ||
                   f.reading().median != 20000 + i - 4.5f)) return 4;
  }
  f.clear();
  for (int i = 0; i < 10; ++i) f.push(304, i * 20);
  for (int i = 1; i <= 6; ++i) {
    f.push(20001, 180 + i * 20);
    if (f.reading().median != (i < 5 ? 304 : i == 5 ? 10152.5f : 20001)) return 5;
  }
  if (f.push(239, 320) || f.reading().valid || f.reading().count) return 6;
  if (!f.push(24272, 340) || f.push(24273, 360) || f.reading().count) return 7;
  for (int i = 0; i < 10; ++i) f.push(240, i * 20);
  f.expire(280);
  if (!f.reading().valid) return 8;
  f.push(305, 281);
  if (f.reading().count != 1 || f.reading().valid) return 9;
  for (int i = 1; i < 10; ++i) f.push(i < 5 ? 305 : 304, 281 + i * 20);
  int angle;
  if (!f.reading().valid || f.reading().median != 304.5f ||
      !position_calibration::voltageToMillidegrees(f.reading().volts, f.reading().median, angle) ||
      angle != 10) return 10;

  using namespace virtual_rotor;
  for (int side = 0; side < 2; ++side) {
    Rotor r;
    if (!r.setMeasuredPosition(90000, 0, 100, true, true, true, true) ||
        !r.go(side ? kMax : 0, 0)) return 11;
    r.update(0);
    r.rawLowerLimit = !side;
    r.rawUpperLimit = side;
    if (r.directionAllowed(side ? Direction::CW : Direction::CCW, 20)) return 12;
    r.update(20);
    if (r.state != State::STOPPED || r.faultLatched) return 13;
  }
  f.clear();
  const int16_t shuffled[] = {1000, 900, 800, 700, 600, 500, 400, 300, 240, 260};
  for (int i = 0; i < 10; ++i) f.push(shuffled[i], i * 20);
  if (f.reading().median != 550) return 14;
  f.push(250, 200);
  if (f.reading().median != 450) return 15;
  Rotor moving{PositionSource::INVALID};
  if (!moving.setMeasuredPosition(90000, 200, 100, true, true, true, true) ||
      !moving.go(180000, 200)) return 16;
  moving.update(200);
  moving.stopAt(201);
  if (moving.state != State::STOPPED || moving.target != moving.actual ||
      moving.movementElapsedMs != 1) return 17;
  if (!moving.go(180000, 202)) return 18;
  moving.update(202);
  f.push(-1, 203);
  moving.setMeasuredPosition(90000, 203, 100, f.reading().valid, true, true, true);
  if (!moving.faultLatched || moving.state != State::FAULT) return 19;
  return 0;
}
