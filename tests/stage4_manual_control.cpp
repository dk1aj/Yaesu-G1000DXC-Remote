#include "manual_motor_control.h"

using manual_motor_control::Controller;
using manual_motor_control::Direction;

extern "C" int check() {
  Controller control;
  if (control.direction() != Direction::NONE) return 1;

  if (!control.request(Direction::CW, 0, false) || control.direction() != Direction::CW) return 2;
  if (!control.request(Direction::CW, 1000, false) || control.direction() != Direction::CW) return 3;
  if (control.elapsedMs(1000) != 1000) return 18;
  if (control.update(1999, false) || control.direction() != Direction::CW) return 4;
  if (!control.update(2000, false) || control.direction() != Direction::NONE || !control.timedOut()) return 5;
  if (control.request(Direction::CW, 2001, false)) return 6;
  control.stop(2002);

  if (control.request(Direction::CCW, 2003, false)) return 7;
  if (!control.request(Direction::CCW, 7002, false) || control.direction() != Direction::CCW) return 8;
  if (control.request(Direction::CW, 7500, false) || control.direction() != Direction::NONE) return 9;
  if (!control.request(Direction::CW, 12500, false) || control.direction() != Direction::CW) return 10;

  if (!control.update(12501, true) || control.direction() != Direction::NONE) return 11;
  if (control.request(Direction::CCW, 12502, true)) return 12;
  control.stop(12503);
  if (control.request(Direction::CCW, 12504, false)) return 13;
  if (!control.request(Direction::CCW, 17503, false)) return 14;

  Controller rollover;
  const uint32_t startedAt = UINT32_MAX - 999;
  if (!rollover.request(Direction::CW, startedAt, false)) return 15;
  if (!rollover.update(1000, false) || rollover.direction() != Direction::NONE ||
      !rollover.timedOut()) return 16;

  Controller automatic;
  if (!automatic.requestAutomatic(Direction::CW, 0, false) ||
      !automatic.requestAutomatic(Direction::CW, 100000, false) ||
      automatic.direction() != Direction::CW || automatic.update(159999, false) ||
      !automatic.update(160000, false) || automatic.direction() != Direction::NONE ||
      !automatic.timedOut() || !automatic.timeoutWasAutomatic() ||
      automatic.elapsedMs(160000) != 160000) return 17;
  return 0;
}
