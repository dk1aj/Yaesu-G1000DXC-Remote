#pragma once

#include "manual_motor_control.h"

namespace pstrotator {
void update(unsigned long now);
void stop(unsigned long now);
bool isMoving();
bool faulted();
bool requestManual(manual_motor_control::Direction direction, unsigned long now);
}
