#pragma once

namespace pstrotator {
void update(unsigned long now);
void stop(unsigned long now);
bool isMoving();
bool faulted();
}
