#pragma once

#include "ws_protocol.h"

namespace diagnostic_leds {
void begin();
void update(unsigned long now, ws_protocol::Message message);
void setRotorMoving(bool moving);
}
