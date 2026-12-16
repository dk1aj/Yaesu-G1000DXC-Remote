#pragma once

#include "virtual_rotor.h"
#include <stddef.h>

namespace azimuth_control {
constexpr uint32_t kWsValidityMs = 35000;
constexpr uint32_t kKnobIPv4 = 0u;  // Configure authorized source locally before use.
constexpr uint16_t kKnobPort = 12001;

enum class Command { Rejected, Stop, Park, GoWs, GoKnob };

void publishWsTarget(int millidegrees, uint32_t receivedAt);
void invalidateWsTarget();
void expireWsTarget(uint32_t now);
Command apply(const uint8_t* payload, size_t length, uint32_t sourceIPv4, uint16_t sourcePort,
              uint32_t now, virtual_rotor::Rotor& rotor);
}
