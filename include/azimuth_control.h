#pragma once

#include "virtual_rotor.h"
#include "credential.h"
#include <stddef.h>

namespace azimuth_control {
constexpr uint32_t kWsValidityMs = 35000;
constexpr uint32_t kKnobIPv4 = KNOB_IPV4;
constexpr uint16_t kKnobPort = 12001;

enum class Command { Rejected, Stop, Park, GoWs, GoKnob };

struct Diagnostics {
  const char* rejectionReason = nullptr;
  int requestedTarget = -1;
  bool wsTargetChecked = false;
  bool wsTargetValid = false;
};

void publishWsTarget(int millidegrees, uint32_t receivedAt);
void invalidateWsTarget();
bool expireWsTarget(uint32_t now);
Command apply(const uint8_t* payload, size_t length, uint32_t sourceIPv4, uint16_t sourcePort,
              uint32_t now, virtual_rotor::Rotor& rotor, Diagnostics* diagnostics = nullptr);
}
