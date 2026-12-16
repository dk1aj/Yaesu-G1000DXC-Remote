#include "azimuth_control.h"

#include <cstring>

namespace {
int wsTarget = -1;
uint32_t wsReceivedAt = 0;

bool readTarget(const uint8_t* payload, size_t length, int& target) {
  constexpr char prefix[] = "<PST><AZIMUTH>";
  constexpr char suffix[] = "</AZIMUTH></PST>";
  constexpr size_t first = sizeof(prefix) - 1;
  constexpr size_t tail = sizeof(suffix) - 1;
  if (length <= first + tail || length > first + tail + 3 ||
      std::memcmp(payload, prefix, first) != 0 ||
      std::memcmp(payload + length - tail, suffix, tail) != 0) {
    return false;
  }
  int degrees = 0;
  for (size_t i = first; i < length - tail; ++i) {
    if (payload[i] < '0' || payload[i] > '9') {
      return false;
    }
    degrees = 10 * degrees + payload[i] - '0';
  }
  target = degrees * 1000;
  return virtual_rotor::valid(target);
}

}

void azimuth_control::publishWsTarget(int millidegrees, uint32_t receivedAt) {
  wsTarget = millidegrees >= 0 && millidegrees < virtual_rotor::kTurn ? millidegrees : -1;
  wsReceivedAt = receivedAt;
}

void azimuth_control::invalidateWsTarget() {
  wsTarget = -1;
}

void azimuth_control::expireWsTarget(uint32_t now) {
  if (now - wsReceivedAt >= kWsValidityMs) {
    invalidateWsTarget();
  }
}

azimuth_control::Command azimuth_control::apply(const uint8_t* payload, size_t length,
                                               uint32_t sourceIPv4, uint16_t sourcePort,
                                               uint32_t now, virtual_rotor::Rotor& rotor) {
  constexpr char stop[] = "<PST><STOP>1</STOP></PST>";
  if (length == sizeof(stop) - 1 && std::memcmp(payload, stop, length) == 0) {
    rotor.stopAt(now);
    return Command::Stop;
  }
  constexpr char park[] = "<PST><PARK>1</PARK></PST>";
  if (length == sizeof(park) - 1 && std::memcmp(payload, park, length) == 0) {
    if (sourceIPv4 != kKnobIPv4 || sourcePort != kKnobPort) {
      return Command::Rejected;
    }
    return rotor.park(now) ? Command::Park : Command::Rejected;
  }
  int knobTarget;
  if (sourceIPv4 != kKnobIPv4 || sourcePort != kKnobPort ||
      !readTarget(payload, length, knobTarget)) {
    return Command::Rejected;
  }
  expireWsTarget(now);
  if (!rotor.go(wsTarget >= 0 ? wsTarget : knobTarget, now)) {
    return Command::Rejected;
  }
  return wsTarget >= 0 ? Command::GoWs : Command::GoKnob;
}
