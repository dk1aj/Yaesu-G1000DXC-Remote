#include "azimuth_control.h"
#include "ws_protocol.h"

namespace {
using azimuth_control::Command;
constexpr uint32_t knob = azimuth_control::kKnobIPv4;
constexpr uint32_t pc = knob ^ 1u;
constexpr uint16_t port = 12001;
constexpr char go[] = "<PST><AZIMUTH>85</AZIMUTH></PST>";
constexpr char stop[] = "<PST><STOP>1</STOP></PST>";
constexpr char park[] = "<PST><PARK>1</PARK></PST>";
constexpr ws_protocol::Reception rx{};
constexpr uint8_t heartbeatPacket[] = {
    0xad,0xbc,0xcb,0xda, 0,0,0,2, 0,0,0,0, 0,0,0,1,'W'};

bool receiveStatus(uint32_t now, char dxDigit) {
  uint8_t packet[] = {
      0xad,0xbc,0xcb,0xda, 0,0,0,2, 0,0,0,1, 0,0,0,1,'W',
      0,0,0,0,0,0,0,0,                     // Frequency
      0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0, // Mode, DX call, report, TX mode
      0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,    // Flags, offsets and DE call
      0,0,0,4,'A','A','4','2', 0,0,0,4,'A','A','4',static_cast<uint8_t>(dxDigit)};
  return ws_protocol::decode(packet, sizeof(packet), rx, now) == ws_protocol::Message::Status;
}

template<size_t N>
Command send(virtual_rotor::Rotor& rotor, const char (&packet)[N], uint32_t now,
             uint32_t address = knob, uint16_t sourcePort = port) {
  return azimuth_control::apply(reinterpret_cast<const uint8_t*>(packet), N-1,
                                address, sourcePort, now, rotor);
}
}

// Each nonzero result identifies the failed acceptance case.
extern "C" int check() {
  virtual_rotor::Rotor rotor;
  azimuth_control::invalidateWsTarget();
  if (send(rotor, go, 10) != Command::GoKnob || rotor.target != 85000) return 1;
  if (!receiveStatus(100, '1') || send(rotor, go, 101) != Command::GoWs ||
      rotor.target != 180000) return 2;
  if (ws_protocol::decode(heartbeatPacket, sizeof(heartbeatPacket), rx, 35099) !=
      ws_protocol::Message::Heartbeat || send(rotor, go, 35100) != Command::GoKnob ||
      rotor.target != 85000) return 3;
  if (!receiveStatus(35101, '1') || !receiveStatus(35102, '?') ||
      ws_protocol::decode(heartbeatPacket, sizeof(heartbeatPacket), rx, 35103) !=
      ws_protocol::Message::Heartbeat || send(rotor, go, 35104) != Command::GoKnob ||
      rotor.target != 85000) return 4;
  rotor.stop();
  if (!receiveStatus(36000, '1')) return 5;
  rotor.update(36100);
  if (rotor.actual != 0 || rotor.target != 0) return 5;
  if (send(rotor, go, 36100) != Command::GoWs) return 6;
  rotor.update(37100);
  if (!receiveStatus(37100, '3') || rotor.actual != 9000 || rotor.target != 180000) return 6;
  if (send(rotor, go, 37101, pc) != Command::Rejected ||
      send(rotor, go, 37102, knob, port+1) != Command::Rejected || rotor.target != 180000)
    return 7;
  if (send(rotor, stop, 37102, pc) != Command::Stop || rotor.target != rotor.actual) return 8;
  rotor.update(38102);
  if (rotor.actual != 9000 || send(rotor, go, 38102, pc) != Command::Rejected ||
      rotor.target != rotor.actual) return 7;
  constexpr uint32_t beforeWrap = UINT32_MAX-99;
  if (!receiveStatus(beforeWrap, '1') ||
      send(rotor, go, beforeWrap+34999u) != Command::GoWs ||
      send(rotor, go, beforeWrap+35000u) != Command::GoKnob ||
      send(rotor, go, beforeWrap) != Command::GoKnob) return 9;
  if (!receiveStatus(40000, '1') || send(rotor, park, 40001) != Command::Park ||
      rotor.target != 0 || rotor.actual != 9000) return 10;
  if (!receiveStatus(40002, '3') || rotor.target != 0) return 11;
  if (send(rotor, park, 40003) != Command::Park || rotor.target != 0) return 12;
  if (send(rotor, park, 40004, pc) != Command::Rejected || rotor.target != 0 ||
      send(rotor, park, 40005, knob, port+1) != Command::Rejected || rotor.target != 0)
    return 13;
  rotor.update(40005);
  if (rotor.state != virtual_rotor::State::TARGET_READY || rotor.actual != 9000) return 24;
  rotor.update(41005);
  if (rotor.actual != 0 || rotor.target != 0) return 14;
  if (send(rotor, park, 41006) != Command::Park || rotor.actual != 0 || rotor.target != 0)
    return 15;
  if (send(rotor, park, 41007) != Command::Park || rotor.target != 0) return 16;
  rotor.update(42000);
  if (rotor.actual != 0) return 17;
  if (!receiveStatus(42000, '1') || send(rotor, go, 42001) != Command::GoWs ||
      rotor.target != 180000) return 18;
  rotor.update(42001);
  if (rotor.state != virtual_rotor::State::TARGET_READY || rotor.actual != 0) return 25;
  rotor.update(43001);
  if (rotor.actual != 9000 || send(rotor, park, 43002) != Command::Park ||
      rotor.target != 0) return 19;
  if (send(rotor, stop, 43003, pc) != Command::Stop || rotor.target != rotor.actual) return 20;
  virtual_rotor::Rotor overlapRotor{360000, 360000, 0};
  if (send(overlapRotor, park, 43004) != Command::Park || overlapRotor.target != 0)
    return 21;
  overlapRotor.actual = 450000;
  overlapRotor.target = 450000;
  if (send(overlapRotor, park, 43005) != Command::Park || overlapRotor.target != 0)
    return 22;
  virtual_rotor::Rotor reportedPosition{184315, 184315, 0};
  if (send(reportedPosition, park, 43006) != Command::Park || reportedPosition.target != 0)
    return 23;
  return 0;
}
