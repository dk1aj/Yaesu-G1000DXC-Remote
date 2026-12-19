// Offline PARK-specific integration test with GPIO, UART and socket substitutes.
#include "../src/ads1115_i2c.cpp"
#include "../src/pstrotator.cpp"
#include "../src/azimuth_control.cpp"
#include "../src/manual_motor_control.cpp"
#include "../src/diagnostic_leds.cpp"

namespace {
char lastReply[16];

void measured(int16_t raw, unsigned long now) {
  filter.clear();
  for (unsigned i = 0; i < 10; ++i) filter.push(raw, now - 180 + i * 20);
  updatePosition(now);
}

void control(unsigned long now) {
  rotor.update(now);
  updateAutomaticOutput(now);
  manual_motor_control::update(now, pstrotator::faulted());
  diagnostic_leds::setRotorMoving(pstrotator::isMoving());
}

bool outputsOff() {
  return pinValues[hardware_pins::kMotorCw] == LOW &&
         pinValues[hardware_pins::kMotorCcw] == LOW &&
         pinValues[hardware_pins::kMovementLed] == LOW;
}

void reset() {
  rotor = virtual_rotor::Rotor{virtual_rotor::PositionSource::INVALID};
  manual_motor_control::begin();
  startupSelfTest = false;  // Fixture represents normal operation after startup.
  diagnostic_leds::setRotorMoving(false);
}
}

int lwip_sendto(int, const void* data, size_t size, int, const sockaddr*, size_t) {
  if (size >= sizeof(lastReply)) return -1;
  std::memcpy(lastReply, data, size);
  lastReply[size] = '\0';
  return size;
}

int lwip_recvmsg(int, msghdr* datagram, int) {
  const char query[] = "<PST>AZ?</PST>";
  std::memcpy(datagram->msg_iov->iov_base, query, sizeof(query) - 1);
  auto* source = static_cast<sockaddr_in*>(datagram->msg_name);
  source->sin_addr.s_addr = htonl(azimuth_control::kKnobIPv4);
  source->sin_port = htons(12001);
  return sizeof(query) - 1;
}

extern "C" int check() {
  using namespace virtual_rotor;
  // Compare only the changed PARK/GO boundary; do not rerun broad GO tests.
  const int nearZero[] = {2500, 2000, 21, 1};
  for (int position : nearZero) {
    Rotor parkRotor{PositionSource::INVALID};
    parkRotor.setMeasuredPosition(position, 0, 100, true, true, true, true);
    if (!parkRotor.park(0)) return 1;
    parkRotor.update(0);
    if (parkRotor.state != State::PARKING || parkRotor.lastDirection != Direction::CCW ||
        parkRotor.target != 0 || parkRotor.actual != position) return 2;
    parkRotor.setMeasuredPosition(0, 20, 100, true, true, true, true);
    parkRotor.update(20);
    if (parkRotor.state != State::STOPPED || parkRotor.parkRequested) return 3;
    Rotor goRotor{PositionSource::INVALID};
    goRotor.setMeasuredPosition(position, 0, 100, true, true, true, true);
    goRotor.go(0, 0);
    goRotor.update(0);
    if (goRotor.state != State::STOPPED) return 4;
  }

  reset();
  measured(400, 200);  // Actual accepted calibration: 0.0750 V -> 2.000 degrees.
  if (measuredAzimuth != 2000 || !rotor.park(200)) return 5;
  control(200);
  if (rotor.state != State::PARKING || pinValues[hardware_pins::kMotorCcw] != HIGH ||
      pinValues[hardware_pins::kMotorCw] != LOW ||
      pinValues[hardware_pins::kMovementLed] != HIGH) return 6;
  measured(320, 220);
  control(220);
  measured(305, 240);
  control(240);
  if (rotor.state != State::PARKING || measuredAzimuth != 21) return 7;
  measured(304, 260);
  control(260);
  receivePacket(260);
  if (rotor.state != State::STOPPED || !outputsOff() || measuredAzimuth != 0 ||
      std::strcmp(lastReply, "AZ:0.0\r") != 0) return 8;
  // A subsequent explicit GO is accepted and retains the direction-reversal pause.
  if (!rotor.go(90000, 280)) return 9;
  control(280);
  control(281);
  if (pinValues[hardware_pins::kMotorCw] != LOW ||
      pinValues[hardware_pins::kMotorCcw] != LOW) return 10;
  measured(304, 5260);
  control(5260);
  if (pinValues[hardware_pins::kMotorCw] != HIGH ||
      pinValues[hardware_pins::kMotorCcw] != LOW) return 11;
  pstrotator::stop(5261);
  control(5261);
  if (!outputsOff()) return 12;

  // Raw lower-limit veto wins even while the unchanged median still reports 2 degrees.
  reset();
  measured(400, 200);
  rotor.park(200);
  control(200);
  filter.push(304, 220);
  updatePosition(220);
  control(220);
  receivePacket(220);
  if (rotor.state != State::STOPPED || !outputsOff() || measuredAzimuth != 2000 ||
      std::strcmp(lastReply, "AZ:2.0\r") != 0) return 13;
  filter.push(400, 240);
  updatePosition(240);
  control(240);
  if (!outputsOff() || rotor.state != State::STOPPED) return 14;

  // PARK remains bounded and aborts on STOP, stale feedback or ADC loss.
  reset();
  measured(400, 200);
  rotor.park(200);
  control(200);
  pstrotator::stop(201);
  control(201);
  if (!outputsOff() || rotor.parkRequested) return 15;
  reset();
  measured(400, 200);
  rotor.park(200);
  control(200);
  updatePosition(301);
  control(301);
  if (!rotor.faultLatched || !outputsOff()) return 16;
  reset();
  measured(400, 200);
  rotor.park(200);
  control(200);
  filter.clear();
  updatePosition(201);
  control(201);
  if (!rotor.faultLatched || !outputsOff()) return 17;
  reset();
  measured(400, 200);
  rotor.park(200);
  control(200);
  measured(400, 200 + kAutomaticMovementTimeoutMs);
  control(200 + kAutomaticMovementTimeoutMs);
  if (!rotor.faultLatched || !outputsOff()) return 18;
  return simultaneousMotorOutputs ? 19 : 0;
}
