// Offline stationary-feedback regression with controlled ADC, UART and socket fixtures.
#include "../src/ads1115_i2c.cpp"
#include "../src/pstrotator.cpp"
#include "../src/azimuth_control.cpp"

namespace {
unsigned requests = 0;
unsigned replies = 0;
char response[16];
bool addressValid = true;
}

int lwip_recvmsg(int, msghdr* datagram, int) {
  if (!requests) { errno = EAGAIN; return -1; }
  --requests;
  const char query[] = "<PST>AZ?</PST>";
  std::memcpy(datagram->msg_iov->iov_base, query, sizeof(query) - 1);
  auto* source = static_cast<sockaddr_in*>(datagram->msg_name);
  source->sin_addr.s_addr = htonl(azimuth_control::kKnobIPv4);
  source->sin_port = htons(12001);
  return sizeof(query) - 1;
}

int lwip_sendto(int, const void* data, size_t length, int, const sockaddr* address, size_t) {
  ++replies;
  const auto* destination = reinterpret_cast<const sockaddr_in*>(address);
  addressValid = addressValid && ntohs(destination->sin_port) == 12001 &&
                 ntohl(destination->sin_addr.s_addr) == azimuth_control::kKnobIPv4;
  if (length >= sizeof(response)) return -1;
  std::memcpy(response, data, length);
  response[length] = '\0';
  return length;
}

void manual_motor_control::stop(uint32_t) {}
void manual_motor_control::stopAutomatic(uint32_t) {}
bool manual_motor_control::requestAutomatic(Direction, uint32_t, bool) { return false; }
manual_motor_control::Direction manual_motor_control::direction() { return Direction::NONE; }
uint32_t manual_motor_control::elapsedMs(uint32_t) { return 0; }
bool manual_motor_control::lastMovementAutomatic() { return false; }
bool manual_motor_control::automatic() { return false; }

extern "C" int check() {
  unsigned failures = 0;
  // Listener startup must be independent of UART readiness.
  Serial.room = 0;
  listener = -1;
  localAddress = IPAddress(1);
  retryPending = false;
  pstrotator::update(0);
  if (listener < 0) failures |= 1;

  struct Case { int16_t raw; int mechanical; const char* reply; };
  const Case stationary[] = {
      {240, 0, "AZ:0.0\r"},
      {5029, 89994, "AZ:90.0\r"}, // Nearest ADC code to the accepted 0.943 V reference.
      {24272, 450000, "AZ:90.0\r"}};
  for (const auto& test : stationary) {
    rotor = virtual_rotor::Rotor{virtual_rotor::PositionSource::INVALID};
    listener = 1;
    Serial.room = 8192;
    Wire.raw = test.raw;
    Wire.fail = 0;
    Wire.cfg = 0xc183;
    ads1115_i2c::begin();
    Serial.clear();
    Serial.room = 0;
    Serial.blockedWrites = 0;
    lastStatusAt = 0;
    unsigned long latest = 0;
    for (unsigned i = 0; i < 150; ++i) {
      const unsigned long t = i * 20;
      ads1115_i2c::update(t);
      pstrotator::update(t);
      ads1115_i2c::update(t + 8);
      pstrotator::update(t + 8);
      const auto sample = ads1115_i2c::measurement(t + 8);
      if (sample.sampledAt != t + 8 || sample.sampledAt <= latest ||
          sample.raw != test.raw || sample.valid != (i >= 9)) failures |= 4;
      latest = sample.sampledAt;
      const unsigned before = replies;
      // Multiple identical AZ? requests, no new conversion between them.
      requests = 2;
      pstrotator::update(t + 9);
      pstrotator::update(t + 10);
      if (requests || replies != before + (i >= 9 ? 2 : 0)) failures |= 8;
      if (i >= 9 && (!feedbackValid(t + 10) || measuredAzimuth != test.mechanical ||
                     rotor.actual != test.mechanical ||
                     std::strcmp(response, test.reply) != 0)) failures |= 16;
    }
    if (Serial.blockedWrites) failures |= 2;
    // Verify that the complete periodic block fits its nonblocking UART budget.
    Serial.room = 1152;
    Serial.clear();
    printPositionStatus(latest);
    if (!Serial.used || Serial.used > 1024) failures |= 256;
    Serial.room = 0;
    // Reading/polling must not refresh time without a completed conversion.
    const unsigned before = replies;
    pstrotator::update(latest + 100);
    if (!feedbackValid(latest + 100) || positionSampledAt != latest) failures |= 32;
    requests = 1;
    pstrotator::update(latest + 101);
    if (replies != before || feedbackValid(latest + 101)) failures |= 32;
    // Fresh stationary conversions recover, then ADC failure inhibits movement.
    Serial.room = 8192;
    ads1115_i2c::begin();
    for (unsigned long t = 0; t < 200; t += 20) {
      ads1115_i2c::update(t);
      ads1115_i2c::update(t + 8);
    }
    pstrotator::update(188);
    // Exercise only the software state machine; motor GPIO functions are substitutes.
    if (!rotor.go(180000, 188)) failures |= 512;
    rotor.update(188);
    Wire.fail = 1;
    ads1115_i2c::update(200);
    pstrotator::update(200);
    requests = 1;
    const unsigned failedBefore = replies;
    pstrotator::update(201);
    if (replies != failedBefore || feedbackValid(201) || !rotor.faultLatched ||
        rotor.go(180000, 201) ||
        rotor.directionAllowed(virtual_rotor::Direction::CW, 201) ||
        rotor.directionAllowed(virtual_rotor::Direction::CCW, 201)) failures |= 64;
  }
  if (!addressValid) failures |= 128;
  return failures;
}
