// Offline integration test: supply Arduino, Wire, WiFi and lwIP substitutes.
// Include production implementations to exercise private request/feedback paths.
#include "../src/ads1115_i2c.cpp"
#include "../src/pstrotator.cpp"
#include "../src/azimuth_control.cpp"

namespace {
char sentPayload[16];
unsigned sends = 0;
bool destinationValid = true;
bool failSend = false;
bool shortSend = false;
bool oversizedRequest = false;

bool contains(const char* text, const char* expected) {
  const size_t size = std::strlen(expected);
  const size_t length = std::strlen(text);
  for (size_t i = 0; i + size <= length; ++i) {
    if (std::memcmp(text + i, expected, size) == 0) return true;
  }
  return false;
}

void fill(int16_t raw) {
  Wire.raw = raw;
  Wire.cfg = 0xc183;
  Wire.fail = 0;
  ads1115_i2c::begin();
  for (unsigned long t = 0; t < 200; t += 20) {
    ads1115_i2c::update(t);
    ads1115_i2c::update(t + 8);
  }
  updatePosition(188);
}
}

int lwip_sendto(int, const void* bytes, size_t size, int, const sockaddr* address, size_t) {
  ++sends;
  const auto* destination = reinterpret_cast<const sockaddr_in*>(address);
  destinationValid = destinationValid && ntohs(destination->sin_port) == 12001 &&
                     ntohl(destination->sin_addr.s_addr) == azimuth_control::kKnobIPv4;
  if (size >= sizeof(sentPayload)) return -1;
  std::memcpy(sentPayload, bytes, size);
  sentPayload[size] = '\0';
  if (failSend) { errno = EIO; return -1; }
  return shortSend ? size - 1 : size;
}

int lwip_recvmsg(int, msghdr* datagram, int) {
  const char request[] = "<PST>AZ?</PST>";
  auto* source = static_cast<sockaddr_in*>(datagram->msg_name);
  source->sin_addr.s_addr = htonl(azimuth_control::kKnobIPv4);
  source->sin_port = htons(12001);
  if (oversizedRequest) {
    auto* out = static_cast<uint8_t*>(datagram->msg_iov->iov_base);
    for (size_t i = 0; i < datagram->msg_iov->iov_len; ++i) out[i] = 0;
    datagram->msg_flags = MSG_TRUNC;
    return datagram->msg_iov->iov_len + 1;
  }
  std::memcpy(datagram->msg_iov->iov_base, request, sizeof(request) - 1);
  return sizeof(request) - 1;
}

void manual_motor_control::stop(uint32_t) {}
manual_motor_control::Direction manual_motor_control::direction() { return Direction::NONE; }
uint32_t manual_motor_control::elapsedMs(uint32_t) { return 0; }
bool manual_motor_control::lastMovementAutomatic() { return false; }

extern "C" int check() {
  struct Case { int mechanical; const char* response; };
  const Case cases[] = {
      {0, "AZ:0.0\r"}, {2000, "AZ:2.0\r"}, {90000, "AZ:90.0\r"},
      {180000, "AZ:180.0\r"}, {270000, "AZ:270.0\r"}, {359000, "AZ:359.0\r"},
      {360000, "AZ:0.0\r"}, {390000, "AZ:30.0\r"}, {450000, "AZ:90.0\r"},
      {359949, "AZ:359.9\r"}, {359950, "AZ:0.0\r"}, {359999, "AZ:0.0\r"},
      {360001, "AZ:0.0\r"}, {1, "AZ:0.0\r"}};
  for (const auto& test : cases) {
    // Test serialization independently of the ADC's finite angular resolution.
    measuredAzimuth = test.mechanical;
    positionSampledAt = 100;
    const unsigned before = sends;
    receivePacket(100);
    if (sends != before + 1 || std::strcmp(sentPayload, test.response) != 0 ||
        !destinationValid) return 1;
    // ORDER #050 removes the temporary ORDER #049 response-only offset.
    if (measuredAzimuth != test.mechanical ||
        contains(report, "TEMP ORDER #049")) return 16;
    if (!contains(report, "PSTROTATOR TX       : AZ:") ||
        !contains(report, "<CR>") || contains(report, "AZ:-") ||
        contains(report, "AZ:360.0")) return 2;
  }
  const int invalidPositions[] = {-1, -1000, 450001};
  for (int invalid : invalidPositions) {
    measuredAzimuth = invalid;
    const unsigned before = sends;
    receivePacket(100);
    if (sends != before) return 15;
  }

  // The actual ADC driver/calibration must provide both endpoint replies.
  rotor = virtual_rotor::Rotor{virtual_rotor::PositionSource::INVALID};
  fill(240);
  receivePacket(188);
  if (!feedbackValid(188) || measuredAzimuth != 0 ||
      rotor.actual != 0 || geographicAzimuth() != 0 ||
      std::strcmp(sentPayload, "AZ:0.0\r") != 0) return 3;
  Serial.clear();
  // Refresh only the diagnostic time; the measured mechanical value stays zero.
  positionSampledAt = 1000;
  lastStatusAt = 0;
  printPositionStatus(1000);
  if (!contains(Serial.output, "Mechanical Azimuth  : 0.000 deg") ||
      !contains(Serial.output, "Geographic Azimuth  : 0.000 deg")) return 17;
  fill(24272);
  receivePacket(188);
  if (measuredAzimuth != 450000 || rotor.actual != 450000 ||
      geographicAzimuth() != 90000 || std::strcmp(sentPayload, "AZ:90.0\r") != 0) return 4;

  // A motion fault blocks GO but must not freeze fresh measured feedback.
  rotor.failSafe();
  fill(20960);  // Accepted 3.9300 V reference: mechanical 390, geographic 30.
  receivePacket(188);
  if (!rotor.faultLatched || rotor.go(90000, 188) ||
      rotor.directionAllowed(virtual_rotor::Direction::CW, 188) ||
      rotor.directionAllowed(virtual_rotor::Direction::CCW, 188) ||
      measuredAzimuth != 390000 || std::strcmp(sentPayload, "AZ:30.0\r") != 0) return 5;
  Serial.clear();
  lastStatusAt = 0;
  positionSampledAt = 1000;
  printPositionStatus(1000);
  if (!contains(Serial.output, "Mechanical Azimuth  : 390.000 deg") ||
      !contains(Serial.output, "Geographic Azimuth  : 30.000 deg") ||
      !contains(Serial.output, "Target Azimuth      : 450.000 deg") ||
      !contains(Serial.output, "Position Valid      : YES") ||
      !contains(Serial.output, "Rotor Control  : FAULT")) return 6;
  Serial.clear();
  printDiagnostics();
  if (!contains(Serial.output, "ADC Voltage         : 3.9300 V")) return 7;

  // New feedback freshness gate, including rollover, independent of motor state.
  positionSampledAt = UINT32_MAX - 49;
  if (!feedbackValid(50) || feedbackValid(51)) return 8;
  const unsigned before = sends;
  receivePacket(51);
  if (sends != before || !contains(report, "PSTROTATOR TX       : NOT SENT")) return 9;

  fill(240);
  Wire.fail = 1;
  ads1115_i2c::update(200);
  updatePosition(200);
  receivePacket(200);
  if (sends != before || feedbackValid(200)) return 10;
  // No fallback to a simulated or old rotor value when ADC feedback is missing.
  rotor = virtual_rotor::Rotor{90000, 90000, 200};
  receivePacket(200);
  if (sends != before) return 11;

  fill(24272);
  failSend = true;
  receivePacket(188);
  if (!contains(report, "UDP TX           : FAILED (errno 5)") ||
      !contains(report, "PSTROTATOR TX       : NOT SENT")) return 12;
  failSend = false;
  shortSend = true;
  receivePacket(188);
  if (!contains(report, "UDP TX           : FAILED (errno 5)")) return 13;
  shortSend = false;
  oversizedRequest = true;
  receivePacket(188);
  if (pending > sizeof(report)) return 14;
  return 0;
}
