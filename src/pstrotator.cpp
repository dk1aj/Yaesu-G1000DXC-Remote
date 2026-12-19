#include "pstrotator.h"
#include "azimuth_control.h"
#include "ads1115_i2c.h"
#include "manual_motor_control.h"
#include "position_calibration.h"

#include <Arduino.h>
#include <WiFi.h>
#include <lwip/sockets.h>

#include <cerrno>
#include <cstdio>
#include <cstring>

namespace {
constexpr uint16_t kPort = 12000;
constexpr uint16_t kReplyPort = 12001;
constexpr unsigned long kRetryMs = 1000;
constexpr int kSerialReserve = 128;
// Let even the largest pending WS report fit before adding more PST traffic.
constexpr int kWsRoom = 3072;
constexpr unsigned long kStatusIntervalMs = 1000;
// One unfragmented IPv4 datagram on a 1500-byte MTU, excluding IP and UDP headers.
constexpr size_t kCapacity = 1500 - 20 - 8;
constexpr char kFooter[] = "\r\n========================================\r\n"
                           "Movement requires valid measured position\r\n"
                           "========================================\r\n";

int listener = -1;
IPAddress localAddress;
bool retryPending = false;
unsigned long lastAttempt = 0;
uint8_t payload[kCapacity];
char report[2 * kCapacity + 512];
size_t pending = 0;
virtual_rotor::Rotor rotor{virtual_rotor::PositionSource::INVALID};
unsigned long lastStatusAt = 0;
// Current ADC feedback stays observable even when motor control has latched a fault.
int measuredAzimuth = -1;  // Mechanical millidegrees; -1 means unavailable.
unsigned long positionSampledAt = 0;

bool feedbackValid(unsigned long now) {
  return virtual_rotor::valid(measuredAzimuth) &&
         now - positionSampledAt <= ads1115_i2c::kMaximumSampleAgeMs;
}

int geographicAzimuth() {
  return measuredAzimuth % virtual_rotor::kTurn;  // Call only with valid feedback.
}

const char* directionName() {
  switch (manual_motor_control::direction()) {
    case manual_motor_control::Direction::CW: return "CW";
    case manual_motor_control::Direction::CCW: return "CCW";
    default: return "STOP";
  }
}

void updatePosition(unsigned long now) {
  const ads1115_i2c::Measurement sample = ads1115_i2c::measurement(now);
  int angle = 0;
  const bool calibrated = sample.valid &&
                          now - sample.sampledAt <= ads1115_i2c::kMaximumSampleAgeMs &&
                          position_calibration::voltageToMillidegrees(sample.volts, sample.median, angle);
  measuredAzimuth = calibrated ? angle : -1;
  positionSampledAt = sample.sampledAt;
  const bool qualified = calibrated && position_calibration::feedbackQualified(sample.raw);
  // Keep the latest unfiltered endstop veto independent of the median.
  rotor.rawLowerLimit = sample.raw <= position_calibration::kLowerEndpointReferenceRaw;
  rotor.rawUpperLimit = ads1115_i2c::rawToVolts(sample.raw) >= position_calibration::kUpperReferenceVolts;
  rotor.setMeasuredPosition(angle, sample.sampledAt, ads1115_i2c::kMaximumSampleAgeMs,
                            sample.valid, sample.valid, qualified, calibrated);
}

void updateAutomaticOutput(unsigned long now) {
  if (rotor.faultLatched) {
    manual_motor_control::stop(now);
    return;
  }
  if (rotor.state == virtual_rotor::State::MOVING_CW) {
    if (!rotor.directionAllowed(virtual_rotor::Direction::CW, now)) {
      rotor.failSafe();
      manual_motor_control::stop(now);
      return;
    }
    manual_motor_control::requestAutomatic(manual_motor_control::Direction::CW, now, false);
  } else if (rotor.state == virtual_rotor::State::MOVING_CCW ||
             rotor.state == virtual_rotor::State::PARKING) {
    if (!rotor.directionAllowed(virtual_rotor::Direction::CCW, now)) {
      rotor.failSafe();
      manual_motor_control::stop(now);
      return;
    }
    manual_motor_control::requestAutomatic(manual_motor_control::Direction::CCW, now, false);
  } else {
    manual_motor_control::stopAutomatic(now);
  }
}

void printPositionStatus(unsigned long now) {
  if (now - lastStatusAt < kStatusIntervalMs) return;
  // The bounded status block fits in 1024 bytes. Skip logging instead of
  // blocking ADC polling or UDP processing behind a full UART buffer.
  if (Serial.availableForWrite() < 1024 + kSerialReserve) return;
  lastStatusAt = now;
  const bool valid = feedbackValid(now);
  const bool controlValid = rotor.positionValid(now);
  const long deviation = valid ? static_cast<long>(rotor.target) - measuredAzimuth : 0;
  const unsigned long elapsed = manual_motor_control::elapsedMs(now);
  const unsigned long limit = manual_motor_control::lastMovementAutomatic()
                                  ? manual_motor_control::kMaximumAutomaticMoveMs
                                  : manual_motor_control::kMaximumMoveMs;
  Serial.println("========================================");
  Serial.printf("Target Azimuth      : %.3f deg\n", rotor.target / 1000.0f);
  if (valid) {
    Serial.printf("Mechanical Azimuth  : %.3f deg\n", measuredAzimuth / 1000.0f);
    Serial.printf("Geographic Azimuth  : %.3f deg\n", geographicAzimuth() / 1000.0f);
  } else {
    Serial.println("Mechanical Azimuth  : INVALID");
    Serial.println("Geographic Azimuth  : INVALID");
  }
  Serial.printf("Position Valid      : %s\n", valid ? "YES" : "NO");
  if (valid) Serial.printf("Deviation      : %+.3f deg\n", deviation / 1000.0f);
  else Serial.println("Deviation      : INVALID");
  Serial.printf("Direction      : %s\n", directionName());
  Serial.printf("Movement time  : %lu / %lu ms (%s)\n", elapsed, limit,
                manual_motor_control::lastMovementAutomatic() ? "AUTOMATIC" : "MANUAL");
  Serial.printf("Rotor Control  : %s\n",
                rotor.faultLatched ? "FAULT" : controlValid ? "AVAILABLE" : "UNAVAILABLE (position)");
  Serial.printf("Position       : %s; calibration ACCEPTED\n",
                valid ? "MEASURED VALID" : "INVALID");
  Serial.printf("Automatic Positioning: %s\n",
                controlValid && !rotor.faultLatched && position_calibration::kInputQualified
                    ? "AVAILABLE" : "UNAVAILABLE (position or fault)");
  Serial.println("Electrical compatibility and analog protection: OPERATOR_CONFIRMATION CHECK");
  Serial.println("========================================");
}

bool matches(const char* command, size_t length) {
  return std::strlen(command) == length && std::memcmp(payload, command, length) == 0;
}

int replyPosition(sockaddr_in destination, unsigned long now, char* reply, size_t capacity) {
  if (!feedbackValid(now)) return EINVAL;
  destination.sin_port = htons(kReplyPort);
  // Normalize again after rounding so 359.950..359.999 degrees never sends 360.0.
  const int tenths = ((geographicAzimuth() + 50) / 100) % (virtual_rotor::kTurn / 100);
  const int size = std::snprintf(reply, capacity, "AZ:%d.%d\r",
                                 tenths / 10, tenths % 10);
  if (size <= 0 || static_cast<size_t>(size) >= capacity) return EINVAL;
  const int sent = lwip_sendto(listener, reply, size, MSG_DONTWAIT,
                               reinterpret_cast<const sockaddr*>(&destination), sizeof(destination));
  return sent == size ? 0 : (sent < 0 ? errno : EIO);
}

void closeListener() {
  if (listener >= 0) {
    lwip_close(listener);
    listener = -1;
  }
}

void startListener(unsigned long now) {
  lastAttempt = now;
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(kPort);
  address.sin_addr.s_addr = static_cast<uint32_t>(localAddress);
  listener = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  const char* step = listener < 0 ? "socket" : "bind";
  char status[64] = "READY";
  if (listener < 0 ||
      lwip_bind(listener, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
    const int error = errno;
    closeListener();
    std::snprintf(status, sizeof(status), "FAILED (%s, errno %d)", step, error);
  }
  retryPending = listener < 0;
  // Queue diagnostics independently of opening the socket. UART congestion
  // must never prevent the Knob from obtaining stationary position feedback.
  pending = std::snprintf(
      report, sizeof(report),
      "========================================\r\n"
      "PSTROTATOR UDP LISTENER\r\n"
      "========================================\r\n"
      "Listening port : %u\r\nStatus         : %s\r\n"
      "Movement requires valid measured position\r\n"
      "========================================\r\n", kPort, status);
}

void receivePacket(unsigned long now) {
  sockaddr_in source{};
  iovec buffer{payload, sizeof(payload)};
  msghdr datagram{};
  datagram.msg_name = &source;
  datagram.msg_namelen = sizeof(source);
  datagram.msg_iov = &buffer;
  datagram.msg_iovlen = 1;
  const int length = lwip_recvmsg(listener, &datagram, MSG_DONTWAIT);
  if (length < 0) {
    const int error = errno;
    if (error != EAGAIN && error != EWOULDBLOCK && error != EINTR) {
      pending = std::snprintf(report, sizeof(report),
                              "PSTROTATOR RX FAILED (recvmsg, errno %d)\r\n", error);
      closeListener();
      lastAttempt = now;
      retryPending = true;
    }
    return;
  }

  // lwIP reports the original length even if only a prefix fits.
  const bool oversized = static_cast<size_t>(length) > sizeof(payload);
  const bool truncated = oversized || (datagram.msg_flags & MSG_TRUNC);
  const size_t captured = oversized ? sizeof(payload) : length;
  bool binary = false;
  for (size_t i = 0; i < captured; ++i) {
    if (payload[i] < 0x20 || payload[i] > 0x7e) {
      binary = true;
      break;
    }
  }

  const IPAddress ip(source.sin_addr.s_addr);
  const uint32_t sourceIPv4 = ntohl(source.sin_addr.s_addr);
  const uint16_t sourcePort = ntohs(source.sin_port);
  const char* commandSource = sourceIPv4 == azimuth_control::kKnobIPv4 &&
                                      sourcePort == azimuth_control::kKnobPort ? "KNOB" : "OTHER";
  char warning[96] = {};
  if (truncated) {
    std::snprintf(warning, sizeof(warning),
                  "Status           : %sTRUNCATED / REJECTED (captured %u bytes)\r\n",
                  oversized ? "OVERSIZED / " : "", static_cast<unsigned>(captured));
  }
  pending = std::snprintf(report, sizeof(report),
                          "========================================\r\n"
                          "PSTROTATOR RX\r\n"
                          "========================================\r\n"
                          "Timestamp        : %lu ms\r\n"
                          "Source IP        : %u.%u.%u.%u\r\n"
                          "Source port      : %u\r\nDestination port : %u\r\n"
                          "Payload length   : %d\r\n%s%sPayload          : ",
                          now, ip[0], ip[1], ip[2], ip[3], ntohs(source.sin_port), kPort,
                          length, warning, binary ? "Encoding         : HEX\r\n" : "");
  const size_t encoded = binary ? 2 * captured : captured;
  if (pending > sizeof(report) - encoded - (sizeof(kFooter) - 1)) {
    pending = std::snprintf(report, sizeof(report),
                            "PSTROTATOR RX REJECTED (report too long, %d bytes)\r\n", length);
    return;
  }
  if (binary) {
    constexpr char hex[] = "0123456789ABCDEF";
    for (size_t i = 0; i < captured; ++i) {
      report[pending++] = hex[payload[i] >> 4];
      report[pending++] = hex[payload[i] & 15];
    }
  } else {
    std::memcpy(report + pending, payload, captured);
    pending += captured;
  }
  const char* command = nullptr;
  const char* targetSource = nullptr;
  const char* tx = "NOT REQUESTED";
  char positionReply[16] = {};
  azimuth_control::Diagnostics diagnostics{};
  int error = 0;
  if (!truncated) {
    if (matches("<PST>AZ?</PST>", captured)) {
      command = "AZ?";
      if (feedbackValid(now)) {
        error = replyPosition(source, now, positionReply, sizeof(positionReply));
        tx = error == 0 ? "OK" : "FAILED";
        // The datagram already includes CR; replace it only in the log copy.
        if (error == 0) positionReply[std::strlen(positionReply) - 1] = '\0';
      } else {
        const auto sample = ads1115_i2c::measurement(now);
        tx = sample.count && !sample.valid
                 ? "NOT SENT (FILTER FILLING)"
                 : "NOT SENT (POSITION INVALID)";
      }
    } else {
      const auto action = azimuth_control::apply(payload, captured, sourceIPv4, sourcePort,
                                                 now, rotor, &diagnostics);
      if (action == azimuth_control::Command::Stop) {
        manual_motor_control::stop(now);
        command = "STOP";
      } else if (action == azimuth_control::Command::Park) {
        command = "PARK";
        targetSource = "PARK (MECHANICAL 0)";
      } else if (action != azimuth_control::Command::Rejected) {
        command = "GO";
        targetSource = action == azimuth_control::Command::GoWs ? "WS" : "KNOB";
      }
    }
  }
  if (command != nullptr) {
    char actualText[32] = "INVALID";
    char requestedText[32] = "NOT REQUESTED";
    char txError[24] = {};
    if (error != 0 || std::strcmp(tx, "OK") == 0) {
      std::snprintf(txError, sizeof(txError), " (errno %d)", error);
    }
    char geographicText[32] = "INVALID";
    if (feedbackValid(now)) {
      std::snprintf(actualText, sizeof(actualText), "%.3f deg", measuredAzimuth / 1000.0);
      std::snprintf(geographicText, sizeof(geographicText), "%.3f deg", geographicAzimuth() / 1000.0);
    }
    if (diagnostics.requestedTarget >= 0) {
      std::snprintf(requestedText, sizeof(requestedText), "%.3f deg",
                    diagnostics.requestedTarget / 1000.0);
    }
    pending += std::snprintf(report + pending, sizeof(report) - pending,
                             "\r\nCommand          : %s"
                             "\r\nCommand source   : %s"
                             "\r\nRequested target : %s"
                             "\r\nWS target        : %s%s%s"
                             "\r\nPosition source  : %s"
                             "\r\nPosition valid   : %s"
                             "\r\nMechanical Azimuth: %s"
                             "\r\nGeographic Azimuth: %s"
                             "\r\nTarget azimuth   : %.3f deg"
                             "\r\nDirection        : %s"
                             "\r\nAuthorization    : %s"
                             "\r\nMovement         : %s"
                             "\r\nUDP TX           : %s%s",
                             command, commandSource, requestedText,
                             diagnostics.wsTargetChecked
                                 ? (diagnostics.wsTargetValid ? "VALID" : "NONE") : "NOT USED",
                             targetSource ? "\r\nTarget source    : " : "",
                             targetSource ? targetSource : "",
                             feedbackValid(now) ? "MEASURED" : "INVALID",
                             feedbackValid(now) ? "YES" : "NO",
                             actualText, geographicText, rotor.target / 1000.0, directionName(),
                             std::strcmp(command, "GO") == 0 ||
                             std::strcmp(command, "PARK") == 0 ? "ACCEPTED" : "NOT REQUIRED",
                             std::strcmp(command, "AZ?") == 0 ? "NOT REQUESTED" :
                             std::strcmp(command, "STOP") == 0 ? "STOPPED" : "AUTHORIZED",
                             tx, txError);
  } else if (!truncated) {
    char requestedText[32] = "INVALID OR UNAVAILABLE";
    char actualText[32] = "INVALID";
    if (diagnostics.requestedTarget >= 0) {
      std::snprintf(requestedText, sizeof(requestedText), "%.3f deg",
                    diagnostics.requestedTarget / 1000.0);
    }
    if (feedbackValid(now)) {
      std::snprintf(actualText, sizeof(actualText), "%.3f deg", measuredAzimuth / 1000.0);
    }
    const size_t room = sizeof(report) - pending - (sizeof(kFooter) - 1);
    if (room > 1) {
      const int written = std::snprintf(report + pending, room,
                                        "\r\nCommand          : REJECTED"
                                        "\r\nCommand source   : %s"
                                        "\r\nReason           : %s"
                                        "\r\nRequested target : %s"
                                        "\r\nWS target        : %s"
                                        "\r\nPosition source  : %s"
                                        "\r\nPosition valid   : %s"
                                        "\r\nMechanical Azimuth: %s"
                                        "\r\nAuthorization    : %s"
                                        "\r\nMovement         : REJECTED",
                                        commandSource,
                                        diagnostics.rejectionReason ? diagnostics.rejectionReason
                                                                    : "TRUNCATED OR INVALID COMMAND",
                                        requestedText,
                                        diagnostics.wsTargetChecked
                                            ? (diagnostics.wsTargetValid ? "VALID" : "NONE")
                                            : "NOT CHECKED",
                                        feedbackValid(now) ? "MEASURED" : "INVALID",
                                        feedbackValid(now) ? "YES" : "NO",
                                        actualText,
                                        std::strcmp(commandSource, "KNOB") == 0 ? "ACCEPTED" : "REJECTED");
      if (written > 0) pending += static_cast<size_t>(written) < room ? written : room - 1;
    }
  }
  // Log the successful datagram, rendering its terminating carriage return visibly.
  const size_t txRoom = sizeof(report) - pending - (sizeof(kFooter) - 1);
  if (txRoom > 1) {
    const int written = std::strcmp(tx, "OK") == 0
                            ? std::snprintf(report + pending, txRoom,
                                            "\r\nPSTROTATOR TX       : %s<CR>", positionReply)
                            : std::snprintf(report + pending, txRoom,
                                            "\r\nPSTROTATOR TX       : NOT SENT");
    if (written > 0) pending += static_cast<size_t>(written) < txRoom ? written : txRoom - 1;
  }
  std::memcpy(report + pending, kFooter, sizeof(kFooter) - 1);
  pending += sizeof(kFooter) - 1;
}
}

bool pstrotator::isMoving() {
  return rotor.state == virtual_rotor::State::MOVING_CW ||
         rotor.state == virtual_rotor::State::MOVING_CCW ||
         rotor.state == virtual_rotor::State::PARKING;
}

bool pstrotator::faulted() {
  return rotor.faultLatched;
}

bool pstrotator::requestManual(manual_motor_control::Direction direction, unsigned long now) {
  updatePosition(now);
  if (isMoving()) return false;
  const auto rotorDirection = direction == manual_motor_control::Direction::CW
                                  ? virtual_rotor::Direction::CW
                                  : virtual_rotor::Direction::CCW;
  if (direction == manual_motor_control::Direction::NONE ||
      !rotor.directionAllowed(rotorDirection, now)) return false;
  return manual_motor_control::request(direction, now, false);
}

void pstrotator::stop(unsigned long now) {
  rotor.stopAt(now);
  manual_motor_control::stop(now);
}

void pstrotator::update(unsigned long now) {
  updatePosition(now);
  rotor.update(now);
  if (!manual_motor_control::automatic()) {
    const auto direction = manual_motor_control::direction();
    const auto rotorDirection = direction == manual_motor_control::Direction::CW
                                    ? virtual_rotor::Direction::CW
                                    : virtual_rotor::Direction::CCW;
    if (direction != manual_motor_control::Direction::NONE &&
        !rotor.directionAllowed(rotorDirection, now)) {
      manual_motor_control::stop(now);
    }
  }
  updateAutomaticOutput(now);
  printPositionStatus(now);
  const IPAddress ip = WiFi.status() == WL_CONNECTED ? WiFi.localIP() : IPAddress{};
  if (ip != localAddress) {
    closeListener();
    localAddress = ip;
    retryPending = false;
  }

  // Under UART backpressure coalesce reports, but keep receiving STOP and position queries.
  if (pending != 0) {
    const int room = Serial.availableForWrite();
    if (room >= kWsRoom && room >= static_cast<int>(pending) + kSerialReserve) {
      Serial.write(reinterpret_cast<const uint8_t*>(report), pending);
      pending = 0;
    }
  }
  if (ip == IPAddress{}) {
    return;
  }
  if (listener < 0) {
    // Socket readiness is independent of diagnostic output availability.
    if (!retryPending || now - lastAttempt >= kRetryMs) {
      startListener(now);
    }
    return;
  }
  receivePacket(now);
}
