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
                           "Rotor Control    : ENABLED (measured position required)\r\n"
                           "Automatic Positioning: BLOCKED (A0 qualification pending)\r\n"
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
                          position_calibration::voltageToMillidegrees(sample.volts, angle);
  const bool qualified = calibrated && position_calibration::kInputQualified;
  rotor.setMeasuredPosition(angle, sample.sampledAt, ads1115_i2c::kMaximumSampleAgeMs,
                            sample.valid, sample.valid, qualified, calibrated);
}

void updateAutomaticOutput(unsigned long now) {
  if (rotor.faultLatched) {
    manual_motor_control::stop(now);
    return;
  }
  if (rotor.state == virtual_rotor::State::MOVING_CW) {
    manual_motor_control::requestAutomatic(manual_motor_control::Direction::CW, now, false);
  } else if (rotor.state == virtual_rotor::State::MOVING_CCW ||
             rotor.state == virtual_rotor::State::PARKING) {
    manual_motor_control::requestAutomatic(manual_motor_control::Direction::CCW, now, false);
  } else {
    manual_motor_control::stopAutomatic(now);
  }
}

void printPositionStatus(unsigned long now) {
  if (now - lastStatusAt < kStatusIntervalMs) return;
  lastStatusAt = now;
  const ads1115_i2c::Measurement sample = ads1115_i2c::measurement(now);
  const bool valid = rotor.positionValid(now);
  const long deviation = valid ? static_cast<long>(rotor.target) - rotor.actual : 0;
  const unsigned long elapsed = manual_motor_control::elapsedMs(now);
  const unsigned long limit = manual_motor_control::lastMovementAutomatic()
                                  ? manual_motor_control::kMaximumAutomaticMoveMs
                                  : manual_motor_control::kMaximumMoveMs;
  Serial.println("========================================");
  Serial.printf("Target azimuth : %.3f deg\n", rotor.target / 1000.0f);
  if (sample.valid) Serial.printf("ADC voltage    : %.4f V\n", sample.volts);
  else Serial.println("ADC voltage    : INVALID");
  if (valid) Serial.printf("Actual azimuth : %.3f deg\n", rotor.actual / 1000.0f);
  else Serial.println("Actual azimuth : INVALID");
  if (valid) Serial.printf("Deviation      : %+.3f deg\n", deviation / 1000.0f);
  else Serial.println("Deviation      : INVALID");
  Serial.printf("Direction      : %s\n", directionName());
  Serial.printf("Movement time  : %lu / %lu ms (%s)\n", elapsed, limit,
                manual_motor_control::lastMovementAutomatic() ? "AUTOMATIC" : "MANUAL");
  Serial.printf("Rotor Control  : %s\n", rotor.faultLatched ? "FAULT" : "ENABLED");
  Serial.printf("Position       : %s; calibration PROVISIONAL\n",
                valid ? "MEASURED VALID" : "INVALID (A0 qualification pending)");
  Serial.println("Technical Readiness: BLOCKED pending electrical commissioning");
  Serial.println("========================================");
}

bool matches(const char* command, size_t length) {
  return std::strlen(command) == length && std::memcmp(payload, command, length) == 0;
}

int replyPosition(sockaddr_in destination) {
  destination.sin_port = htons(kReplyPort);
  const int tenths = (rotor.actual + 50) / 100;
  char reply[16];
  const int size = std::snprintf(reply, sizeof(reply), "AZ:%d.%d\r", tenths / 10, tenths % 10);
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
  const size_t size = std::snprintf(
      report, sizeof(report),
      "========================================\r\n"
      "PSTROTATOR UDP LISTENER\r\n"
      "========================================\r\n"
      "Listening port : %u\r\nStatus         : %s\r\n"
      "Rotor Control  : ENABLED (measured position required)\r\n"
      "Automatic Positioning: BLOCKED (A0 qualification pending)\r\n"
      "========================================\r\n", kPort, status);
  Serial.write(reinterpret_cast<const uint8_t*>(report), size);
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
  int error = 0;
  if (!truncated) {
    if (matches("<PST>AZ?</PST>", captured)) {
      command = "AZ?";
      error = replyPosition(source);
      tx = error == 0 ? "OK" : "FAILED";
    } else {
      const auto action = azimuth_control::apply(payload, captured, ntohl(source.sin_addr.s_addr),
                                                 ntohs(source.sin_port), now, rotor);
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
    pending += std::snprintf(report + pending, sizeof(report) - pending,
                             "\r\nCommand          : %s%s%s"
                             "\r\nPosition source  : %s"
                             "\r\nActual azimuth   : %.3f deg"
                             "\r\nTarget azimuth   : %.3f deg"
                             "\r\nDirection        : %s"
                             "\r\nUDP TX           : %s (errno %d)",
                             command, targetSource ? "\r\nTarget source    : " : "",
                             targetSource ? targetSource : "",
                             rotor.source == virtual_rotor::PositionSource::MEASURED ? "MEASURED" : "INVALID",
                             rotor.actual / 1000.0, rotor.target / 1000.0, directionName(),
                             tx, error);
  } else if (!truncated) {
    constexpr char rejected[] = "\r\nCommand          : REJECTED";
    if (pending + sizeof(rejected) - 1 + sizeof(kFooter) - 1 <= sizeof(report)) {
      std::memcpy(report + pending, rejected, sizeof(rejected) - 1);
      pending += sizeof(rejected) - 1;
    }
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

void pstrotator::stop(unsigned long now) {
  rotor.stopAt(now);
  manual_motor_control::stop(now);
}

void pstrotator::update(unsigned long now) {
  updatePosition(now);
  rotor.update(now);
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
    // Emit the start result immediately so a later IP change cannot leave a stale READY.
    if ((!retryPending || now - lastAttempt >= kRetryMs) && Serial.availableForWrite() >= 512) {
      startListener(now);
    }
    return;
  }
  receivePacket(now);
}
