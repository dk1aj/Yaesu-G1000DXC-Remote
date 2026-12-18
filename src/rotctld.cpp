#include "rotctld.h"

#include <Arduino.h>
#include <WiFi.h>
#include <lwip/sockets.h>

#include <cerrno>
#include <climits>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "manual_motor_control.h"
#include "pstrotator.h"

namespace {
constexpr uint16_t kPort = 4533;
constexpr unsigned long kRetryMs = 1000;
constexpr size_t kCommandCapacity = 128;
constexpr size_t kLogCapacity = 8;
constexpr int kSerialReserve = 128;
constexpr char kCapabilities[] = "Max Elevation: 0.00\n";
constexpr char kInvalidParameter[] = "RPRT -1\n";
constexpr char kNotImplemented[] = "RPRT -4\n";
constexpr char kNotAvailable[] = "RPRT -11\n";
constexpr char kSuccess[] = "RPRT 0\n";

struct Session {
  int socket = -1;
  char input[128];
  size_t next = 0;
  size_t received = 0;
  char command[kCommandCapacity + 1];
  size_t length = 0;
  bool truncated = false;
  bool malformed = false;
  const char* response = nullptr;
  size_t sent = 0;
};

struct LogRecord {
  char data[256];
  size_t length;
};

Session client;
LogRecord logs[kLogCapacity];
size_t logHead = 0;
size_t logCount = 0;
int listener = -1;
IPAddress listenerIp;
bool attemptedStart = false;
unsigned long lastStart = 0;
int lastStartError = 0;
const char* lastStartStep = nullptr;

// Each update reserves space for the events it can generate before reading TCP.
void queueLog(const char* format, ...) {
  LogRecord& record = logs[(logHead + logCount) % kLogCapacity];
  va_list args;
  va_start(args, format);
  const int length = vsnprintf(record.data, sizeof(record.data), format, args);
  va_end(args);
  if (length > 0 && static_cast<size_t>(length) < sizeof(record.data)) {
    record.length = length;
    ++logCount;
  }
}

void flushLog() {
  if (logCount == 0) {
    return;
  }
  const LogRecord& record = logs[logHead];
  if (Serial.availableForWrite() < static_cast<int>(record.length) + kSerialReserve) {
    return;
  }
  Serial.write(reinterpret_cast<const uint8_t*>(record.data), record.length);
  logHead = (logHead + 1) % kLogCapacity;
  --logCount;
}

bool retrySocket(int error) {
  return error == EAGAIN || error == EWOULDBLOCK || error == EINTR;
}

void closeClient() {
  manual_motor_control::stop(millis());
  if (client.socket >= 0) {
    lwip_close(client.socket);
    client = Session{};
    queueLog("ROTCTLD Client disconnected\n");
  }
}

void startError(const IPAddress& ip, const char* step, int error) {
  if (listener >= 0) {
    lwip_close(listener);
    listener = -1;
  }
  if (lastStartStep == nullptr || std::strcmp(step, lastStartStep) != 0 ||
      error != lastStartError) {
    queueLog("ROTCTLD Server: START FAILED (%s, errno %d)\n"
             "ROTCTLD IP Address: %u.%u.%u.%u\n"
             "ROTCTLD TCP Port: %u\nROTCTLD Rotor: CONFIGURED (valid position required)\n",
             step, error, ip[0], ip[1], ip[2], ip[3], kPort);
  }
  lastStartStep = step;
  lastStartError = error;
}

void startServer(const IPAddress& ip) {
  listener = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (listener < 0) {
    startError(ip, "socket", errno);
    return;
  }
  if (lwip_fcntl(listener, F_SETFL, O_NONBLOCK) < 0) {
    startError(ip, "non-blocking socket", errno);
    return;
  }

  const int reuseAddress = 1;
  if (lwip_setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, &reuseAddress,
                      sizeof(reuseAddress)) < 0) {
    startError(ip, "SO_REUSEADDR", errno);
    return;
  }
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(kPort);
  address.sin_addr.s_addr = static_cast<uint32_t>(ip);
  if (lwip_bind(listener, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
    startError(ip, "bind", errno);
    return;
  }
  if (lwip_listen(listener, 1) < 0) {
    startError(ip, "listen", errno);
    return;
  }
  lastStartStep = nullptr;
  queueLog("ROTCTLD Server: RUNNING\nROTCTLD IP Address: %u.%u.%u.%u\n"
           "ROTCTLD TCP Port: %u\nROTCTLD Client: NOT CONNECTED\n"
           "ROTCTLD Rotor: CONFIGURED (valid position required)\n",
           ip[0], ip[1], ip[2], ip[3], kPort);
}

void acceptClient() {
  sockaddr_in peer{};
  socklen_t addressLength = sizeof(peer);
  const int socket = lwip_accept(listener, reinterpret_cast<sockaddr*>(&peer), &addressLength);
  if (socket < 0) {
    if (!retrySocket(errno)) {
      queueLog("ROTCTLD Server: ACCEPT FAILED (errno %d)\n", errno);
      lwip_close(listener);
      listener = -1;
    }
    return;
  }
  client.socket = socket;
  const IPAddress ip(peer.sin_addr.s_addr);
  queueLog("ROTCTLD Client connected: %u.%u.%u.%u\n", ip[0], ip[1], ip[2], ip[3]);
}

const char* skipSpace(const char* text) {
  return text + std::strspn(text, " \t");
}

bool parseAngle(const char*& text, double& angle) {
  char* end;
  errno = 0;
  angle = std::strtod(text, &end);
  if (end == text || errno == ERANGE || !std::isfinite(angle) ||
      std::strspn(text, "0123456789.+-eE") != static_cast<size_t>(end - text)) {
    return false;
  }
  text = end;
  return true;
}

const char* positionResponse(const char* arguments) {
  const char* text = skipSpace(arguments);
  double azimuth;
  double elevation;
  if (text == arguments || !parseAngle(text, azimuth)) {
    return kInvalidParameter;
  }
  const char* elevationStart = skipSpace(text);
  if (elevationStart == text || !parseAngle(elevationStart, elevation) ||
      *skipSpace(elevationStart) != '\0') {
    return kInvalidParameter;
  }
  // Both axes are unavailable during this test, including nonzero elevation.
  return kNotAvailable;
}

bool parseInteger(const char*& text, long& value) {
  text = skipSpace(text);
  if (*text == '\0') {
    return false;
  }
  errno = 0;
  char* end = nullptr;
  value = std::strtol(text, &end, 10);
  if (end == text || errno == ERANGE) {
    return false;
  }
  text = end;
  return true;
}

const char* moveCommand(const char* arguments, unsigned long now) {
  long direction;
  long speed;
  if (!parseInteger(arguments, direction) || !parseInteger(arguments, speed) ||
      *skipSpace(arguments) != '\0' || (speed != -1 && (speed < 1 || speed > 100)) ||
      (direction != 8 && direction != 16)) {
    return kInvalidParameter;
  }
  const auto manualDirection = direction == 16 ? manual_motor_control::Direction::CW
                                                : manual_motor_control::Direction::CCW;
  return pstrotator::requestManual(manualDirection, now)
             ? kSuccess
             : kNotAvailable;
}

void processCommand(unsigned long now) {
  if (client.length != 0 && client.command[client.length - 1] == '\r') {
    --client.length;
  }
  for (size_t i = 0; i < client.length; ++i) {
    if (client.command[i] == '\r') {
      client.command[i] = '?';
      client.malformed = true;
    }
  }
  client.command[client.length] = '\0';
  queueLog("ROTCTLD RX: %s%s\n", client.command, client.truncated ? " [truncated]" : "");
  const char* command = skipSpace(client.command);
  if (client.truncated || client.malformed || *command == '\0') {
    client.response = kInvalidParameter;
  } else if (*command == 'M') {
    client.response = moveCommand(command + 1, now);
  } else if (*command == 'S') {
    if (*skipSpace(command + 1) != '\0') {
      client.response = kInvalidParameter;
    } else {
      pstrotator::stop(now);
      client.response = kSuccess;
    }
  } else if (*command == 'P') {
    client.response = positionResponse(command + 1);
  } else if (std::strchr("1pq", *command) == nullptr) {
    client.response = kNotImplemented;
  } else if (*skipSpace(command + 1) != '\0') {
    client.response = kInvalidParameter;
  } else if (*command == 'q') {
    closeClient();
    return;
  } else {
    client.response = *command == '1' ? kCapabilities : kNotAvailable;
  }
  client.sent = 0;
  client.length = 0;
  client.truncated = false;
  client.malformed = false;
}

void sendResponse() {
  const size_t length = std::strlen(client.response);
  const int written = lwip_send(client.socket, client.response + client.sent,
                                length - client.sent, MSG_DONTWAIT);
  if (written > 0) {
    client.sent += written;
    if (client.sent == length) {
      queueLog("ROTCTLD TX: %s", client.response);
      client.response = nullptr;
    }
  } else if (written == 0 || !retrySocket(errno)) {
    if (client.sent != 0) {
      queueLog("ROTCTLD TX (partial): %.*s\n", static_cast<int>(client.sent), client.response);
    }
    queueLog("ROTCTLD Client send failed (errno %d)\n", written == 0 ? 0 : errno);
    closeClient();
  }
}

void receiveCommand(unsigned long now) {
  if (client.next == client.received) {
    const int received = lwip_recv(client.socket, client.input, sizeof(client.input), MSG_DONTWAIT);
    if (received <= 0) {
      if (received == 0 || !retrySocket(errno)) {
        closeClient();
      }
      return;
    }
    client.next = 0;
    client.received = received;
  }

  while (client.next < client.received) {
    const unsigned char byte = client.input[client.next++];
    if (byte == '\n') {
      processCommand(now);
      return;
    }
    if (client.length == kCommandCapacity) {
      client.truncated = true;
    } else if (byte == '\r' || byte == '\t' || (byte >= ' ' && byte <= '~')) {
      client.command[client.length++] = byte;
    } else {
      client.command[client.length++] = '?';
      client.malformed = true;
    }
  }
}
}

void rotctld::update(unsigned long now) {
  flushLog();
  if (kLogCapacity - logCount < 3) {
    return;
  }

  const IPAddress ip = WiFi.status() == WL_CONNECTED ? WiFi.localIP() : IPAddress{};
  if (ip != listenerIp) {
    closeClient();
    if (listener >= 0) {
      lwip_close(listener);
      listener = -1;
      queueLog("ROTCTLD Server: STOPPED (WLAN address changed)\n");
    }
    listenerIp = ip;
    attemptedStart = false;
    lastStartStep = nullptr;
  }
  if (ip == IPAddress{}) {
    return;
  }
  if (listener < 0) {
    if (!attemptedStart || now - lastStart >= kRetryMs) {
      lastStart = now;
      attemptedStart = true;
      startServer(ip);
    }
    return;
  }
  if (client.socket < 0) {
    acceptClient();
  } else if (client.response != nullptr) {
    sendResponse();
  } else {
    receiveCommand(now);
  }
}
