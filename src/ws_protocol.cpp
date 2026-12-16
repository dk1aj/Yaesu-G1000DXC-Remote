#include "ws_protocol.h"
#include "azimuth_control.h"
#include "geographic_azimuth.h"

#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
constexpr uint32_t kMagic = 0xadbccbda;
constexpr uint32_t kHeartbeat = 0;
constexpr uint32_t kStatus = 1;
constexpr uint32_t kNullString = 0xffffffff;

struct Text {
  const uint8_t* data = nullptr;
  size_t size = 0;
};

class Reader {
 public:
  Reader(const uint8_t* data, size_t length) : data_(data), remaining_(length) {}

  bool empty() const { return remaining_ == 0; }

  template <typename T>
  bool number(T& value) {
    const uint8_t* bytes = take(sizeof(T));
    if (!bytes) {
      return false;
    }
    value = 0;
    for (size_t i = 0; i < sizeof(T); ++i) {
      value = static_cast<T>((value << 8) | bytes[i]);
    }
    return true;
  }

  bool boolean(uint8_t& value) { return number(value) && value <= 1; }

  bool text(Text& value) {
    uint32_t size;
    if (!number(size)) {
      return false;
    }
    value = {};
    if (size != kNullString && size != 0) {
      value.data = take(size);
      value.size = size;
      return value.data != nullptr;
    }
    return true;
  }

 private:
  const uint8_t* take(size_t count) {
    if (count > remaining_) {
      return nullptr;
    }
    const uint8_t* start = data_;
    data_ += count;
    remaining_ -= count;
    return start;
  }

  const uint8_t* data_;
  size_t remaining_;
};

// Each rendered packet contains at most one copy of its text fields plus labels.
constexpr size_t kBodyCapacity = ws_protocol::kPacketCapacity + 320;
constexpr size_t kFrameOverhead = 512;
constexpr size_t kUartReserve = 128;
constexpr char kFooter[] = "----------------------------------------\r\n"
                           "Rotor Control : ENABLED (manual via Hamlib M/S)\r\n"
                           "Automatic Positioning: BLOCKED (A0 qualification pending)\r\n"
                           "========================================\r\n";

struct Report {
  char body[kBodyCapacity];
  size_t size;
  ws_protocol::Reception reception;
  size_t packetLength;
  bool pending;
};

Report heartbeatReport{};
Report statusReport{};
bool preferHeartbeat = false;
char output[kBodyCapacity + kFrameOverhead];
size_t outputSize = 0;

void append(const char* label, Text text) {
  const size_t labelSize = std::strlen(label);
  std::memcpy(output + outputSize, label, labelSize);
  outputSize += labelSize;
  if (text.size == 0) {
    constexpr char unavailable[] = "unavailable";
    std::memcpy(output + outputSize, unavailable, sizeof(unavailable) - 1);
    outputSize += sizeof(unavailable) - 1;
  } else {
    for (size_t i = 0; i < text.size; ++i) {
      const uint8_t byte = text.data[i];
      output[outputSize++] = byte < 32 || byte == 127 ? '?' : static_cast<char>(byte);
    }
  }
}

bool heartbeat(Reader& reader, uint32_t schema, Text id) {
  uint32_t maximumSchema = 0;
  Text version, revision;
  const bool hasMaximumSchema = !reader.empty();
  if ((!hasMaximumSchema && schema != 2) ||
      (hasMaximumSchema && !reader.number(maximumSchema)) ||
      (!reader.empty() && !reader.text(version)) ||
      (!reader.empty() && !reader.text(revision))) {
    return false;
  }
  outputSize = std::snprintf(output, sizeof(output), "Received protocol\r\n"
                             "Heartbeat (0) schema=%lu",
                             static_cast<unsigned long>(schema));
  append(" ID=", id);
  if (hasMaximumSchema) {
    outputSize += std::snprintf(output + outputSize, sizeof(output) - outputSize,
                                " MaxSchema=%lu", static_cast<unsigned long>(maximumSchema));
  } else {
    append(" MaxSchema=", {});
  }
  append(" Version=", version);
  append(" Revision=", revision);
  return true;
}

bool status(Reader& reader, uint32_t schema, Text id, uint32_t receivedAt) {
  uint64_t frequency;
  uint8_t transmitting, ignoredFlag;
  uint32_t ignoredOffset;
  Text mode, dxCall, ignoredText, deCall, deGrid, dxGrid;
  if (!reader.number(frequency) || !reader.text(mode) || !reader.text(dxCall) ||
      !reader.text(ignoredText) || !reader.text(ignoredText) || !reader.boolean(ignoredFlag) ||
      !reader.boolean(transmitting) || !reader.boolean(ignoredFlag) ||
      (!reader.empty() && !reader.number(ignoredOffset)) ||
      (!reader.empty() && !reader.number(ignoredOffset)) ||
      (!reader.empty() && !reader.text(deCall)) ||
      (!reader.empty() && !reader.text(deGrid)) ||
      (!reader.empty() && !reader.text(dxGrid))) {
    return false;
  }
  outputSize = std::snprintf(output, sizeof(output),
                             "Received protocol\r\n"
                             "Status (1) schema=%lu", static_cast<unsigned long>(schema));
  append("\r\nApplication : ", id);
  append("\r\nDE Call     : ", deCall);
  append("\r\nDE Grid     : ", deGrid);
  append("\r\nDX Call     : ", dxCall);
  append("\r\nDX Grid     : ", dxGrid);
  append("\r\nMode        : ", mode);
  outputSize += std::snprintf(output + outputSize, sizeof(output) - outputSize,
                              "\r\nFrequency   : %llu Hz\r\nTX Status   : %s"
                              "\r\n----------------------------------------\r\n"
                              "Calculated values",
                              static_cast<unsigned long long>(frequency),
                              transmitting ? "ON" : "OFF");
  double azimuth;
  if (geographic_azimuth::shortPath(deGrid.data, deGrid.size, dxGrid.data, dxGrid.size, azimuth)) {
    azimuth_control::publishWsTarget(std::lround(azimuth * 1000.0) % virtual_rotor::kTurn,
                                     receivedAt);
    // Keep the displayed value in range even when rounding would produce 360.00.
    const long hundredths = std::lround(azimuth * 100.0) % 36000;
    outputSize += std::snprintf(output + outputSize, sizeof(output) - outputSize,
                                "\r\nAzimuth     : %ld.%02ld deg", hundredths / 100, hundredths % 100);
  } else {
    azimuth_control::invalidateWsTarget();
    append("\r\nAzimuth     : ", {});
  }
  return true;
}
}

void ws_protocol::flushOutput() {
  if (!heartbeatReport.pending && !statusReport.pending) {
    return;
  }
  Report& report = heartbeatReport.pending && (preferHeartbeat || !statusReport.pending)
                       ? heartbeatReport : statusReport;
  const int room = Serial.availableForWrite();
  if (room <= 0 || static_cast<size_t>(room) < report.size + kFrameOverhead + kUartReserve) {
    return;
  }
  const IPAddress local(report.reception.localAddress);
  const IPAddress source(report.reception.sourceAddress);
  const size_t headerSize = std::snprintf(
      output, sizeof(output),
      "========================================\r\n"
      " YAESU G-1000DXC REMOTE\r\n"
      " WS UDP MONITOR\r\n"
      "========================================\r\n"
      "WLAN Status : CONNECTED\r\n"
      "IP Address  : %u.%u.%u.%u\r\n"
      "UDP Port    : %u\r\n"
      "UDP Status  : RECEIVING\r\n"
      "UDP RX: %u bytes from %u.%u.%u.%u:%u\r\n"
      "----------------------------------------\r\n",
      static_cast<unsigned>(local[0]), static_cast<unsigned>(local[1]),
      static_cast<unsigned>(local[2]), static_cast<unsigned>(local[3]),
      static_cast<unsigned>(report.reception.listenPort),
      static_cast<unsigned>(report.packetLength),
      static_cast<unsigned>(source[0]), static_cast<unsigned>(source[1]),
      static_cast<unsigned>(source[2]), static_cast<unsigned>(source[3]),
      static_cast<unsigned>(report.reception.sourcePort));
  const size_t size = headerSize + report.size + sizeof(kFooter) - 1;
  if (size > sizeof(output) || room <= 0 || static_cast<size_t>(room) < size + kUartReserve) {
    return;
  }
  std::memcpy(output + headerSize, report.body, report.size);
  std::memcpy(output + headerSize + report.size, kFooter, sizeof(kFooter) - 1);
  Serial.write(reinterpret_cast<const uint8_t*>(output), size);
  report.pending = false;
  preferHeartbeat = &report == &statusReport;
}

ws_protocol::Message ws_protocol::decode(const uint8_t* packet, size_t length,
                                         const Reception& reception, uint32_t now) {
  if (length > kPacketCapacity) {
    return Message::None;
  }

  Reader reader(packet, length);
  uint32_t magic, schema, type;
  Text id;
  if (!reader.number(magic) || magic != kMagic || !reader.number(schema) ||
      (schema != 2 && schema != 3) || !reader.number(type) ||
      (type != kHeartbeat && type != kStatus) || !reader.text(id) || id.size == 0) {
    return Message::None;
  }

  if (!(type == kHeartbeat ? heartbeat(reader, schema, id) : status(reader, schema, id, now))) {
    if (type == kStatus) {
      azimuth_control::invalidateWsTarget();
    }
    return Message::None;
  }
  output[outputSize++] = '\r';
  output[outputSize++] = '\n';
  output[outputSize] = '\0';
  Report& report = type == kStatus ? statusReport : heartbeatReport;
  // Keep the latest changed report per type while UART is busy. Reception never waits for it.
  if (std::strcmp(report.body, output) != 0) {
    std::memcpy(report.body, output, outputSize + 1);
    report.size = outputSize;
    report.reception = reception;
    report.packetLength = length;
    report.pending = true;
  }
  return type == kStatus ? Message::Status : Message::Heartbeat;
}
