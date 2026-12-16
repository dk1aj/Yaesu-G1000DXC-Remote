#pragma once

#include <stddef.h>
#include <stdint.h>

namespace ws_protocol {
constexpr size_t kPacketCapacity = 2048;
enum class Message { None, Heartbeat, Status };
struct Reception {
  uint32_t localAddress;
  uint32_t sourceAddress;
  uint16_t listenPort;
  uint16_t sourcePort;
};

void flushOutput();
Message decode(const uint8_t* packet, size_t length, const Reception& reception, uint32_t now);
}
