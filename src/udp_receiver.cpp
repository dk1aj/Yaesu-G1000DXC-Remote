#include "udp_receiver.h"
#include "azimuth_control.h"

#include <Arduino.h>
#include <WiFi.h>
#include <lwip/sockets.h>

namespace {
constexpr uint16_t kListenPort = 2236;
constexpr unsigned long kBindRetryMs = 1000;

enum class State { Offline, BindFailed, Listening, Receiving };
State state = State::Offline;
int udpSocket = -1;
IPAddress localAddress;
unsigned long lastBindAttemptMs = 0;
uint8_t payload[ws_protocol::kPacketCapacity];

void closeSocket() {
  if (udpSocket >= 0) {
    lwip_close(udpSocket);
    udpSocket = -1;
  }
}
}

ws_protocol::Message udp_receiver::update(unsigned long now) {
  if (azimuth_control::expireWsTarget(now)) {
    Serial.println("WS target: EXPIRED; Knob target available for next GO");
  }
  const IPAddress address = WiFi.localIP();
  const bool online = WiFi.status() == WL_CONNECTED && address != IPAddress(0, 0, 0, 0);

  if (!online || address != localAddress) {
    azimuth_control::invalidateWsTarget();
    if (state != State::Offline) {
      closeSocket();
      Serial.println("UDP Status  : STOPPED");
      state = State::Offline;
    }
    if (!online) {
      return ws_protocol::Message::None;
    }
    localAddress = address;
  }

  if (state == State::Offline || state == State::BindFailed) {
    if (state == State::BindFailed && now - lastBindAttemptMs < kBindRetryMs) {
      return ws_protocol::Message::None;
    }
    lastBindAttemptMs = now;
    sockaddr_in endpoint{};
    endpoint.sin_family = AF_INET;
    endpoint.sin_port = htons(kListenPort);
    endpoint.sin_addr.s_addr = static_cast<uint32_t>(localAddress);
    udpSocket = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (udpSocket < 0 ||
        lwip_bind(udpSocket, reinterpret_cast<const sockaddr*>(&endpoint), sizeof(endpoint)) < 0) {
      closeSocket();
      if (state != State::BindFailed) {
        Serial.println("UDP Status  : FAILED (bind)");
      }
      state = State::BindFailed;
      return ws_protocol::Message::None;
    }
    state = State::Listening;
    Serial.print("UDP Port    : ");
    Serial.println(kListenPort);
    Serial.println("UDP Status  : LISTENING");
  }

  sockaddr_in source{};
  iovec buffer{payload, sizeof(payload)};
  msghdr datagram{};
  datagram.msg_name = &source;
  datagram.msg_namelen = sizeof(source);
  datagram.msg_iov = &buffer;
  datagram.msg_iovlen = 1;
  // lwIP returns the full UDP datagram length even when the receive buffer is shorter.
  const int length = lwip_recvmsg(udpSocket, &datagram, MSG_DONTWAIT);
  if (length < 0) {
    return ws_protocol::Message::None;
  }

  if (state == State::Listening) {
    state = State::Receiving;
    Serial.println("UDP Status  : RECEIVING");
  }
  if (datagram.msg_flags & MSG_TRUNC) {
    return ws_protocol::Message::None;
  }
  return ws_protocol::decode(payload, length,
                             {static_cast<uint32_t>(localAddress), source.sin_addr.s_addr,
                              kListenPort, ntohs(source.sin_port)}, now);
}
