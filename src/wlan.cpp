#include "wlan.h"

#include <Arduino.h>
#include <WiFi.h>
#include <cstring>

#include "credential.h"

namespace {
constexpr unsigned long kConnectionTimeoutMs = 30000;

enum class State { Idle, Connecting, Connected, Failed };
State state = State::Idle;
unsigned long connectionStartedMs = 0;
IPAddress reportedIp;
}

void wlan::begin() {
  if (WIFI_SSID[0] == '\0' || std::strcmp(WIFI_SSID, "YOUR_SSID") == 0 ||
      std::strcmp(WIFI_PASSWORD, "YOUR_PASSWORD") == 0) {
    Serial.println("WLAN Status : FAILED (configure include/credential.h)");
    return;
  }

  Serial.println("WLAN Status : CONNECTING");
  if (!WiFi.mode(WIFI_STA)) {
    Serial.println("WLAN Status : FAILED (station mode unavailable)");
    return;
  }

  // The station uses DHCP by default.
  connectionStartedMs = millis();
  if (WiFi.begin(WIFI_SSID, WIFI_PASSWORD) == WL_CONNECT_FAILED) {
    Serial.println("WLAN Status : FAILED (could not start connection)");
    return;
  }
  state = State::Connecting;
}

void wlan::update(unsigned long now) {
  if (state == State::Idle) {
    return;
  }

  const IPAddress ip = WiFi.localIP();
  const bool connected = WiFi.status() == WL_CONNECTED && ip != IPAddress(0, 0, 0, 0);
  if (connected) {
    if (state != State::Connected) {
      Serial.println("WLAN Status : CONNECTED");
    }
    if (state != State::Connected || ip != reportedIp) {
      Serial.print("IP Address  : ");
      Serial.println(ip);
      reportedIp = ip;
    }
    state = State::Connected;
  } else if (state == State::Connected) {
    Serial.println("WLAN Status : FAILED (connection lost)");
    state = State::Failed;
  } else if (state == State::Connecting && now - connectionStartedMs >= kConnectionTimeoutMs) {
    WiFi.disconnect();
    Serial.println("WLAN Status : FAILED (no connection with DHCP address before timeout)");
    state = State::Idle;
  }
}
