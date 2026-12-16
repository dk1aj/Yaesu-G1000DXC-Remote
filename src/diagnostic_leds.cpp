#include "diagnostic_leds.h"

#include <Arduino.h>

#include "hardware_pins.h"

namespace {
constexpr bool kTemporaryBlinkTest = false;
constexpr unsigned long kBlinkPhaseMs = 2000;
constexpr unsigned long kStartupSelfTestMs = 2000;
constexpr unsigned long kStartupPhaseMs = 500;
unsigned long blinkPhaseStarted;
unsigned long startupStarted;
bool blinkOn;
bool startupSelfTest = true;
bool rotorMoving;
constexpr uint8_t kRotorActivityPin = hardware_pins::kMovementLed;
constexpr uint8_t kHeartbeatPin = hardware_pins::kHeartbeatLed;
constexpr uint8_t kHeartbeatChannel = 0;
constexpr uint32_t kHeartbeatFrequencyHz = 1000;
constexpr uint8_t kHeartbeatResolutionBits = 8;
constexpr uint8_t kIdleDuty = 26;
constexpr unsigned long kHeartbeatTimeoutMs = 35000;
constexpr unsigned long kHeartbeatCycleMs = 1000;
constexpr unsigned long kFirstPulseEndMs = 120;
constexpr unsigned long kGapEndMs = 220;
constexpr unsigned long kSecondPulseEndMs = 340;
constexpr uint8_t kFirstPulseDuty = 255;
constexpr uint8_t kSecondPulseDuty = 179;

struct Heartbeat {
  bool pwmReady;
  bool active;
  unsigned long lastHeartbeat;
  unsigned long patternStarted;
};

Heartbeat heartbeat{};

uint8_t heartbeatDuty(unsigned long now) {
  const unsigned long phase = (now - heartbeat.patternStarted) % kHeartbeatCycleMs;
  if (phase < kFirstPulseEndMs) {
    return kFirstPulseDuty;
  }
  if (phase < kGapEndMs) {
    return kIdleDuty;
  }
  if (phase < kSecondPulseEndMs) {
    return kSecondPulseDuty;
  }
  return kIdleDuty;
}

void updateHeartbeat(unsigned long now, bool received) {
  if (!heartbeat.pwmReady) {
    return;
  }
  if (received) {
    heartbeat.lastHeartbeat = now;
    if (!heartbeat.active) {
      heartbeat.active = true;
      heartbeat.patternStarted = now;
    }
  }
  if (!heartbeat.active) {
    return;
  }
  if (now - heartbeat.lastHeartbeat >= kHeartbeatTimeoutMs) {
    heartbeat.active = false;
    ledcWrite(kHeartbeatChannel, kIdleDuty);
    return;
  }
  ledcWrite(kHeartbeatChannel, heartbeatDuty(now));
}
}

void diagnostic_leds::begin() {
  startupStarted = millis();
  pinMode(kRotorActivityPin, OUTPUT);
  digitalWrite(kRotorActivityPin, LOW);
  pinMode(kHeartbeatPin, OUTPUT);
  digitalWrite(kHeartbeatPin, LOW);
  if (kTemporaryBlinkTest) {
    blinkPhaseStarted = millis();
    blinkOn = true;
    digitalWrite(kRotorActivityPin, HIGH);
    digitalWrite(kHeartbeatPin, HIGH);
    return;
  }
  heartbeat.pwmReady = ledcSetup(kHeartbeatChannel, kHeartbeatFrequencyHz,
                                 kHeartbeatResolutionBits) != 0;
  if (heartbeat.pwmReady) {
    ledcAttachPin(kHeartbeatPin, kHeartbeatChannel);
    ledcWrite(kHeartbeatChannel, 0);
  }
  digitalWrite(kRotorActivityPin, HIGH);
}

void diagnostic_leds::update(unsigned long now, ws_protocol::Message message) {
  if (kTemporaryBlinkTest) {
    const unsigned long phases = (now - blinkPhaseStarted) / kBlinkPhaseMs;
    blinkPhaseStarted += phases * kBlinkPhaseMs;
    if (phases % 2 != 0) {
      blinkOn = !blinkOn;
      digitalWrite(kRotorActivityPin, blinkOn ? HIGH : LOW);
      digitalWrite(kHeartbeatPin, blinkOn ? HIGH : LOW);
    }
    return;
  }
  updateHeartbeat(now, message == ws_protocol::Message::Heartbeat);
  if (startupSelfTest) {
    const unsigned long elapsed = now - startupStarted;
    if (elapsed < kStartupSelfTestMs) {
      const uint8_t phase = static_cast<uint8_t>(elapsed / kStartupPhaseMs);
      const bool red = phase == 0 || phase == 2;
      const bool yellow = phase == 1 || phase == 2;
      digitalWrite(kRotorActivityPin, red ? HIGH : LOW);
      if (heartbeat.pwmReady) {
        ledcWrite(kHeartbeatChannel, yellow ? 255 : 0);
      } else {
        digitalWrite(kHeartbeatPin, yellow ? HIGH : LOW);
      }
      return;
    }
    startupSelfTest = false;
    digitalWrite(kRotorActivityPin, rotorMoving ? HIGH : LOW);
    if (heartbeat.pwmReady) {
      ledcWrite(kHeartbeatChannel, heartbeat.active ? heartbeatDuty(now) : kIdleDuty);
    }
  }
}

void diagnostic_leds::setRotorMoving(bool moving) {
  rotorMoving = moving;
  if (!kTemporaryBlinkTest && !startupSelfTest) {
    digitalWrite(kRotorActivityPin, moving ? HIGH : LOW);
  }
}
