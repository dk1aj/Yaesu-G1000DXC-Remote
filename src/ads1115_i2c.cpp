#include "ads1115_i2c.h"

#include <Arduino.h>
#include <Wire.h>

namespace {
constexpr uint8_t kConversionRegister = 0x00;
constexpr uint8_t kConfigRegister = 0x01;
constexpr unsigned long kConversionReadyMs = 8;
constexpr unsigned long kConversionTimeoutMs = 50;
constexpr unsigned long kReportIntervalMs = 1000;
constexpr unsigned long kMaximumSampleAgeMs = ads1115_i2c::kMaximumSampleAgeMs;

enum class ConversionState { Idle, Waiting, Invalid };
struct Reading {
  int16_t raw = 0;
  float volts = 0.0f;
  bool valid = false;
  unsigned long sampledAt = 0;
};
ConversionState state = ConversionState::Idle;
bool adcDetected;
bool i2cReady;
unsigned long conversionStartedAt;
unsigned long lastReportAt;
Reading reading;
const char* invalidReason = "NO CONVERSION";

bool writeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(hardware_pins::kAds1115Address);
  Wire.write(reg);
  Wire.write(static_cast<uint8_t>(value >> 8));
  Wire.write(static_cast<uint8_t>(value & 0xFF));
  return ads1115_i2c::acknowledged(Wire.endTransmission(true));
}

bool readConversion(int16_t& value) {
  Wire.beginTransmission(hardware_pins::kAds1115Address);
  Wire.write(kConversionRegister);
  if (!ads1115_i2c::acknowledged(Wire.endTransmission(false))) {
    return false;
  }
  if (Wire.requestFrom(hardware_pins::kAds1115Address, static_cast<uint8_t>(2)) != 2 ||
      Wire.available() < 2) {
    return false;
  }
  const uint16_t high = static_cast<uint8_t>(Wire.read());
  const uint16_t low = static_cast<uint8_t>(Wire.read());
  value = static_cast<int16_t>((high << 8) | low);
  return true;
}

bool startConversion(unsigned long now) {
  if (!i2cReady) {
    reading.valid = false;
    invalidReason = "I2C INIT FAILED";
    state = ConversionState::Invalid;
    return false;
  }
  if (!adcDetected) {
    reading.valid = false;
    invalidReason = "DEVICE NOT DETECTED";
    state = ConversionState::Invalid;
    return false;
  }
  if (!writeRegister(kConfigRegister, ads1115_i2c::kConversionConfig)) {
    reading.valid = false;
    invalidReason = "I2C WRITE FAILED";
    state = ConversionState::Invalid;
    return false;
  }
  conversionStartedAt = now;
  state = ConversionState::Waiting;
  return true;
}

void printDiagnostics() {
  Serial.println("========================================");
  Serial.println("ADS1115 : 0x48");
  Serial.println("Channel : A0 (single-ended)");
  if (reading.valid) {
    Serial.printf("ADC Raw : %d\n", reading.raw);
    Serial.printf("ADC Volt: %.4f V\n", reading.volts);
    Serial.println("ADC Data: VALID (conversion read)");
  } else {
    Serial.println("ADC Raw : UNAVAILABLE");
    Serial.println("ADC Volt: UNAVAILABLE");
    Serial.printf("ADC Data: INVALID (%s)\n", invalidReason);
  }
  Serial.println("Position: see measured position controller report");
  Serial.println("CAL     : PROVISIONAL (16-point operator reference; accuracy unverified)");
  Serial.println("Rotor Authorization : ENABLED");
  Serial.println("Technical Readiness : BLOCKED (output stages not commissioned)");
  Serial.println("Rotor Control       : ENABLED (manual Hamlib M/S)");
  Serial.println("Automatic Position  : BLOCKED (A0 qualification pending; 160 s limit)");
  Serial.println("Brownout Investigation: DEFERRED");
  Serial.println("Brownout Detector   : ENABLED");
  Serial.println("========================================");
}
}

void ads1115_i2c::begin() {
  Wire.setTimeOut(50);
  if (!Wire.begin(hardware_pins::kI2cSda, hardware_pins::kI2cScl,
                  hardware_pins::kI2cClockHz)) {
    i2cReady = false;
    adcDetected = false;
    state = ConversionState::Invalid;
    invalidReason = "I2C INIT FAILED";
    Serial.println("I2C Status  : INIT FAILED");
    return;
  }

  i2cReady = true;
  Serial.println("I2C Status  : INITIALIZED (SDA 21, SCL 22, 100 kHz, timeout 50 ms)");
  Wire.beginTransmission(hardware_pins::kAds1115Address);
  adcDetected = acknowledged(Wire.endTransmission(true));
  Serial.printf("ADS1115     : %s (address 0x48, A0)\n",
                adcDetected ? "ACKNOWLEDGED" : "NOT DETECTED");
  if (adcDetected) {
    startConversion(millis());
  } else {
    state = ConversionState::Invalid;
    invalidReason = "DEVICE NOT DETECTED";
  }
}

void ads1115_i2c::update(unsigned long now) {
  if (state == ConversionState::Waiting) {
    const unsigned long elapsed = now - conversionStartedAt;
    if (elapsed >= kConversionTimeoutMs) {
      reading.valid = false;
      state = ConversionState::Invalid;
      invalidReason = "CONVERSION TIMEOUT";
    } else if (elapsed >= kConversionReadyMs) {
      int16_t raw = 0;
      if (readConversion(raw)) {
        reading.raw = raw;
        reading.volts = rawToVolts(raw);
        reading.valid = true;
        reading.sampledAt = now;
        state = ConversionState::Idle;
      } else {
        reading.valid = false;
        state = ConversionState::Invalid;
        invalidReason = "I2C READ FAILED";
      }
    }
  }

  if (now - lastReportAt >= kReportIntervalMs) {
    lastReportAt = now;
    printDiagnostics();
    if (state != ConversionState::Waiting) {
      startConversion(now);
    }
  }
}

bool ads1115_i2c::detected() {
  return adcDetected;
}

ads1115_i2c::Measurement ads1115_i2c::measurement(unsigned long now) {
  Measurement result;
  result.raw = reading.raw;
  result.volts = reading.volts;
  result.sampledAt = reading.sampledAt;
  result.valid = reading.valid && now - reading.sampledAt <= kMaximumSampleAgeMs;
  return result;
}

