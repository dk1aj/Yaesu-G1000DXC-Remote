#include "ads1115_i2c.h"

#include <Arduino.h>
#include <Wire.h>
#include "position_filter.h"

namespace {
constexpr uint8_t kConversionRegister = 0x00;
constexpr uint8_t kConfigRegister = 0x01;
constexpr unsigned long kConversionReadyMs = 8;
constexpr unsigned long kConversionTimeoutMs = 50;
constexpr unsigned long kRetryIntervalMs = 1000;
constexpr unsigned long kReportIntervalMs = 1000;
enum class ConversionState { Idle, Waiting, Invalid };
ads1115_i2c::PositionFilter filter;
ConversionState state = ConversionState::Idle;
bool adcDetected;
bool i2cReady;
unsigned long conversionStartedAt;
unsigned long lastReportAt;
unsigned long lastPollAt;
bool outOfRange;
const char* invalidReason = "NO CONVERSION";

bool writeRegister(uint8_t reg, uint16_t value) {
  Wire.beginTransmission(hardware_pins::kAds1115Address);
  Wire.write(reg);
  Wire.write(static_cast<uint8_t>(value >> 8));
  Wire.write(static_cast<uint8_t>(value & 0xFF));
  return ads1115_i2c::acknowledged(Wire.endTransmission(true));
}

bool readRegister(uint8_t reg, uint16_t& value) {
  Wire.beginTransmission(hardware_pins::kAds1115Address);
  Wire.write(reg);
  if (!ads1115_i2c::acknowledged(Wire.endTransmission(false))) {
    return false;
  }
  if (Wire.requestFrom(hardware_pins::kAds1115Address, static_cast<uint8_t>(2)) != 2 ||
      Wire.available() < 2) {
    return false;
  }
  const uint16_t high = static_cast<uint8_t>(Wire.read());
  const uint16_t low = static_cast<uint8_t>(Wire.read());
  value = (high << 8) | low;
  return true;
}

void invalidate(const char* reason) {
  filter.clear();
  outOfRange = false;
  invalidReason = reason;
  state = ConversionState::Invalid;
}

void startConversion(unsigned long now) {
  conversionStartedAt = now;
  if (!i2cReady) {
    i2cReady = Wire.begin(hardware_pins::kI2cSda, hardware_pins::kI2cScl,
                          hardware_pins::kI2cClockHz);
  }
  if (!i2cReady) {
    invalidate("I2C INIT FAILED");
    return;
  }
  if (!writeRegister(kConfigRegister, ads1115_i2c::kConversionConfig)) {
    adcDetected = false;
    invalidate("I2C WRITE FAILED");
    return;
  }
  adcDetected = true;
  lastPollAt = now;
  state = ConversionState::Waiting;
}

void printDiagnostics() {
  const auto& reading = filter.reading();
  if (Serial.availableForWrite() < 192) return;
  if (reading.count || outOfRange) Serial.printf("ADC Raw : %d\n", reading.raw);
  else Serial.printf("ADC Raw : UNAVAILABLE (%s)\n", invalidReason);
  Serial.printf("Filter  : %u/10 %s\n", static_cast<unsigned>(reading.count),
                reading.valid ? "READY" : "NOT READY");
  if (reading.valid) {
    Serial.printf("ADC Voltage         : %.4f V\n", ads1115_i2c::rawToVolts(reading.raw));
    Serial.printf("Median  : %.1f counts\nFiltered: %.6f V\n", reading.median, reading.volts);
  } else if (outOfRange) {
    Serial.println("ADC Data: OUT OF RANGE");
  }
}
}

void ads1115_i2c::begin() {
  filter.clear();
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
    invalidate("DEVICE NOT DETECTED");
  }
}

void ads1115_i2c::update(unsigned long now) {
  filter.expire(now);

  const unsigned long elapsed = now - conversionStartedAt;
  if (state == ConversionState::Waiting) {
    if (elapsed >= kConversionTimeoutMs) {
      invalidate("CONVERSION TIMEOUT");
    } else if (elapsed >= kConversionReadyMs && now != lastPollAt) {
      lastPollAt = now;
      uint16_t config, data;
      if (!readRegister(kConfigRegister, config)) {
        invalidate("I2C CONFIG READ FAILED");
      } else if ((config & 0x7fff) != (kConversionConfig & 0x7fff)) {
        invalidate("INVALID CONFIG");
      } else if (config & 0x8000) {
        if (!readRegister(kConversionRegister, data)) {
          invalidate("I2C READ FAILED");
        } else {
          invalidReason = "STALE";
          outOfRange = !filter.push(static_cast<int16_t>(data), now);
          state = outOfRange ? ConversionState::Invalid : ConversionState::Idle;
        }
      }
    }
  } else if (elapsed >= (state == ConversionState::Invalid ? kRetryIntervalMs : kSampleIntervalMs)) {
    startConversion(now);
  }

  if (now - lastReportAt >= kReportIntervalMs) {
    lastReportAt = now;
    printDiagnostics();
  }
}

bool ads1115_i2c::detected() {
  return adcDetected;
}

ads1115_i2c::Measurement ads1115_i2c::measurement(unsigned long now) {
  filter.expire(now);
  return filter.reading();
}
