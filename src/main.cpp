#include <Arduino.h>

#include "diagnostic_leds.h"
#include "ads1115_i2c.h"
#include "hardware_pins.h"
#include "manual_motor_control.h"
#include "position_calibration.h"
#include "pstrotator.h"
#include "rotctld.h"
#include "udp_receiver.h"
#include "wlan.h"

void setup() {
  digitalWrite(hardware_pins::kMotorCw, LOW);
  digitalWrite(hardware_pins::kMotorCcw, LOW);
  pinMode(hardware_pins::kMotorCw, OUTPUT);
  pinMode(hardware_pins::kMotorCcw, OUTPUT);
  manual_motor_control::begin();
  diagnostic_leds::begin();

  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  Serial.println("========================================");
  Serial.println("YAESU G-1000DXC REMOTE");
  Serial.println("WS UDP MONITOR");
  Serial.println("========================================");
  Serial.println("Rotor Control          : CONFIGURED (valid position required)");
  Serial.printf("Automatic Positioning  : %s (valid position required; limit 160 s)\n",
                position_calibration::kInputQualified ? "CONFIGURED" : "UNAVAILABLE");
  Serial.println("Electrical compatibility and analog protection: OPERATOR_CONFIRMATION CHECK");
  Serial.println("Brownout Investigation: CLOSED / MONITORING (cause unconfirmed)");
  Serial.println("Brownout Detector     : ENABLED");
  ads1115_i2c::begin();
  wlan::begin();
}

void loop() {
  const unsigned long now = millis();
  ads1115_i2c::update(now);
  wlan::update(now);
  const auto message = udp_receiver::update(now);
  diagnostic_leds::update(millis(), message);
  ws_protocol::flushOutput();
  rotctld::update(now);
  pstrotator::update(now);
  manual_motor_control::update(now, pstrotator::faulted());
  diagnostic_leds::setRotorMoving(pstrotator::isMoving());
}
