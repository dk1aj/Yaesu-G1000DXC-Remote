#include "manual_motor_control.h"

#include <Arduino.h>

#include "hardware_pins.h"

namespace {
manual_motor_control::Controller controller;

void writeOutputs(manual_motor_control::Direction previous) {
  const auto direction = controller.direction();
  if (direction == previous) {
    return;
  }
  digitalWrite(hardware_pins::kMotorCw, LOW);
  digitalWrite(hardware_pins::kMotorCcw, LOW);
  if (direction == manual_motor_control::Direction::CW) {
    digitalWrite(hardware_pins::kMotorCw, HIGH);
  } else if (direction == manual_motor_control::Direction::CCW) {
    digitalWrite(hardware_pins::kMotorCcw, HIGH);
  }
}
}

void manual_motor_control::begin() {
  controller = Controller{};
  digitalWrite(hardware_pins::kMotorCw, LOW);
  digitalWrite(hardware_pins::kMotorCcw, LOW);
}

bool manual_motor_control::request(Direction direction, uint32_t now, bool faulted) {
  const Direction previous = controller.direction();
  const bool accepted = controller.request(direction, now, faulted);
  writeOutputs(previous);
  return accepted;
}

bool manual_motor_control::requestAutomatic(Direction direction, uint32_t now, bool faulted) {
  const Direction previous = controller.direction();
  const bool accepted = controller.requestAutomatic(direction, now, faulted);
  writeOutputs(previous);
  return accepted;
}

void manual_motor_control::stop(uint32_t now) {
  const Direction previous = controller.direction();
  controller.stop(now);
  writeOutputs(previous);
}

void manual_motor_control::stopAutomatic(uint32_t now) {
  if (controller.automatic()) {
    stop(now);
  }
}

void manual_motor_control::update(uint32_t now, bool faulted) {
  const Direction previous = controller.direction();
  if (controller.update(now, faulted)) {
    writeOutputs(previous);
    if (controller.timedOut()) {
      Serial.println(controller.timeoutWasAutomatic()
                         ? "Automatic movement: STOPPED (160 s timeout)"
                         : "Manual movement: STOPPED (2 s timeout; send S to re-arm)");
    } else {
      Serial.println("Manual movement: STOPPED (safety FAULT)");
    }
  }
}

manual_motor_control::Direction manual_motor_control::direction() {
  return controller.direction();
}

uint32_t manual_motor_control::elapsedMs(uint32_t now) {
  return controller.elapsedMs(now);
}

bool manual_motor_control::automatic() {
  return controller.automatic();
}

bool manual_motor_control::lastMovementAutomatic() {
  return controller.lastMovementAutomatic();
}
