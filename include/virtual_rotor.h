#pragma once

#include <cstdint>

namespace virtual_rotor {
constexpr int kSpeed = 9;  // Degrees per second, also millidegrees per millisecond.
constexpr int kMax = 450000;
constexpr int kTurn = 360000;
constexpr uint32_t kSimulationMaxMovementMs = kMax / kSpeed;
constexpr uint32_t kAutomaticMovementTimeoutMs = 160000;
constexpr int kTargetToleranceMillidegrees = 2500;

enum class State { IDLE, TARGET_READY, MOVING_CW, MOVING_CCW, PARKING, STOPPED, FAULT };
enum class PositionSource { SIMULATED, MEASURED, INVALID };
enum class Direction { NONE, CW, CCW };

constexpr bool valid(int requested) {
  return requested >= 0 && requested <= kMax;
}

constexpr int kOverlapSelectionThreshold = 330000;

constexpr int closestTarget(int actual, int requested) {
  return actual >= kOverlapSelectionThreshold &&
                 requested + kTurn <= kMax && actual > requested + kTurn / 2
             ? requested + kTurn
             : (actual >= kOverlapSelectionThreshold && requested >= kTurn &&
                        actual <= requested - kTurn / 2
                    ? requested - kTurn
                    : requested);
}

constexpr int approach(int actual, int target, int step) {
  return target - actual > step ? actual + step :
         actual - target > step ? actual - step : target;
}

constexpr int positionAt(int actual, int target, uint32_t previous, uint32_t now) {
  return now - previous >= static_cast<uint32_t>(kMax / kSpeed)
             ? target
             : approach(actual, target, static_cast<int>(now - previous) * kSpeed);
}

struct Rotor {
  int actual = 0;  // Millidegrees from the mechanical lower limit.
  int target = 0;
  uint32_t updatedAt = 0;
  State state = State::IDLE;
  PositionSource source = PositionSource::SIMULATED;
  Direction lastDirection = Direction::NONE;
  uint32_t movementStartedAt = 0;
  uint32_t movementElapsedMs = 0;
  uint32_t movementTimeoutMs = kSimulationMaxMovementMs;
  bool faultLatched = false;
  bool parkRequested = false;
  bool reversalInterlock = false;
  bool movementTimingActive = false;
  bool measuredFresh = false;
  bool rawLowerLimit = false;
  bool rawUpperLimit = false;
  uint32_t measuredAt = 0;
  uint32_t measuredMaxAgeMs = 0;

  constexpr Rotor() = default;
  constexpr explicit Rotor(PositionSource initialSource) : source(initialSource) {}
  constexpr explicit Rotor(uint32_t softwareTimeoutMs)
      : movementTimeoutMs(softwareTimeoutMs) {}
  constexpr Rotor(int initialActual, int initialTarget, uint32_t initialUpdatedAt)
      : actual(initialActual), target(initialTarget), updatedAt(initialUpdatedAt) {}

  constexpr bool positionValid(uint32_t now) const {
    return source == PositionSource::SIMULATED
               ? valid(actual)
               : source == PositionSource::MEASURED && measuredFresh && measuredMaxAgeMs != 0 &&
                     now - measuredAt <= measuredMaxAgeMs && valid(actual);
  }

  constexpr bool directionAllowed(Direction direction, uint32_t now) const {
    return !faultLatched && positionValid(now) &&
           (direction == Direction::CW ? actual < kMax && !rawUpperLimit :
            direction == Direction::CCW && actual > 0 && !rawLowerLimit);
  }

  void failSafe() {
    target = actual;
    faultLatched = true;
    state = State::FAULT;
    parkRequested = false;
    reversalInterlock = false;
    movementTimingActive = false;
  }

  bool setMeasuredPosition(int position, uint32_t now, uint32_t maxAgeMs,
                           bool adcCommunicationValid, bool fresh, bool plausible,
                           bool calibrationValid) {
    if (faultLatched) return false;
    if (!adcCommunicationValid || !fresh || !plausible || !calibrationValid ||
        maxAgeMs == 0 || !valid(position)) {
      source = PositionSource::INVALID;
      measuredFresh = false;
      if (state == State::TARGET_READY || state == State::MOVING_CW ||
          state == State::MOVING_CCW || state == State::PARKING) {
        failSafe();
      }
      return false;
    }
    const bool active = state == State::TARGET_READY || state == State::MOVING_CW ||
                        state == State::MOVING_CCW || state == State::PARKING;
    actual = position;
    source = PositionSource::MEASURED;
    measuredFresh = true;
    measuredAt = now;
    measuredMaxAgeMs = maxAgeMs;
    if (!active) {
      target = position;
      state = State::STOPPED;
    }
    return true;
  }

  void selectSimulation() {
    if (state == State::MOVING_CW || state == State::MOVING_CCW || state == State::PARKING) {
      failSafe();
      return;
    }
    source = PositionSource::SIMULATED;
    measuredFresh = false;
    state = State::STOPPED;
  }

  void update(uint32_t now) {
    if (faultLatched) {
      state = State::FAULT;
      target = actual;
      updatedAt = now;
      return;
    }
    if (source == PositionSource::MEASURED && !positionValid(now)) {
      source = PositionSource::INVALID;
      measuredFresh = false;
    }
    const bool moving = state == State::MOVING_CW || state == State::MOVING_CCW ||
                        state == State::PARKING;
    if (moving && !positionValid(now)) {
      failSafe();
      updatedAt = now;
      return;
    }
    // PARK requires calibrated mechanical zero; all independent safety stops remain active.
    const int targetTolerance = parkRequested ? 0 : kTargetToleranceMillidegrees;
    if (state == State::TARGET_READY) {
      if (!positionValid(now) || !valid(target)) {
        failSafe();
      } else if (source == PositionSource::MEASURED &&
                 absoluteDifference(target, actual) <= targetTolerance) {
        if (movementTimingActive) movementElapsedMs = now - movementStartedAt;
        state = State::STOPPED;
        parkRequested = false;
        movementTimingActive = false;
      } else if (source == PositionSource::SIMULATED && target == actual) {
        state = State::STOPPED;
        parkRequested = false;
      } else {
        const Direction direction = target > actual ? Direction::CW : Direction::CCW;
        if (reversalInterlock && direction != lastDirection) {
          // Keep the output inactive for a full update before requesting reversal.
          reversalInterlock = false;
          updatedAt = now;
          return;
        }
        state = parkRequested ? State::PARKING :
                direction == Direction::CW ? State::MOVING_CW : State::MOVING_CCW;
        if (!movementTimingActive) {
          movementStartedAt = now;
          movementElapsedMs = 0;
          movementTimingActive = true;
        }
        lastDirection = direction;
      }
    }
    const bool nowMoving = state == State::MOVING_CW || state == State::MOVING_CCW ||
                           state == State::PARKING;
    if (nowMoving && source == PositionSource::MEASURED) {
      movementElapsedMs = now - movementStartedAt;
      const bool reachedStop = (lastDirection == Direction::CCW && rawLowerLimit &&
                                target <= kTargetToleranceMillidegrees) ||
                               (lastDirection == Direction::CW && rawUpperLimit &&
                                kMax - target <= kTargetToleranceMillidegrees);
      if (reachedStop || absoluteDifference(target, actual) <= targetTolerance) {
        state = State::STOPPED;
        parkRequested = false;
        movementTimingActive = false;
      } else if (now - movementStartedAt >= movementTimeoutMs) {
        failSafe();
        movementTimingActive = false;
      }
    } else if (nowMoving) {
      movementElapsedMs = now - movementStartedAt;
      actual = positionAt(actual, target, updatedAt, now);
      if (actual == target) {
        movementElapsedMs = now - movementStartedAt;
        state = State::STOPPED;
        parkRequested = false;
        movementTimingActive = false;
      } else if (now - movementStartedAt >= movementTimeoutMs) {
        failSafe();
        movementTimingActive = false;
      }
    } else if (state == State::IDLE || state == State::STOPPED) {
      if (source == PositionSource::SIMULATED && valid(actual)) {
        target = actual;
      }
    }
    updatedAt = now;
  }

  static constexpr int absoluteDifference(int left, int right) {
    return left >= right ? left - right : right - left;
  }

  bool go(int requested, uint32_t now = 0) {
    if (faultLatched || source == PositionSource::INVALID || !positionValid(now) ||
        !valid(requested)) {
      return false;
    }
    target = closestTarget(actual, requested);
    if (!valid(target)) {
      return false;
    }
    parkRequested = false;
    if (source == PositionSource::MEASURED) {
      movementTimeoutMs = kAutomaticMovementTimeoutMs;
    }
    const Direction direction = target > actual ? Direction::CW :
                                target < actual ? Direction::CCW : Direction::NONE;
    reversalInterlock = direction != Direction::NONE && lastDirection != Direction::NONE &&
                        direction != lastDirection;
    if (state != State::MOVING_CW && state != State::MOVING_CCW && state != State::PARKING &&
        state != State::TARGET_READY) {
      movementTimingActive = false;
    }
    state = State::TARGET_READY;
    updatedAt = now;
    return true;
  }

  bool park(uint32_t now = 0) {
    if (faultLatched || source == PositionSource::INVALID || !positionValid(now)) {
      return false;
    }
    target = 0;
    parkRequested = true;
    if (source == PositionSource::MEASURED) {
      movementTimeoutMs = kAutomaticMovementTimeoutMs;
    }
    const Direction direction = target > actual ? Direction::CW :
                                target < actual ? Direction::CCW : Direction::NONE;
    reversalInterlock = direction != Direction::NONE && lastDirection != Direction::NONE &&
                        direction != lastDirection;
    if (state != State::MOVING_CW && state != State::MOVING_CCW && state != State::PARKING &&
        state != State::TARGET_READY) {
      movementTimingActive = false;
    }
    state = State::TARGET_READY;
    updatedAt = now;
    return true;
  }

  void stop() {
    target = actual;
    parkRequested = false;
    reversalInterlock = false;
    movementTimingActive = false;
    if (faultLatched) {
      state = State::FAULT;
    } else {
      state = State::STOPPED;
    }
  }

  void stopAt(uint32_t now) {
    if (movementTimingActive) movementElapsedMs = now - movementStartedAt;
    stop();
  }

  bool acknowledgeFault(uint32_t now) {
    if (!faultLatched || source == PositionSource::INVALID || !positionValid(now) || target != actual) {
      return false;
    }
    faultLatched = false;
    target = actual;
    parkRequested = false;
    reversalInterlock = false;
    state = State::IDLE;
    return true;
  }
};
}
