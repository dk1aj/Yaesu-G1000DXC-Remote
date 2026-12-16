#pragma once

#include <cstdint>

namespace manual_motor_control {
constexpr uint32_t kMaximumMoveMs = 2000;
constexpr uint32_t kMaximumAutomaticMoveMs = 160000;
constexpr uint32_t kDirectionInterlockMs = 5000;

enum class Direction { NONE, CW, CCW };

class Controller {
 public:
  bool request(Direction requested, uint32_t now, bool faulted) {
    return requestWithLimit(requested, now, faulted, kMaximumMoveMs, false);
  }

  bool requestAutomatic(Direction requested, uint32_t now, bool faulted) {
    return requestWithLimit(requested, now, faulted, kMaximumAutomaticMoveMs, true);
  }

 private:
  bool requestWithLimit(Direction requested, uint32_t now, bool faulted, uint32_t limit,
                        bool automatic) {
    if (faulted) {
      stopOutputs(now);
      return false;
    }
    if (requested == Direction::NONE || timedOut_) {
      return false;
    }
    if (direction_ == requested) {
      if (automatic && !automatic_) {
        automatic_ = true;
        movementLimitMs_ = limit;
      }
      return true;
    }
    if (direction_ != Direction::NONE) {
      stopOutputs(now);
      return false;
    }
    if (hasStopped_ && requested != lastDirection_ &&
        now - stoppedAt_ < kDirectionInterlockMs) {
      return false;
    }
    direction_ = requested;
    startedAt_ = now;
    movementLimitMs_ = limit;
    automatic_ = automatic;
    return true;
  }

 public:

  void stop(uint32_t now) {
    stopOutputs(now);
    timedOut_ = false;
    automatic_ = false;
  }

  bool update(uint32_t now, bool faulted) {
    if (faulted && direction_ != Direction::NONE) {
      stopOutputs(now);
      return true;
    }
    if (direction_ != Direction::NONE && now - startedAt_ >= movementLimitMs_) {
      timeoutWasAutomatic_ = automatic_;
      stopOutputs(now);
      timedOut_ = true;
      return true;
    }
    return false;
  }

  Direction direction() const { return direction_; }
  uint32_t elapsedMs(uint32_t now) const {
    return direction_ == Direction::NONE ? lastElapsedMs_ : now - startedAt_;
  }
  bool timedOut() const { return timedOut_; }
  bool timeoutWasAutomatic() const { return timeoutWasAutomatic_; }
  bool automatic() const { return automatic_; }
  bool lastMovementAutomatic() const {
    return direction_ == Direction::NONE ? lastAutomatic_ : automatic_;
  }

 private:
  void stopOutputs(uint32_t now) {
    if (direction_ != Direction::NONE) {
      lastDirection_ = direction_;
      stoppedAt_ = now;
      lastElapsedMs_ = now - startedAt_;
      lastAutomatic_ = automatic_;
      hasStopped_ = true;
      direction_ = Direction::NONE;
      automatic_ = false;
    }
  }

  Direction direction_ = Direction::NONE;
  Direction lastDirection_ = Direction::NONE;
  uint32_t startedAt_ = 0;
  uint32_t stoppedAt_ = 0;
  uint32_t lastElapsedMs_ = 0;
  bool hasStopped_ = false;
  bool timedOut_ = false;
  bool automatic_ = false;
  bool timeoutWasAutomatic_ = false;
  bool lastAutomatic_ = false;
  uint32_t movementLimitMs_ = kMaximumMoveMs;
};

void begin();
bool request(Direction direction, uint32_t now, bool faulted);
bool requestAutomatic(Direction direction, uint32_t now, bool faulted);
void stop(uint32_t now);
void stopAutomatic(uint32_t now);
void update(uint32_t now, bool faulted);
Direction direction();
uint32_t elapsedMs(uint32_t now);
bool automatic();
bool lastMovementAutomatic();
}
