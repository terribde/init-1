#pragma once
#include <Arduino.h>
#include "mpu6500.h"

class TurnControl {
 public:
  enum class Phase : uint8_t { Calibrate, Ready, Rotate, Settle, Done };
  void calibrate();
  void start(int8_t direction, float entryYaw = 0);
  void poll();
  int8_t driveDirection() const { return dir; }
  Phase phase = Phase::Calibrate;
  int leftPwm = 0;  // 右轮取相反值。上层统一写电机。
  float localAngle = 0, targetAngle = 0, bias = 0;
  const __FlashStringHelper *fault = nullptr;
  bool warn = false, correcting = false;

 private:
  uint32_t started = 0, lastPoll = 0, lastUs = 0, quietSince = 0;
  uint32_t calibrationUs = 0;
  int8_t yawSign = 0, dir = 0;
  float previous = 0, furthest = 0;
  uint8_t retries = 0, good = 0;
  bool first = true, quiet = false;
  void resetClock();
  bool expired(uint32_t now, uint32_t us);
  void stationary(const ImuSample &sample, uint32_t dtUs);
  void steer(float rate, uint32_t now);
};
