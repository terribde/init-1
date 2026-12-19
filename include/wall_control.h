#pragma once
#include <Arduino.h>

struct Range {
  int mm = 0;  // 上一次有效斜距或前距，0 表示从未收到回波。
  uint32_t at = 0;
  bool valid = false;
  bool fresh(uint32_t now, uint16_t limit) const {
    return valid && now - at < limit;
  }
};

class WallControl {
 public:
  enum class Phase : uint8_t { Acquire, Cruise, SlowCorrect, Approach, Brake, Align, Clear };
  void reset(bool firstCorridor = false);
  void poll(bool parking = false, bool entering = false);
  Phase phase = Phase::Acquire;
  int leftPwm = 0, rightPwm = 0;
  Range front, left, right;
  float entryYaw = 0; // 右偏为正，数据不可靠时保持 0
  bool alignmentValid = false;
  const __FlashStringHelper *fault = nullptr;

 private:
  uint32_t started = 0, pingAt = 0, sideAt = 0, brakeAt = 0;
  uint8_t slot = 0, nearSamples = 0;
  bool alignFirst = false, tooClose = false;
  bool slowCorrection = false;
  uint8_t scanStep = 0;
  float firstYaw = 0;
  void scanFrontBoard();
  bool estimateYaw(float &angle) const;
  bool measure(bool frontOnly);
  int correction(uint32_t now, bool parking, bool &hasSide);
};
