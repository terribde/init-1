#include "heading_control.h"
#include <math.h>

namespace {
constexpr int basePwm = 90;
constexpr int maxCorrectionPwm = 25;
constexpr float turnRateDegPerSec = 40.0f;
constexpr float proportionalGain = 0.45f;
constexpr float calibrationDurationSeconds = 0.75f;
constexpr float startupBiasLimit = 20.0f;
constexpr float stationaryTolerance = 3.0f;
constexpr float biasTimeConstant = 8.0f;
constexpr float filterTimeConstant = 0.06f;
constexpr float gyroDeadband = 2.5f;
constexpr float maxSampleInterval = 0.10f;
constexpr float maxGyroRate = 2000.0f;

bool validSample(float rawRate, float dt) {
  return fabsf(rawRate) <= maxGyroRate && dt > 0.0f && dt <= maxSampleInterval;
}
}

WheelPwm heading_control(bool leftBlack, bool rightBlack,
                         float yawRateDegPerSec) {
  float targetYawRate = 0.0f;
  if (leftBlack && !rightBlack) {
    targetYawRate = turnRateDegPerSec;
  } else if (rightBlack && !leftBlack) {
    targetYawRate = -turnRateDegPerSec;
  }

  const float yawRate = isfinite(yawRateDegPerSec) ? yawRateDegPerSec : 0.0f;
  float correction = proportionalGain * (targetYawRate - yawRate);
  if (correction > maxCorrectionPwm) {
    correction = maxCorrectionPwm;
  } else if (correction < -maxCorrectionPwm) {
    correction = -maxCorrectionPwm;
  }

  const int correctionPwm = static_cast<int>(correction);
  return {basePwm + correctionPwm, basePwm - correctionPwm};
}

bool HeadingController::isCalibrated() const {
  return calibrationSeconds >= calibrationDurationSeconds;
}

void HeadingController::observeStationary(float rawYawRateDegPerSec,
                                         float dtSeconds) {
  filterReady = false;
  if (!validSample(rawYawRateDegPerSec, dtSeconds)) {
    if (!isCalibrated()) {
      calibrationSeconds = 0.0f;
    }
    return;
  }

  const float difference = rawYawRateDegPerSec - biasDegPerSec;
  if (isCalibrated()) {
    // 停稳后缓慢跟踪零偏。突变的样本不参与更新。
    if (fabsf(difference) <= stationaryTolerance) {
      biasDegPerSec += difference * dtSeconds / (biasTimeConstant + dtSeconds);
    }
    return;
  }

  if (fabsf(rawYawRateDegPerSec) > startupBiasLimit ||
      (calibrationSeconds > 0.0f && fabsf(difference) > stationaryTolerance)) {
    calibrationSeconds = 0.0f;
    return;
  }

  // 按实际时间加权，第一笔有效样本会覆盖旧均值。
  calibrationSeconds += dtSeconds;
  biasDegPerSec += difference * dtSeconds / calibrationSeconds;
}

WheelPwm HeadingController::update(bool leftBlack, bool rightBlack,
                                   float rawYawRateDegPerSec, float dtSeconds) {
  if (!isCalibrated()) {
    calibrationSeconds = 0.0f;
  }
  if (!isCalibrated() || !validSample(rawYawRateDegPerSec, dtSeconds)) {
    filterReady = false;
    return heading_control(leftBlack, rightBlack, 0.0f);
  }

  const float correctedRate = rawYawRateDegPerSec - biasDegPerSec;
  if (filterReady) {
    filteredYawRate += (correctedRate - filteredYawRate) * dtSeconds /
                       (filterTimeConstant + dtSeconds);
  } else {
    filteredYawRate = correctedRate;
    filterReady = true;
  }

  const float yawRate = fabsf(filteredYawRate) < gyroDeadband ? 0.0f : filteredYawRate;
  return heading_control(leftBlack, rightBlack, yawRate);
}
