#ifndef HEADING_CONTROL_H
#define HEADING_CONTROL_H

struct WheelPwm {
  int left;
  int right;
};

// yawRateDegPerSec 应为有效读数，由调用方扣除零偏，向右转为正。
// 返回的 PWM 可传给 motor_drive(left, right)。
WheelPwm heading_control(bool leftBlack, bool rightBlack,
                         float yawRateDegPerSec);

class HeadingController {
public:
  // 只在小车停稳时调用。传入原始 Z 轴角速度，向右为正。
  void observeStationary(float rawYawRateDegPerSec, float dtSeconds);
  bool isCalibrated() const;
  float bias() const { return biasDegPerSec; }

  // 行驶时每收到一个新样本调用一次。dtSeconds 为实际采样间隔。
  WheelPwm update(bool leftBlack, bool rightBlack,
                  float rawYawRateDegPerSec, float dtSeconds);

private:
  float biasDegPerSec = 0.0f;
  float calibrationSeconds = 0.0f;
  float filteredYawRate = 0.0f;
  bool filterReady = false;
};

#endif
