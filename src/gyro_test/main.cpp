// gyro_test 自动直行。仅检查传感器时选 imu_only 环境。
#include <Arduino.h>
#include <math.h>
#include "heading_control.h"
#include "motor.h"
#include "mpu6500.h"

namespace {
constexpr uint32_t calibrationMs = 2000;
constexpr uint32_t sampleMs = 10;
constexpr uint32_t maxGapMs = 50;
constexpr uint8_t maxRetries = 3;
constexpr uint8_t recoverySamples = 2;
constexpr int cruisePwm = 110;           // 仅调节陀螺仪直行测试的基础速度
constexpr int startPwm = cruisePwm < 80 ? cruisePwm : 80;
constexpr uint32_t rampMs = 800;         // 起步逐步提速，减小电机启动时的电流冲击
constexpr float headingGain = 1.5f;       // 每偏转 1°，每个轮子修正的 PWM
constexpr float integralGain = 1.5f;      // 补偿两台电机的持续速度差
constexpr float maxIntegralPwm = 10.0f;
constexpr int maxTrim = 25;
constexpr float stopAngleDeg = 25.0f;

enum class Phase { Calibrating, Running, Stopped };
Phase phase = Phase::Stopped;
HeadingController controller;
uint32_t startedAt, rampStartedAt, lastPollAt, lastSampleAt, lastPrintAt;
uint8_t retryCount, goodSamples;
int yawSign;
float yawDeg, integralPwm;

void stopTest(const __FlashStringHelper *reason) {
  motor_stop();
  phase = Phase::Stopped;
  Serial.println(reason);
}

const __FlashStringHelper *i2cStopReason(ReadResult status) {
  switch (status) {
    case ReadResult::AddressNack: return F("STOP: I2C address NACK");
    case ReadResult::DataNack:    return F("STOP: I2C data NACK");
    case ReadResult::Timeout:     return F("STOP: I2C timeout");
    case ReadResult::ShortRead:   return F("STOP: I2C short read");
    default:                      return F("STOP: I2C bus error");
  }
}

void calibrate(const ImuSample &sample, float dt, uint32_t now) {
  // 水平安装，自动识别正反面，将右转统一为正角速度。
  const int sign = sample.accelZ > 0 ? -1 : 1;
  if (fabsf(fabsf(sample.accelZ) - 1.0f) > 0.1f || (yawSign && sign != yawSign)) {
    stopTest(F("STOP: mount IMU flat"));
    return;
  }
  yawSign = sign;
  const float rate = sign * sample.gyroZ;
  if (fabsf(rate) > 8.0f ||
      (now - startedAt > 100 && fabsf(rate - controller.bias()) > 3.0f)) {
    stopTest(F("STOP: keep still and reset"));
    return;
  }
  controller.observeStationary(rate, dt);
  if (now - startedAt < calibrationMs) return;
  if (!controller.isCalibrated()) {
    stopTest(F("STOP: calibration failed"));
    return;
  }
  Serial.print(F("RUN bias_dps="));
  Serial.println(controller.bias());
  Serial.println(F("ms,rate_dps,yaw_deg,left_pwm,right_pwm"));
  startedAt = rampStartedAt = lastPrintAt = now;
  phase = Phase::Running;
  motor_drive(startPwm, startPwm);
}

void driveStraight(float rawRate, float dt, uint32_t now) {
  const float rate = rawRate - controller.bias();
  yawDeg += rate * dt;
  if (fabsf(rate) > 120 || fabsf(yawDeg) >= stopAngleDeg) {
    stopTest(F("STOP: excessive turn"));
    return;
  }

  // 复用原有角速度反馈，再用累计航向误差把车头拉回出发方向。
  const WheelPwm wheels = controller.update(false, false, rawRate, dt);
  const int rateTrim = (wheels.left - wheels.right) / 2;
  // 积分只补偿小偏差，限制累积，避免大幅偏转后持续过度纠偏。
  if (fabsf(yawDeg) < 10.0f) {
    integralPwm += integralGain * yawDeg * dt;
    integralPwm = constrain(integralPwm, -maxIntegralPwm, maxIntegralPwm);
  }
  const int trim = rateTrim - int(roundf(headingGain * yawDeg + integralPwm));
  const int limited = constrain(trim, -maxTrim, maxTrim);
  const uint32_t runTime = now - rampStartedAt;
  const int base = runTime >= rampMs ? cruisePwm
      : startPwm + (cruisePwm - startPwm) * runTime / rampMs;
  motor_drive(base + limited, base - limited);

  if (now - lastPrintAt >= 100) {
    lastPrintAt = now;
    Serial.print(now - startedAt);
    Serial.print(',');
    Serial.print(rate);
    Serial.print(',');
    Serial.print(yawDeg);
    Serial.print(',');
    Serial.print(base + limited);
    Serial.print(',');
    Serial.println(base - limited);
  }
}
}

void setup() {
  motor_init();
  Serial.begin(115200);
  Serial.println(F("GYRO TEST: keep still for 2 s. Continuous drive. Send x to stop."));
  for (uint8_t attempt = 0; !beginMpu6500(); ++attempt) {
    if (attempt >= maxRetries) {
      stopTest(F("STOP: check MPU-6500, SDA/SCL and power"));
      return;
    }
    Serial.println(F("RETRY: MPU-6500 init"));
    delay(50);
  }
  startedAt = lastPollAt = lastSampleAt = millis();
  phase = Phase::Calibrating;
}

void loop() {
  if (phase == Phase::Stopped) return;
  if (Serial.available() && Serial.read() == 'x') {
    stopTest(F("STOP: serial"));
    return;
  }
  const uint32_t now = millis();
  const uint32_t elapsed = now - lastSampleAt;
  if (elapsed >= maxGapMs) {
    stopTest(F("STOP: no fresh IMU data"));
    return;
  }
  // 失败后也按 10 ms 间隔轮询，让总线恢复，同时继续响应串口停车。
  if (now - lastPollAt < sampleMs) return;
  lastPollAt = now;
  ImuSample sample;
  const ReadResult status = readMpu6500(sample);
  if (status == ReadResult::Waiting) {
    goodSamples = 0;
    return;
  }
  if (status != ReadResult::Ready) {
    motor_stop();
    goodSamples = 0;
    if (retryCount >= maxRetries) {
      stopTest(i2cStopReason(status));
      return;
    }
    ++retryCount;
    Serial.print(F("RETRY: I2C, motor off, attempt="));
    Serial.println(retryCount);
    return;
  }
  lastSampleAt = now;
  if (retryCount) {
    // 中断期间没有可靠航向信息，不能把第一帧角速度外推到整个间隔。
    if (phase == Phase::Running && fabsf(yawSign * sample.gyroZ - controller.bias()) > 120) {
      stopTest(F("STOP: excessive turn"));
      return;
    }
    if (++goodSamples < recoverySamples) return;
    retryCount = goodSamples = 0;
    if (phase == Phase::Running) {
      rampStartedAt = now;
    } else {
      // 校准期间若通信中断，重新收集完整的静止数据。
      controller = HeadingController();
      yawSign = 0;
      startedAt = now;
    }
    Serial.println(F("I2C recovered"));
  }
  const float dt = elapsed * 0.001f;
  if (phase == Phase::Calibrating) {
    calibrate(sample, dt, now);
  } else {
    driveStraight(yawSign * sample.gyroZ, dt, now);
  }
}
