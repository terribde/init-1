#include <Arduino.h>
#include "config.h"
#include "mpu6500.h"

namespace {
constexpr uint32_t sampleMs = 10; // 与直行测试保持相同的采样间隔
constexpr uint32_t reportMs = 1000;
uint32_t lastPoll, lastReport, lastReady;
uint32_t samples, errors, initFailures;
ReadResult lastStatus = ReadResult::Waiting;
bool online;
ImuSample latest;

const __FlashStringHelper *describe(ReadResult status) {
  switch (status) {
    case ReadResult::Ready:       return F("OK");
    case ReadResult::Waiting:     return F("NO FRESH DATA");
    case ReadResult::AddressNack: return F("I2C address NACK");
    case ReadResult::DataNack:    return F("I2C data NACK");
    case ReadResult::Timeout:     return F("I2C timeout");
    case ReadResult::ShortRead:   return F("I2C short read");
    default:                      return F("I2C bus error");
  }
}

void connectImu() {
  online = beginMpu6500();
  lastPoll = lastReady = lastReport = millis();
  if (!online) {
    Serial.print(F("MPU-6500 init failed, retry in 1 s. init_failures="));
    Serial.println(++initFailures);
  } else {
    Serial.println(F("MPU-6500 online"));
  }
}
}

void setup() {
  // 唯一的电机相关操作：锁定 TB6612 待机，不使能驱动，不输出 PWM。
  digitalWrite(MOTOR_STBY_PIN, LOW);
  pinMode(MOTOR_STBY_PIN, OUTPUT);
  Serial.begin(115200);
  Serial.println(F("IMU ONLY | MOTOR OFF"));
  connectImu();
}

void loop() {
  const uint32_t now = millis();
  if (!online) {
    if (now - lastPoll >= reportMs) connectImu();
    return;
  }
  if (now - lastPoll < sampleMs) return;
  lastPoll = now;
  const ReadResult status = readMpu6500(latest);
  if (status == ReadResult::Ready) {
    ++samples;
    lastReady = now;
  } else if (status != ReadResult::Waiting) {
    ++errors;
    if (status != lastStatus) {
      Serial.print(now);
      Serial.print(F(" ms | "));
      Serial.println(describe(status));
    }
  }
  lastStatus = status;
  if (now - lastReport < reportMs) return;
  lastReport = now;
  Serial.print(now);
  Serial.print(F(" ms | samples="));
  Serial.print(samples);
  Serial.print(F(" errors="));
  Serial.print(errors);
  if (status == ReadResult::Ready) {
    Serial.print(F(" gyroZ_dps="));
    Serial.print(latest.gyroZ);
    Serial.print(F(" accelZ_g="));
    Serial.println(latest.accelZ);
  } else {
    Serial.print(F(" status="));
    Serial.println(describe(status));
  }
  // 数据中断后重新初始化，保留累计计数，便于定位间歇性掉线。
  if (now - lastReady >= 1000) {
    Serial.println(F("No samples for 1 s, reinitializing IMU"));
    connectImu();
  }
}
