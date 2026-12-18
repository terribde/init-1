#include <Arduino.h>
#include "config.h"
#include "sonar.h"

namespace {
constexpr unsigned long pingGapMs = 60;
constexpr unsigned long printIntervalMs = 500;  // 串口最短打印间隔，不影响测距
constexpr float minTestCm = 2.0f;
constexpr float maxTestCm = 400.0f;

void printReading(const __FlashStringHelper *label, float cm) {
  Serial.print(label);
  if (cm == 0.0f) {
    // 驱动在等待回波超时时返回 0，不代表距离为零。
    Serial.print(F("TIMEOUT"));
    return;
  }
  Serial.print(cm >= minTestCm && cm <= maxTestCm ? F("OK ") : F("OUT_OF_RANGE "));
  Serial.print(cm, 1);
  Serial.print(F(" cm"));
}
}

void setup() {
  // 单独测试超声波，保持 TB6612 待机。
  digitalWrite(MOTOR_STBY_PIN, LOW);
  pinMode(MOTOR_STBY_PIN, OUTPUT);
  sonar_init();
  Serial.begin(115200);
  Serial.println(F("SONAR TEST | Motors OFF | S1 Front, S2 Left, S3 Right"));
}

void loop() {
  // 每次只触发一路，测完再留出间隔，减少相邻探头的回波干扰。
  const float front = sonar1_read_cm();
  delay(pingGapMs);
  const float left = sonar2_read_cm();
  delay(pingGapMs);
  const float right = sonar3_read_cm();

  static unsigned long lastPrintMs = 0;
  const unsigned long now = millis();
  if (now - lastPrintMs >= printIntervalMs) {
    lastPrintMs = now;
    printReading(F("S1 Front: "), front);
    printReading(F(" | S2 Left: "), left);
    printReading(F(" | S3 Right: "), right);
    Serial.println();
  }
  delay(pingGapMs);
}
