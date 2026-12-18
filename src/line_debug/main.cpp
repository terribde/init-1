#include <Arduino.h>
#include "line_follow.h"
#include "motor.h"

namespace {
constexpr uint32_t startDelayMs = 2000;
uint32_t startedAt;
enum class Phase { Waiting, Running, Stopped };
Phase phase = Phase::Waiting;
}

void setup() {
  motor_init();
  line_follow_init();
  Serial.begin(115200);
  Serial.println(F("LINE DRIVE in 2 s. Send x to stop until reset. No sonar."));
  Serial.println(F("S1..S5: 1=black 0=white. Center=10001"));
  Serial.println(F("ms,bits,action,left_pwm,right_pwm"));
  startedAt = millis();
}

void loop() {
  if (phase == Phase::Stopped) return;
  if (Serial.available() && Serial.read() == 'x') {
    motor_stop();
    phase = Phase::Stopped;
    Serial.println(F("STOP: serial. Reset to restart."));
    return;
  }

  const uint32_t now = millis();
  if (phase == Phase::Waiting) {
    if (now - startedAt < startDelayMs) return;
    phase = Phase::Running;
  }

  const uint8_t mask = line_follow_read();
  const LineCommand command = line_follow_update(mask, now);
  // 每次采样都更新电机，只有串口输出限频。全黑或丢线超时会输出双零。
  motor_drive(command.left_pwm, command.right_pwm);

  static uint32_t lastPrint = 0;
  if (now - lastPrint < 50) {
    return;
  }
  lastPrint = now;

  Serial.print(now);
  Serial.print(',');
  for (uint8_t bit = 0x10; bit != 0; bit >>= 1) {
    Serial.print((mask & bit) ? '1' : '0');
  }
  Serial.print(',');
  switch (command.action) {
    case LINE_STRAIGHT: Serial.print(F("STRAIGHT")); break;
    case LINE_LEFT:     Serial.print(F("LEFT"));     break;
    case LINE_RIGHT:    Serial.print(F("RIGHT"));    break;
    case LINE_HOLD:     Serial.print(F("HOLD"));     break;
    case LINE_LOST:     Serial.print(F("LOST"));     break;
    case LINE_BLACK:    Serial.print(F("BLACK"));    break;
  }
  Serial.print(',');
  Serial.print(command.left_pwm);
  Serial.print(',');
  Serial.println(command.right_pwm);
}
