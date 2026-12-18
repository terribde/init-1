#include "motor.h"

constexpr int maxTestPwm = 180;
constexpr unsigned long pwmStepMs = 20;

void setup() {
  motor_init();
}

void loop() {
  for (int pwm = 0; pwm <= maxTestPwm; ++pwm) {
    motor_drive(pwm, pwm);
    delay(pwmStepMs);
  }

  for (int pwm = maxTestPwm - 1; pwm > 0; --pwm) {
    motor_drive(pwm, pwm);
    delay(pwmStepMs);
  }
}
