#include "motor.h"

// motor_drive(left, right) 正值前进，负值反转。换接电机后只需切换对应轮的 HIGH/LOW。
static const uint8_t left_forward_in1 = HIGH;  // 左轮 B 路：前进时 BIN1 高、BIN2 低
static const uint8_t right_forward_in1 = HIGH; // 右轮 A 路：前进时 AIN1 高、AIN2 低（已按实车反向修正）

static void motor_set_channel(uint8_t in1, uint8_t in2, uint8_t pwm,
                              uint8_t forward_in1, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed == 0) {
    analogWrite(pwm, 0);
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    return;
  }

  const uint8_t level1 = speed > 0 ? forward_in1 : !forward_in1;
  if (digitalRead(in1) != level1 || digitalRead(in2) == level1) {
    analogWrite(pwm, 0);
    digitalWrite(in1, level1);
    digitalWrite(in2, !level1);
  }
  analogWrite(pwm, abs(speed));
}

void motor_init(void) {
  digitalWrite(MOTOR_STBY_PIN, LOW);
  pinMode(MOTOR_STBY_PIN, OUTPUT);
  pinMode(MOTOR_AIN1_PIN, OUTPUT);
  pinMode(MOTOR_AIN2_PIN, OUTPUT);
  pinMode(MOTOR_BIN1_PIN, OUTPUT);
  pinMode(MOTOR_BIN2_PIN, OUTPUT);
  pinMode(MOTOR_PWMA_PIN, OUTPUT);
  pinMode(MOTOR_PWMB_PIN, OUTPUT);
  motor_stop();
  digitalWrite(MOTOR_STBY_PIN, HIGH);
}

void motor_drive(int left, int right) {
  motor_set_channel(MOTOR_BIN1_PIN, MOTOR_BIN2_PIN, MOTOR_PWMB_PIN,
                    left_forward_in1, left);
  motor_set_channel(MOTOR_AIN1_PIN, MOTOR_AIN2_PIN, MOTOR_PWMA_PIN,
                    right_forward_in1, right);
}

void motor_stop(void) {
  motor_drive(0, 0);
}

void motor_run_test(void) {
  digitalWrite(MOTOR_AIN1_PIN, HIGH);
  digitalWrite(MOTOR_AIN2_PIN, LOW);
  analogWrite(MOTOR_PWMA_PIN, 255); // 范围 0-255
  digitalWrite(MOTOR_BIN1_PIN, HIGH);
  digitalWrite(MOTOR_BIN2_PIN, LOW);
  analogWrite(MOTOR_PWMB_PIN, 100); // 范围 0-255
  delay(2000);

  digitalWrite(MOTOR_AIN1_PIN, LOW);
  digitalWrite(MOTOR_AIN2_PIN, HIGH);
  analogWrite(MOTOR_PWMA_PIN, 200); // 范围 0-255
  digitalWrite(MOTOR_BIN1_PIN, LOW);
  digitalWrite(MOTOR_BIN2_PIN, HIGH);
  analogWrite(MOTOR_PWMB_PIN, 150); // 范围 0-255
  delay(2000);
}
