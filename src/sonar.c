#include "sonar.h"

void sonar_init(void) {
  pinMode(SONAR1_TRIG_PIN, OUTPUT);
  pinMode(SONAR1_ECHO_PIN, INPUT);
  pinMode(SONAR2_TRIG_PIN, OUTPUT);
  pinMode(SONAR2_ECHO_PIN, INPUT);
  pinMode(SONAR3_TRIG_PIN, OUTPUT);
  pinMode(SONAR3_ECHO_PIN, INPUT);
}

float sonar_measure_cm(int trig_pin, int echo_pin) {
  // 产生一个 10us 的高脉冲去触发 TrigPin
  digitalWrite(trig_pin, LOW);
  delayMicroseconds(2);
  digitalWrite(trig_pin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig_pin, LOW);
  // 检测脉冲宽度，并计算出距离，单位 cm
  return pulseIn(echo_pin, HIGH, 30000UL) / 58.00f;
}

float sonar1_read_cm(void) {
  return sonar_measure_cm(SONAR1_TRIG_PIN, SONAR1_ECHO_PIN);
}

float sonar2_read_cm(void) {
  return sonar_measure_cm(SONAR2_TRIG_PIN, SONAR2_ECHO_PIN);
}

float sonar3_read_cm(void) {
  return sonar_measure_cm(SONAR3_TRIG_PIN, SONAR3_ECHO_PIN);
}
