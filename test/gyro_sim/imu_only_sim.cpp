#include <Arduino.h>
#include <Wire.h>
#include "config.h"

SimWire Wire;
SimSerial Serial;
uint32_t clockMs;
bool standbyLow, standbyOutput;

void digitalWrite(uint8_t pin, uint8_t level) {
  assert(pin == MOTOR_STBY_PIN && level == LOW);
  standbyLow = true;
}
void pinMode(uint8_t pin, uint8_t mode) {
  assert(standbyLow && pin == MOTOR_STBY_PIN && mode == OUTPUT);
  standbyOutput = true;
}

// 直接运行固件入口，验证内部计数和重连时的待机状态。
#include "../../src/gyro_test/imu_only.cpp"

void tick(int count = 1) {
  while (count-- > 0) {
    clockMs += 10;
    loop();
    assert(standbyOutput && standbyLow);
  }
}

int main() {
  Wire.connected = false;
  setup();
  assert(!online && initFailures == 1 && standbyOutput);
  Wire.connected = true;
  Wire.registers[0x75] = 0x70;
  Wire.registers[0x3A] = 1;
  Wire.word(0x3F, 16384);
  Wire.word(0x47, -131);
  tick(100);
  assert(online);
  tick(6000);
  assert(samples == 6000 && errors == 0);
  assert(latest.gyroZ == -1 && latest.accelZ == 1);
  Wire.shortRead = true;
  tick();
  assert(Serial.lastMessage == "I2C short read");
  Wire.shortRead = false;
  Wire.txError = 4;
  tick();
  assert(Serial.lastMessage == "I2C bus error");
  Wire.txError = 0;
  tick();
  assert(samples == 6001 && errors == 2);
  Wire.connected = false;
  tick(200);
  assert(!online && initFailures == 2);
  const uint32_t failures = errors;
  Wire.connected = true;
  tick(100);
  assert(online && samples > 6001 && errors == failures);
}
