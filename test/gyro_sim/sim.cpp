#include <Arduino.h>
#include <Wire.h>
#include <cmath>
#include <cstdio>
#include "motor.h"

SimWire Wire;
SimSerial Serial;
uint32_t clockMs = 0;
int left, right;
void setup();
void loop();
void motor_init() { left = right = 0; }
void motor_stop() { left = right = 0; }
void motor_drive(int l, int r) {
  assert(l >= 55 && l <= 135 && r >= 55 && r <= 135);
  assert(std::abs(l - r) <= 50);
  left = l;
  right = r;
}

int main(int argc, char **argv) {
  assert(argc == 2);
  const std::string scenario = argv[1];
  const bool transient = scenario == "recover_short" || scenario == "recover_bus" ||
                         scenario == "recover_timeout";
  const int resumeAt = scenario == "recover_bus" ? 2540 : 2520;
  const int firstRun = scenario == "calibration_retry" ? 2520 : 2000;
  if (scenario == "init_retry") Wire.initFailuresLeft = 2;
  const char *expectedFault = nullptr;
  const bool upsideDown = scenario == "inverted";
  const int sign = upsideDown ? 1 : -1;
  Wire.device = upsideDown ? 0x69 : 0x68;
  Wire.registers[0x75] = scenario == "wrong_id" ? 0x71 : 0x70;
  Wire.registers[0x3A] = 1;
  Wire.word(0x3F, scenario == "tilted" ? 0 : -sign * 16384);
  const float drift = scenario == "left" ? -10.0f :
                      (scenario == "right" || upsideDown ? 10.0f : 0.0f);
  float yaw = 0, rate = 0;
  int runningTicks = 0;
  setup();
  // 正常场景持续行驶 60 秒，随后模拟串口 x 停车并检查不会自行重启。
  const int stopAtMs = firstRun + 60000;
  for (int ms = 10; ms <= stopAtMs + 500; ms += 10) {
    clockMs += 10;
    // 仅用于检查闭环反馈方向的简化车模，模拟恒定轮差和电机惯性。
    if (left || right) {
      rate += 0.2f * (drift + 1.2f * (left - right) - rate);
      yaw += rate * 0.01f;
    }
    float measured = 1.25f + rate; // 固定零偏
    if (scenario == "moving" && ms == 500) measured = 7;
    if (scenario == "spin" && ms >= 2500) measured = 90;
    Wire.word(0x47, int16_t(std::round(sign * measured * 131)));
    if (scenario == "calibration_retry") Wire.shortRead = ms == 500;
    if (scenario == "recover_short") Wire.shortRead = ms == 2500;
    if (scenario == "recover_timeout") Wire.timeoutOnRead = ms == 2500;
    if (scenario == "recover_bus") Wire.txError = ms >= 2500 && ms < 2530 ? 4 : 0;
    if (scenario == "retry_abort") {
      Wire.shortRead = ms == 2500;
      if (ms == 2520) Serial.abortRun = true;
    }
    if (scenario == "flapping" && ms >= 2500) {
      Wire.shortRead = ms % 20 == 0;
      expectedFault = "STOP: I2C short read";
    }
    if (ms == 2500) {
      if (scenario == "disconnect") {
        Wire.connected = false;
        expectedFault = "STOP: I2C address NACK";
      } else if (scenario == "data_nack") {
        Wire.txError = 3;
        expectedFault = "STOP: I2C data NACK";
      } else if (scenario == "bus_error") {
        Wire.txError = 4;
        expectedFault = "STOP: I2C bus error";
      } else if (scenario == "tx_timeout" || scenario == "rx_timeout") {
        if (scenario == "tx_timeout") Wire.txError = 5;
        else Wire.timeoutOnRead = true;
        expectedFault = "STOP: I2C timeout";
      } else if (scenario == "short_read") {
        Wire.shortRead = true;
        expectedFault = "STOP: I2C short read";
      }
      if (scenario == "stale") Wire.registers[0x3A] = 0;
      if (scenario == "abort") Serial.abortRun = true;
    }
    if (ms == stopAtMs) Serial.abortRun = true;
    loop();
    if (ms < firstRun || ms >= stopAtMs) assert(!left && !right);
    if (transient && ms >= 2500 && ms < resumeAt) assert(!left && !right);
    if (transient && ms == resumeAt) assert(left == 80 && right == 80);
    if (scenario == "retry_abort" && ms >= 2500) assert(!left && !right);
    if (left || right) ++runningTicks;
    if (scenario == "stale" && ms >= 2500 && ms < 2540) {
      // 最后一帧在 2490 ms，等待新样本时不继续加速。
      assert(left == 98 && right == 98);
    } else if (left || right) {
      const int rampMs = ms - (transient && ms >= resumeAt ? resumeAt : firstRun);
      const int base = rampMs >= 800 ? 110 : 80 + rampMs * 30 / 800;
      assert(left + right == 2 * base);
      if (scenario == "straight") assert(left == right);
    }
    if (expectedFault) assert(!left && !right);
    if (scenario == "stale" && ms >= 2540) assert(!left && !right);
  }
  const std::string &msg = Serial.lastMessage;
  if (scenario == "wrong_id" || scenario == "moving" || scenario == "tilted") {
    assert(!runningTicks && msg.find("STOP:") == 0);
  } else if (expectedFault) {
    assert(runningTicks == 50 && msg == expectedFault);
    assert(Wire.attempts == (scenario == "flapping" ? 256 : 253));
  } else if (scenario == "retry_abort") {
    assert(runningTicks == 50 && msg == "STOP: serial");
  } else if (scenario == "stale" || scenario == "abort" || scenario == "spin") {
    assert(runningTicks > 0 && runningTicks < 90 && msg.find("STOP:") == 0);
  } else {
    const int pausedTicks = transient ? (resumeAt - 2500) / 10 : 0;
    assert(runningTicks == 6000 - pausedTicks && msg == "STOP: serial");
    assert(std::fabs(yaw) < 1.0f);
  }
  std::printf("PASS %-12s motor_ms=%d yaw=%.2f  %s\n", argv[1], runningTicks * 10,
              yaw, msg.c_str());
}
