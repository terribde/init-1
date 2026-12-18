#include "turn_control.h"
#include "race_config.h"
#include <math.h>

using namespace race;

void TurnControl::resetClock() {
  started = lastPoll = millis();
  lastUs = micros();
  first = true;
  quiet = false;
  retries = good = 0;
  correcting = false;
  furthest = 0;
  leftPwm = 0;
}

void TurnControl::calibrate() {
  phase = Phase::Calibrate;
  calibrationUs = 0;
  yawSign = 0;
  bias = 0;
  resetClock();
}

void TurnControl::start(int8_t direction, float entryYaw) {
  dir = direction;
  // 右偏为正。若入弯时已右偏 5°，左转目标为 -95°，右转目标为 +85°。
  targetAngle = dir * RACE_TURN_DEG - entryYaw;
  localAngle = previous = 0;
  phase = Phase::Rotate;
  resetClock();  // 停稳后重新计时，第一帧到达前保持停车。
}

bool TurnControl::expired(uint32_t now, uint32_t us) {
  if (us - lastUs >= RACE_IMU_MAX_GAP_MS * 1000UL) fault = F("IMU stale");
  else if (phase == Phase::Calibrate && now - started >= calibrationTimeoutMs)
    fault = F("calibration timeout");
  return fault != nullptr;
}

void TurnControl::stationary(const ImuSample &s, uint32_t dtUs) {
  const int8_t sign = s.accelZ > 0 ? -1 : 1;
  if (fabsf(fabsf(s.accelZ) - 1) > 0.1f || (yawSign && sign != yawSign)) {
    fault = F("mount IMU flat");
    return;
  }
  yawSign = sign;
  const float rate = sign * s.gyroZ;
  if (fabsf(rate) > 8 || (calibrationUs > 100000UL && fabsf(rate - bias) > 3)) {
    fault = F("keep still");
    return;
  }
  // 与直行测试相同的时间加权静止均值。比赛中冻结零偏。
  calibrationUs += dtUs;
  bias += (rate - bias) * (float(dtUs) / calibrationUs);
  if (calibrationUs >= calibrationMs * 1000UL) phase = Phase::Ready;
}

void TurnControl::poll() {
  if (fault || phase == Phase::Ready || phase == Phase::Done) return;
  const uint32_t before = millis();
  if (expired(before, micros()) || before - lastPoll < RACE_IMU_SAMPLE_MS) return;
  lastPoll = before;
  ImuSample sample;
  const ReadResult result = readMpu6500(sample);
  const uint32_t us = micros(), now = millis();
  // I²C 事务也消耗时间。先检查上限，再决定能否跨帧积分。
  if (expired(now, us)) return;
  if (result != ReadResult::Ready) {
    leftPwm = 0;
    good = 0;
    quiet = false;
    if (result == ReadResult::Waiting) return;  // 无新帧由 50 ms 看门限处理。
    if (!retries) warn = true;
    if (++retries > RACE_IMU_RETRIES) {
      switch (result) {
        case ReadResult::AddressNack: fault = F("IMU address NACK"); break;
        case ReadResult::DataNack: fault = F("IMU data NACK"); break;
        case ReadResult::ShortRead: fault = F("IMU short read"); break;
        case ReadResult::Timeout: fault = F("IMU timeout"); break;
        default: fault = F("IMU bus error"); break;
      }
    }
    return;
  }

  const uint32_t dtUs = us - lastUs;
  lastUs = us;
  const bool recovering = retries != 0;
  if (recovering && ++good >= RACE_IMU_RECOVERY_FRAMES) retries = good = 0;
  if (phase == Phase::Calibrate) {
    if (recovering) {
      calibrationUs = 0;
      yawSign = 0;
      bias = 0;
      return; // 校准中断后需要完整的静止窗口。
    }
    stationary(sample, dtUs);
    return;
  }

  if (fabsf(sample.gyroZ) >= 249.9f) {
    fault = F("IMU saturated");
    return;
  }
  const float rate = yawSign * sample.gyroZ - bias;
  if (!first) localAngle += 0.5f * (previous + rate) * (dtUs * 1.0e-6f);
  previous = rate;
  first = false;
  if (phase == Phase::Rotate) {
    // 每次修正都从新的起点判断反转。保留同一次转弯的积分与目标。
    const float along = dir * localAngle;
    if (along > furthest) furthest = along;
    const float remaining = dir * (targetAngle - localAngle);
    if (furthest - along > RACE_REVERSE_DEG || remaining <= (correcting ? RACE_CORRECT_LEAD_DEG : 0)) {
      leftPwm = 0;
      quiet = false;
      phase = Phase::Settle;
    }
  }
  if (retries) return; // 恢复首帧也要积分和判断停轮，第二帧才可继续驱动。
  steer(rate, now);
}

void TurnControl::steer(float rate, uint32_t now) {
  if (phase == Phase::Rotate) {
    leftPwm = dir * RACE_TURN_PWM;
    return;
  }
  // 制动后继续积分惯性角，等车身静止再换向。
  if (fabsf(rate) > RACE_STILL_DPS) {
    quiet = false;
    return;
  }
  if (!quiet) {
    quietSince = now;
    quiet = true;
  }
  if (now - quietSince < RACE_STILL_MS) return;

  const float error = targetAngle - localAngle;
  if (fabsf(error) <= RACE_TURN_TOLERANCE_DEG) {
    phase = Phase::Done;
    return;
  }
  // 未到目标时继续往目标转，过冲时反向回调。整个过程只算一个弯。
  dir = error > 0 ? 1 : -1;
  furthest = dir * localAngle;
  correcting = true;
  quiet = false;
  phase = Phase::Rotate;
  leftPwm = dir * RACE_TURN_PWM;
}
