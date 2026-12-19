#include "wall_control.h"
#include "race_config.h"
#include "sonar.h"
#include <math.h>

using namespace race;

namespace {
int lateral(int mm, int offset) {
  return int(mm * 0.7071068f + 0.5f) + offset;
}

void update(Range &r, float cm, int offset) {
  const uint32_t now = millis();
  const int mm = int(cm * 10.0f + 0.5f);
  const bool wasFresh = r.fresh(now, RACE_SIDE_FRESH_MS);
  r.valid = false;
  if (mm <= 0) return;  // 绝不把超时当作前方畅通。
  if (offset >= 0) {
    const int side = lateral(mm, offset);
    if (side > RACE_SIDE_LIMIT_MM ||
        (wasFresh && side - lateral(r.mm, offset) > RACE_OPENING_JUMP_MM)) return;
  }
  r.mm = mm;
  r.at = now;
  r.valid = true;
}
}

void WallControl::reset(bool firstCorridor) {
  *this = WallControl();
  alignFirst = firstCorridor && RACE_ENTRY_ALIGN;
  started = sideAt = millis();
  pingAt = started - RACE_PING_MS;
}

// 返回值只在本轮获得了新的有效前距时为真，不能用缓存重复确认停车。
bool WallControl::measure(bool frontOnly) {
  const uint32_t now = millis();
  if (now - pingAt < RACE_PING_MS) return false;
  pingAt = now;
  const uint8_t index = frontOnly ? 0 : slot;
  slot = (index + 1) % 4;
  if (index == 1) update(left, sonar2_read_cm(), RACE_LEFT_OFFSET_MM);
  else if (index == 3) update(right, sonar3_read_cm(), RACE_RIGHT_OFFSET_MM);
  else {
    update(front, sonar1_read_cm(), -1);
    if (!front.valid || front.mm + RACE_FRONT_OFFSET_MM > RACE_HALF_LANE_MM + RACE_STOP_TOLERANCE_MM) {
      nearSamples = 0;
    } else if (nearSamples < 2) {
      ++nearSamples;
    }
    return front.valid;
  }
  return false;
}

// 以车身右方为 x 正向，前方为 y 正向。若三束都落在前板上，左右两个
// 回波点相对正前回波点算出的斜率应一致。侧墙、开口和混合回波不能直接用。
bool WallControl::estimateYaw(float &angle) const {
  const uint32_t now = millis();
  if (!left.fresh(now, RACE_SIDE_FRESH_MS) || !right.fresh(now, RACE_SIDE_FRESH_MS) ||
      !front.fresh(now, RACE_FRONT_FRESH_MS)) return false;
  const float l = left.mm * 0.7071068f, r = right.mm * 0.7071068f;
  const float depth = front.mm + RACE_FRONT_OFFSET_MM - RACE_SIDE_FORWARD_MM;
  if (depth <= 0) return false;
  const float yawL = atan2f(depth - l, RACE_LEFT_OFFSET_MM + l) * 57.29578f;
  const float yawR = atan2f(r - depth, RACE_RIGHT_OFFSET_MM + r) * 57.29578f;
  if (fabsf(yawL - yawR) > RACE_ALIGN_MATCH_DEG) return false;
  angle = (yawL + yawR) * 0.5f;
  return fabsf(angle) <= RACE_ALIGN_MAX_DEG;
}

void WallControl::scanFrontBoard() {
  const uint32_t now = millis();
  if (now - pingAt < RACE_PING_MS) return;
  pingAt = now;
  // 静止时分时采两组左、右、前。斜距按前板几何检查，不套用沿墙滤波。
  switch (scanStep++ % 3) {
    case 0: update(left, sonar2_read_cm(), -1); return;
    case 1: update(right, sonar3_read_cm(), -1); return;
    default: update(front, sonar1_read_cm(), -1); break;
  }
  if (!front.valid || abs(front.mm + RACE_FRONT_OFFSET_MM - RACE_HALF_LANE_MM) > RACE_STOP_TOLERANCE_MM ||
      front.mm + RACE_FRONT_OFFSET_MM < RACE_SWEEP_RADIUS_MM + RACE_CLEARANCE_MM) {
    // 前距变化先回到刹停复核，不用旧距离发起转弯。
    nearSamples = 0;
    phase = Phase::Brake;
    return;
  }
  float yaw;
  if (!estimateYaw(yaw)) {
    phase = Phase::Clear; // 无法识别同一块前板，使用默认 90°。
    return;
  }
  if (scanStep == 3) {
    firstYaw = yaw;
    return;
  }
  if (fabsf(yaw - firstYaw) <= RACE_ALIGN_MATCH_DEG) {
    alignmentValid = true;
    entryYaw = 0.5f * (firstYaw + yaw);
    if (fabsf(entryYaw) < RACE_ALIGN_DEADBAND_DEG) entryYaw = 0;
  }
  phase = Phase::Clear;
}

int WallControl::correction(uint32_t now, bool parking, bool &hasSide) {
  // 各探头单独检查回波、量程、同侧突增和时效。另一侧开口不影响本侧有效性。
  const bool l = left.fresh(now, RACE_SIDE_FRESH_MS);
  const bool r = right.fresh(now, RACE_SIDE_FRESH_MS);
  hasSide = l || r;
  if (!hasSide) return 0;
  const int L = l ? lateral(left.mm, RACE_LEFT_OFFSET_MM) : 0;
  const int R = r ? lateral(right.mm, RACE_RIGHT_OFFSET_MM) : 0;
  // 双侧都有回波时优先靠近车身的墙，避免远处开口拉偏车头。停车仍优先沿左墙。
  const bool useLeft = l && (parking || !r || L <= R);
  const int error = useLeft ? RACE_HALF_LANE_MM - L : R - RACE_HALF_LANE_MM;
  const int offset = abs(error);
  if (!parking) {
    // 两侧都明显过远或都明显过近时，两边给出的转向相反。保留读数，减速直走复测。
    const int low = RACE_HALF_LANE_MM - RACE_WALL_DEADBAND_MM;
    const int high = RACE_HALF_LANE_MM + RACE_WALL_DEADBAND_MM;
    if (l && r && ((L < low && R < low) || (L > high && R > high))) {
      slowCorrection = true;
      return 0;
    }
    if (offset >= RACE_WALL_SLOW_ENTER_MM) slowCorrection = true;
    else if (offset <= RACE_WALL_SLOW_EXIT_MM) slowCorrection = false;
  }
  if (offset <= RACE_WALL_DEADBAND_MM) return 0;
  // 从死区边缘开始平滑增加差速，避免刚越界就突然大幅转向。
  const int effective = parking ? offset : offset - RACE_WALL_DEADBAND_MM;
  const int trim = int(roundf(RACE_WALL_KP * effective)) * (error > 0 ? 1 : -1);
  return constrain(trim, -RACE_WALL_MAX_TRIM, RACE_WALL_MAX_TRIM);
}

void WallControl::poll(bool parking, bool entering) {
  leftPwm = rightPwm = 0;
  if (fault || phase == Phase::Clear) return;
  if (phase == Phase::Align) {
    scanFrontBoard();
    return;
  }
  const bool braking = phase == Phase::Brake;
  const bool close = front.mm && front.mm <= RACE_FRONT_ONLY_MM;
  const bool freshFront = measure(entering || braking || (!parking && close));
  const uint32_t now = millis();
  if (parking) {
    // 终点前方是开放地面，允许无回波。搜索超时由主状态机负责。
    bool hasSide = false;
    const int trim = entering ? 0 : correction(now, true, hasSide);
    leftPwm = parkPwm + trim;
    rightPwm = parkPwm - trim;
    return;
  }
  const uint32_t age = now - (front.mm ? front.at : started);
  if (age >= RACE_FRONT_LOST_MS) {
    fault = F("front lost");
    return;
  }

  if (braking) {
    // 首个近距读数立即停车。停稳后的独立前距再次确认木板和转向余量。
    if (!front.valid) tooClose = false;
    if (!freshFront || now - brakeAt < RACE_BRAKE_SETTLE_MS) return;
    const int centerMm = front.mm + RACE_FRONT_OFFSET_MM;
    if (centerMm < RACE_SWEEP_RADIUS_MM + RACE_CLEARANCE_MM || centerMm < RACE_HALF_LANE_MM - RACE_STOP_TOLERANCE_MM) {
      // 短距跳变只让车保持停轮；停稳后连续两次确认过近，才报空间不足。
      if (tooClose) fault = F("turn clearance");
      tooClose = true;
      nearSamples = 0;
      return;
    }
    tooClose = false;
    if (centerMm <= RACE_HALF_LANE_MM + RACE_STOP_TOLERANCE_MM) {
      // 丢回波或距离反跳都会打断确认，不能把两次不相邻的读数拼在一起。
      if (nearSamples == 2) {
        phase = alignFirst ? Phase::Align : Phase::Clear;
        alignFirst = false;
      }
      return;
    } else {
      phase = Phase::Acquire; // 孤立近距假回波，恢复测距。
      sideAt = now;
    }
    return;
  }
  if (freshFront && front.mm <= brakeMm) {
    phase = Phase::Brake;
    brakeAt = now;
    return;
  }

  const bool known = front.fresh(now, RACE_FRONT_FRESH_MS);
  if (!known) {
    phase = Phase::Acquire;
    if (!close && age < RACE_FRONT_FRESH_MS) leftPwm = rightPwm = RACE_CRAWL_PWM;
    return;
  }
  const bool nearBoard = front.mm <= RACE_FRONT_ONLY_MM;
  bool hasSide = false;
  // 在板前，斜向声束可能也打在前板上。保留最近一次侧向校正后的车头方向。
  const int trim = nearBoard ? 0 : correction(now, false, hasSide);
  if (hasSide || nearBoard) sideAt = now;
  if (now - sideAt >= RACE_SIDES_LOST_MS) {
    fault = F("sides lost");
    return;
  }
  int base;
  if (!hasSide && !nearBoard) {
    phase = Phase::Acquire;
    base = RACE_CRAWL_PWM;
  } else if (front.mm <= RACE_SLOW_MM) {
    phase = Phase::Approach;
    base = RACE_APPROACH_PWM;
  } else if (slowCorrection) {
    phase = Phase::SlowCorrect;
    base = RACE_WALL_SLOW_PWM;
  } else {
    phase = Phase::Cruise;
    base = RACE_CRUISE_PWM;
  }
  // 两轮保持前进或停止，并在 PWM 上限内保持对称差速。
  const int margin = base < 255 - base ? base : 255 - base;
  const int limited = constrain(trim, -margin, margin);
  leftPwm = base + limited;
  rightPwm = base - limited;
}
