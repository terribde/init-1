#include "line_follow.h"

// 双边界圆弧循迹。每档外轮加 15、内轮减 15，左右轮 PWM 差每档增加 30。
enum {
  CRUISE_PWM = 200,
  TURN_STEP_PWM = 60,
  CENTER_BASE_PWM = 170,  // 中间探头压线时降速并进一步加大差速
  CENTER_TRIM_PWM = 140,
  SLOW_PWM = 65,
  HOLD_MS = 120
};

LineCommand line_follow_update(uint8_t mask, uint32_t now_ms) {
  static uint32_t last_valid_ms;
  static int hold_delta;  // 短暂丢线时的差速修正，正值右转，负值左转
  static uint8_t tracking;

  if (mask == LINE_ALL_BLACK) {
    tracking = 0;
    return (LineCommand){LINE_BLACK, 0, 0};
  }

  // 左线向左内移动，表示车偏左，需要右转。右侧同理。
  // 例如 10000 轻微右转，01000 或 11000 加大右转幅度。
  const int left = ((mask & 0x10) ? 1 : 0) + ((mask & 0x08) ? 2 : 0);
  const int right = ((mask & 0x01) ? 1 : 0) + ((mask & 0x02) ? 2 : 0);
  const int error = left - right;

  // 00000、00100 等对称读数无法判定偏移方向，短暂减速并保持上次轮速指令比例。
  if (error == 0 && mask != LINE_CENTERED) {
    if (tracking && now_ms - last_valid_ms < HOLD_MS) {
      return (LineCommand){LINE_HOLD, SLOW_PWM + hold_delta, SLOW_PWM - hold_delta};
    }
    tracking = 0;
    return (LineCommand){LINE_LOST, 0, 0};
  }

  tracking = 1;
  last_valid_ms = now_ms;
  if (mask == LINE_CENTERED) {
    hold_delta = 0;
    return (LineCommand){LINE_STRAIGHT, CRUISE_PWM, CRUISE_PWM};
  }

  const int center_black = mask & 0x04;
  const int base = center_black ? CENTER_BASE_PWM : CRUISE_PWM;
  const int delta = center_black ? (error > 0 ? CENTER_TRIM_PWM : -CENTER_TRIM_PWM)
                                 : TURN_STEP_PWM * error;
  hold_delta = delta * SLOW_PWM / base;
  return (LineCommand){error > 0 ? LINE_RIGHT : LINE_LEFT, base + delta, base - delta};
}
