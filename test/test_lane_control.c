// 本机运行：gcc -std=c11 -Iinclude src/lane_control.c test/test_lane_control.c -o .pio/test_lane
#include <assert.h>
#include <stdio.h>
#include "line_follow.h"

static void expect(uint8_t bits, uint32_t ms, LineAction action, int left, int right) {
  const LineCommand cmd = line_follow_update(bits, ms);
  assert(cmd.action == action);
  assert(cmd.left_pwm == left);
  assert(cmd.right_pwm == right);
}

int main(void) {
  expect(0, 0, LINE_LOST, 0, 0);
  expect(0x11, 1, LINE_STRAIGHT, 200, 200); // 10001
  expect(0x10, 2, LINE_RIGHT, 260, 140);   // 10000
  expect(0x08, 3, LINE_RIGHT, 320, 80);    // 01000
  expect(0x18, 4, LINE_RIGHT, 380, 20);    // 11000
  expect(0x0C, 5, LINE_RIGHT, 310, 30);    // 01100
  expect(0x02, 6, LINE_LEFT, 80, 320);     // 00010
  expect(0x04, 125, LINE_HOLD, 26, 104);
  expect(0, 126, LINE_LOST, 0, 0);
  expect(0x11, 127, LINE_STRAIGHT, 200, 200);
  expect(0x1F, 128, LINE_BLACK, 0, 0);
  expect(0, 129, LINE_LOST, 0, 0);
  // 右弯持续压线、短暂读数不明、出弯回正，再进入左弯。
  expect(0x18, 200, LINE_RIGHT, 380, 20);
  expect(0x18, 800, LINE_RIGHT, 380, 20);
  expect(0, 850, LINE_HOLD, 123, 7);
  expect(0x11, 900, LINE_STRAIGHT, 200, 200);
  expect(0, 910, LINE_HOLD, 65, 65);
  expect(0x03, 950, LINE_LEFT, 20, 380);
  expect(0, 990, LINE_HOLD, 7, 123);
  expect(0x06, 1000, LINE_LEFT, 30, 310);
  expect(0x04, 1010, LINE_HOLD, 12, 118);
  expect(0x11, 1100, LINE_STRAIGHT, 200, 200);
  expect(0x10, UINT32_MAX - 19, LINE_RIGHT, 260, 140);
  expect(0, 99, LINE_HOLD, 84, 46);
  expect(0, 100, LINE_LOST, 0, 0);

  // 每组先恢复居中，再比较镜像输入的左右轮输出。
  for (uint8_t mask = 0; mask < 32; ++mask) {
    uint8_t mirror = 0;
    for (int i = 0; i < 5; ++i) {
      mirror = (mirror << 1) | ((mask >> i) & 1);
    }
    const uint32_t t = 200 + mask * 4;
    line_follow_update(LINE_CENTERED, t);
    const LineCommand a = line_follow_update(mask, t + 1);
    line_follow_update(LINE_CENTERED, t + 2);
    const LineCommand b = line_follow_update(mirror, t + 3);
    assert(a.left_pwm == b.right_pwm && a.right_pwm == b.left_pwm);
    // 控制器输出原始差速，motor_drive 对每轮限幅。
    assert(a.left_pwm >= 0 && a.left_pwm <= 380);
    assert((a.action == LINE_RIGHT) == (a.left_pwm > a.right_pwm));
    assert((a.action == LINE_LEFT) == (a.left_pwm < a.right_pwm));
    assert((a.action == LINE_STRAIGHT) == (mask == 0x11));
    assert((a.action == LINE_BLACK) == (mask == 0x1F));
  }
  puts("PASS: 32 masks, mirror symmetry, steering, loss, recovery and timer wrap");
  return 0;
}
