#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>

// 从左外到右外对应 bit4 到 bit0。1 表示黑色，0 表示白色。
enum {
  LINE_CENTERED = 0x11,  // 10001
  LINE_ALL_BLACK = 0x1F  // 11111
};

typedef enum {
  LINE_STRAIGHT, LINE_LEFT, LINE_RIGHT, LINE_HOLD, LINE_LOST, LINE_BLACK
} LineAction;

typedef struct {
  LineAction action;
  int left_pwm;
  int right_pwm;
} LineCommand;

#ifdef __cplusplus
extern "C" {
#endif

void line_follow_init(void);
uint8_t line_follow_read(void);

// 根据黑白状态计算轮速。主程序和串口调试共用，内部记住最近一次有效方向。
LineCommand line_follow_update(uint8_t mask, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif // LINE_FOLLOW_H
