#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>
#include "config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 TB6612 电机驱动引脚并使能 STBY
 */
void motor_init(void);

/** 左右轮各自使用 -255 到 255，正数前进，0 制动。 */
void motor_drive(int left, int right);
void motor_stop(void);

/**
 * @brief 运行原 motor.ino 中的电机正反转测试流程
 */
void motor_run_test(void);

#ifdef __cplusplus
}
#endif

#endif // MOTOR_H
