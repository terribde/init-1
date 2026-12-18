#ifndef SONAR_H
#define SONAR_H

#include <Arduino.h>
#include "config.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化三路超声波传感器引脚
 */
void sonar_init(void);

/**
 * @brief 测量指定超声波传感器的距离（单位：cm）
 */
float sonar_measure_cm(int trig_pin, int echo_pin);

float sonar1_read_cm(void);
float sonar2_read_cm(void);
float sonar3_read_cm(void);

#ifdef __cplusplus
}
#endif

#endif // SONAR_H
