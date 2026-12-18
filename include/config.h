#ifndef GONGXUN_CONFIG_H
#define GONGXUN_CONFIG_H

// Arduino Mega 2560 接线表。以下数字均为 Mega 的数字引脚号。
// Mega、传感器、TB6612 和电机电源负极共地。

// 五路灰度数字输出，按小车前进方向从左到右排列。
#define LINE_SENSOR1_PIN 49 // 左外
#define LINE_SENSOR2_PIN 50 // 左内
#define LINE_SENSOR3_PIN 51 // 中
#define LINE_SENSOR4_PIN 52 // 右内
#define LINE_SENSOR5_PIN 53 // 右外
#define LINE_BLACK_LEVEL LOW // 黑色输出低电平，白色输出高电平

// HC-SR04：每个模块的 VCC -> 5V，GND -> GND。
#define SONAR1_TRIG_PIN 40 // 正前
#define SONAR1_ECHO_PIN 41
#define SONAR2_TRIG_PIN 42 // 左前 45°
#define SONAR2_ECHO_PIN 43
#define SONAR3_TRIG_PIN 44 // 右前 45°
#define SONAR3_ECHO_PIN 45

// TB6612：VCC -> 5V，VM -> 符合电机额定电压的电源正极，GND -> 共地。
// AO1/AO2 -> 右电机，BO1/BO2 -> 左电机。
#define MOTOR_PWMA_PIN 6 // 右轮 A 路 PWM
#define MOTOR_PWMB_PIN 7 // 左轮 B 路 PWM

// 方向和待机信号使用普通数字输出，集中在 D29–D33。
#define MOTOR_AIN1_PIN 30 // 右轮 IN1，前进电平见 motor.c 的 right_forward_in1
#define MOTOR_AIN2_PIN 31 // 右轮 IN2
#define MOTOR_BIN1_PIN 32 // 左轮 IN1，前进电平见 motor.c 的 left_forward_in1
#define MOTOR_BIN2_PIN 33 // 左轮 IN2
#define MOTOR_STBY_PIN 29

// MPU-6500（预留）：GND -> 共地，供电按模块规格接。
// SDA/SCL 是 Mega 的固定硬件 I2C 引脚。模块若无 5V I2C 电平转换，外接转换器。
#define IMU_SDA_PIN 20
#define IMU_SCL_PIN 21

#endif // GONGXUN_CONFIG_H
