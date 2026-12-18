#pragma once
#include <stdint.h>

struct ImuSample {
  float accelZ;  // g，静止时用于判断模块朝向
  float gyroZ;   // 原始 Z 轴角速度，度/秒
};

enum class ReadResult : uint8_t {
  Ready, Waiting, AddressNack, DataNack, Timeout, ShortRead, BusError
};

bool beginMpu6500();
ReadResult readMpu6500(ImuSample &sample);
