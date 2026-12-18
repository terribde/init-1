// 比赛、直行测试和静态测试共用同一套总线配置和读帧逻辑。
#include <Arduino.h>
#include <Wire.h>
#include "mpu6500.h"

namespace {
uint8_t address;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0 && !Wire.getWireTimeoutFlag();
}

ReadResult readRegs(uint8_t reg, uint8_t *data, uint8_t count) {
  // Wire 超时标志会保留到手动清除。只判断本次事务的结果。
  Wire.clearWireTimeoutFlag();
  Wire.beginTransmission(address);
  Wire.write(reg);
  const uint8_t tx = Wire.endTransmission(false);
  if (tx == 5 || Wire.getWireTimeoutFlag()) return ReadResult::Timeout;
  if (tx == 2) return ReadResult::AddressNack;
  if (tx == 3) return ReadResult::DataNack;
  if (tx != 0) return ReadResult::BusError;

  const uint8_t received = Wire.requestFrom(address, count);
  if (Wire.getWireTimeoutFlag()) return ReadResult::Timeout;
  if (received != count) return ReadResult::ShortRead;
  for (uint8_t i = 0; i < count; ++i) {
    data[i] = Wire.read();
  }
  return ReadResult::Ready;
}

int16_t signedWord(const uint8_t *p) {
  return static_cast<int16_t>((uint16_t(p[0]) << 8) | p[1]);
}
}

bool beginMpu6500() {
  Wire.begin(); // Mega 固定 SDA=D20，SCL=D21
  Wire.setClock(50000UL); // 50 kHz，含重新初始化
  Wire.setWireTimeout(5000, true);
  for (address = 0x68; address <= 0x69; ++address) {
    uint8_t id;
    if (readRegs(0x75, &id, 1) != ReadResult::Ready || id != 0x70) {
      continue;
    }
    if (!writeReg(0x6B, 0x80)) return false; // 复位，清除上次程序留下的设置
    delay(100);
    if (!writeReg(0x6B, 0x01) ||  // 唤醒，自动选择时钟
        !writeReg(0x1A, 0x04) ||  // 陀螺仪低通滤波
        !writeReg(0x19, 0x04) ||  // 1 kHz / 5，控制循环每 10 ms 取最新值
        !writeReg(0x1B, 0x00) ||  // ±250 °/s
        !writeReg(0x1C, 0x00) ||  // ±2 g
        !writeReg(0x38, 0x01)) {  // 启用新数据标志，无需连接 INT
      return false;
    }
    delay(150);
    return true;
  }
  return false;
}

ReadResult readMpu6500(ImuSample &sample) {
  // 一次读取 INT_STATUS 到 GYRO_ZOUT_L，避免重复积分旧样本。
  uint8_t data[15];
  const ReadResult status = readRegs(0x3A, data, sizeof(data));
  if (status != ReadResult::Ready) return status;
  if (!(data[0] & 1)) return ReadResult::Waiting;
  sample.accelZ = signedWord(data + 5) / 16384.0f;
  sample.gyroZ = signedWord(data + 13) / 131.0f;
  return ReadResult::Ready;
}
