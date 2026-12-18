#pragma once
#include <stdint.h>
#include <cassert>

// 模拟 MPU-6500 的寄存器响应，实际采样和字节解码仍由固件执行。
struct SimWire {
  uint8_t device = 0x68, address = 0, reg = 0, pos = 0;
  uint8_t registers[256] = {};
  bool connected = true;
  uint8_t txError = 0;
  bool timeout = false, timeoutOnRead = false, shortRead = false;
  uint32_t clockHz = 0;
  int attempts = 0;
  int initFailuresLeft = 0;
  void begin() { clockHz = 100000; }
  void setClock(uint32_t hz) { clockHz = hz; }
  void setWireTimeout(uint32_t, bool) {}
  bool getWireTimeoutFlag() { return timeout; }
  void clearWireTimeoutFlag() { timeout = false; }
  void beginTransmission(uint8_t addr) { address = addr; pos = 0; }
  void write(uint8_t value) {
    if (pos++ == 0) reg = value;
    else registers[reg] = value;
  }
  int endTransmission(bool = true) {
    assert(clockHz == 50000);
    if (reg == 0x75 && address == device && initFailuresLeft > 0) {
      --initFailuresLeft;
      return 2;
    }
    if (reg == 0x3A) ++attempts;
    return connected && address == device ? txError : 2;
  }
  uint8_t requestFrom(uint8_t addr, uint8_t size) {
    assert(addr == device);
    if (timeoutOnRead) {
      timeout = true;
      return 0;
    }
    return shortRead ? size - 1 : size;
  }
  uint8_t read() { return registers[reg++]; }
  void word(uint8_t high, int16_t value) {
    registers[high] = uint16_t(value) >> 8;
    registers[high + 1] = uint8_t(value);
  }
};
extern SimWire Wire;
