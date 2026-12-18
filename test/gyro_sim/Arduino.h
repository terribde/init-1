#pragma once
#include <stdint.h>
#include <string>

using __FlashStringHelper = char;
#define F(s) s
#define LOW 0
#define OUTPUT 1
void digitalWrite(uint8_t pin, uint8_t level);
void pinMode(uint8_t pin, uint8_t mode);
#define constrain(x, lo, hi) ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

extern uint32_t clockMs;
inline uint32_t millis() { return clockMs; }
inline uint32_t micros() { return clockMs * 1000U; }
inline void delay(uint32_t ms) { clockMs += ms; }

struct SimSerial {
  bool abortRun = false;
  std::string lastMessage;
  void begin(int) {}
  int availableForWrite() { return 63; }
  int available() { return abortRun; }
  int read() { abortRun = false; return 'x'; }
  template<typename T> void print(T) {}
  template<typename T> void println(T) {}
  void println(const char *s) { lastMessage = s; }
};
extern SimSerial Serial;
