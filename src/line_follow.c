#include "line_follow.h"
#include <Arduino.h>
#include "config.h"

static const uint8_t pins[] = {
  LINE_SENSOR1_PIN, LINE_SENSOR2_PIN, LINE_SENSOR3_PIN,
  LINE_SENSOR4_PIN, LINE_SENSOR5_PIN
};

void line_follow_init(void) {
  for (uint8_t i = 0; i < 5; ++i) {
    pinMode(pins[i], INPUT);
  }
}

uint8_t line_follow_read(void) {
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 5; ++i) {
    mask = (mask << 1) | (digitalRead(pins[i]) == LINE_BLACK_LEVEL);
  }
  return mask;
}
