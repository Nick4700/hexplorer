#pragma once
#include <stdint.h>
class Adafruit_PWMServoDriver {
 public:
  explicit Adafruit_PWMServoDriver(uint8_t addr = 0x40);
  void begin(uint8_t prescale = 0);
  void setPWMFreq(float freq);
  uint8_t setPWM(uint8_t num, uint16_t on, uint16_t off);
};
