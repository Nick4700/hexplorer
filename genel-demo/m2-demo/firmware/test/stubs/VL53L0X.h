#pragma once
#include <stdint.h>
// the part of the Pololu VL53L0X library that the firmware uses
class VL53L0X {
 public:
  enum regAddr : uint8_t { RESULT_INTERRUPT_STATUS = 0x13 };
  void setTimeout(uint16_t timeout);
  bool init(bool io_2v8 = true);
  void setAddress(uint8_t new_addr);
  void startContinuous(uint32_t period_ms = 0);
  uint16_t readRangeContinuousMillimeters();
  bool timeoutOccurred();
  uint8_t readReg(regAddr reg);
};
