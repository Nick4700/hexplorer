#pragma once
// Hardware layer interface (manual 5, S1). The ESP32 implementation is esp32/hal_esp32.cpp; tests and the host
// simulator use a mock. Everything above this line is plain C++17 with no Arduino headers.
#include <stdint.h>

#include <protocol.h>

#include "safety/faults.h"

constexpr int HEX_SERVOS = 18;

struct HexImuSample {       // body frame, SI units
  float ax, ay, az;         // m/s^2
  float gx, gy, gz;         // rad/s
};

class HexHal {
 public:
  virtual ~HexHal() {}
  // Boot: bring up I2C devices. Returns HEX_FAULT_* bits for what failed. Servo outputs stay disabled.
  virtual uint32_t init() = 0;
  virtual uint32_t nowUs() = 0;
  // OE line of both PCA9685. false = every servo output off (manual 5.5), whatever the PWM registers hold.
  virtual void setOutputEnable(bool on) = 0;
  // Servo write: PCA9685 off-tick (0..4095) per servo, 0 = channel fully off (no pulse).
  virtual bool writeServoTicks(const uint16_t ticks[HEX_SERVOS]) = 0;
  virtual bool readImu(HexImuSample& out) = 0;
  virtual uint16_t readTofMm(int slot) = 0;                 // 0xFFFF = invalid
  virtual bool readPower(float& volts, float& amps) = 0;
  virtual bool estopPressed() = 0;
  virtual void setLed(bool on) = 0;
  virtual void setBuzzer(bool on) = 0;
};
