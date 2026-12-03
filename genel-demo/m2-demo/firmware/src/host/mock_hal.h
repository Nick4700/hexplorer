#pragma once
// Hardware layer without hardware: scripted sensors, a record of every call. Used by the unit tests and the simulator.
#include <string.h>

#include <string>
#include <vector>

#include "hal/hal.h"

class MockHal : public HexHal {
 public:
  uint32_t boot_faults = 0;
  uint32_t t_us = 0;
  bool oe = false;
  uint16_t ticks[HEX_SERVOS] = {};
  HexImuSample imu = {0, 0, 9.80665f, 0, 0, 0};
  uint16_t tof[HEX_NUM_TOF] = {500, 500, 500, 500, 500, 500, 500};
  float volts = 8.2f, amps = 1.0f;
  bool estop = false;
  bool led = false, buzzer = false;
  std::string events;            // W = servo write, I = imu, T = tof, P = power, E<0|1> = OE
  int servo_writes = 0, oe_changes = 0;

  uint32_t init() override { return boot_faults; }
  uint32_t nowUs() override { return realtime_ ? clockUs() : t_us; }
  void setOutputEnable(bool on) override { if (on != oe) ++oe_changes; oe = on; events += on ? "E1" : "E0"; }
  bool writeServoTicks(const uint16_t t[HEX_SERVOS]) override { memcpy(ticks, t, sizeof ticks); ++servo_writes; events += 'W'; return true; }
  bool readImu(HexImuSample& o) override { events += 'I'; o = imu; return true; }
  uint16_t readTofMm(int slot) override { events += 'T'; return tof[slot]; }
  bool readPower(float& v, float& a) override { events += 'P'; v = volts; a = amps; return true; }
  bool estopPressed() override { return estop; }
  void setLed(bool on) override { led = on; }
  void setBuzzer(bool on) override { buzzer = on; }

  void advanceMs(uint32_t ms) { t_us += ms * 1000; }
  void useRealClock() { realtime_ = true; }
  uint32_t nowMs() { return nowUs() / 1000; }
  bool anyServoPulse() const { for (uint16_t t : ticks) if (t) return true; return false; }
  void clearEvents() { events.clear(); }

 private:
  static uint32_t clockUs();
  bool realtime_ = false;
};
