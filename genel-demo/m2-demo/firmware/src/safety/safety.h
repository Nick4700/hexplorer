#pragma once
// Battery monitor and e-stop input (manual 5.3, 5.5; M2 S4).
#include <stdint.h>

enum class HexBattery : uint8_t { OK = 0, WARNING = 1, CUTOFF = 2 };   // = telemetry battery_state

class BatteryMonitor {
 public:
  // Filtered voltage (first-order, kBattFilterS) so servo-load sag does not trip the thresholds.
  // Cut-off latches: the voltage comes back up when the load is removed, the robot must not re-arm by itself.
  void update(float volts, float dt_s);
  HexBattery state() const { return state_; }
  float filtered() const { return v_; }
  bool seeded() const { return seeded_; }
 private:
  float v_ = 0;
  bool seeded_ = false;
  HexBattery state_ = HexBattery::OK;
};

// Mechanical e-stop input, active low, debounced over a few ticks.
class EstopInput {
 public:
  bool update(bool pressed_raw);
  bool pressed() const { return stable_; }
 private:
  uint8_t count_ = 0;
  bool stable_ = false;
};
