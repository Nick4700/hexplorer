#include "safety/safety.h"

#include "generated/hex_tables.h"

void BatteryMonitor::update(float volts, float dt_s) {
  if (!seeded_) { v_ = volts; seeded_ = true; }
  else v_ += (volts - v_) * (dt_s / (kBattFilterS + dt_s));
  if (state_ == HexBattery::CUTOFF) return;   // latched
  if (v_ <= kBattCutoffV) { state_ = HexBattery::CUTOFF; return; }
  if (state_ == HexBattery::OK && v_ <= kBattWarningV) state_ = HexBattery::WARNING;
  else if (state_ == HexBattery::WARNING && v_ > kBattWarningV + kBattHysteresisV) state_ = HexBattery::OK;
}

bool EstopInput::update(bool raw) {
  if (raw == stable_) { count_ = 0; return stable_; }
  if (++count_ >= 3) { stable_ = raw; count_ = 0; }   // 3 ticks = 60 ms at 50 Hz
  return stable_;
}
