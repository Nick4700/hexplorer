#include "hal/servo_out.h"

#include <math.h>

#include "generated/hex_tables.h"

namespace servo_out {

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float pulseUs(int s, float q) {
  const HexServoCal& c = kServoCal[s];
  const float us = kCenterUs + c.direction * (q + c.offset_rad) * kUsPerRad;
  return clampf(us, c.min_us, c.max_us);
}

float pulseUsRaw(int s, float raw) {
  const HexServoCal& c = kServoCal[s];
  return clampf(kCenterUs + c.direction * raw * kUsPerRad, c.min_us, c.max_us);
}

uint16_t usToTicks(float us) {
  const int t = (int)lroundf(us * kTicksPerPeriod / kPeriodUs);
  return (uint16_t)clampf((float)t, 1.0f, (float)(kTicksPerPeriod - 1));   // never 0: 0 means "off"
}

void tibiaRange(float qf, float& lo, float& hi) {
  qf = clampf(qf, kCoupled[0][0], kCoupled[kCoupledRows - 1][0]);
  int i = 0;
  while (i < kCoupledRows - 2 && qf > kCoupled[i + 1][0]) ++i;     // rows i and i+1 enclose qf
  const float* a = kCoupled[i];
  const float* b = kCoupled[i + 1];
  lo = fmaxf(a[1], b[1]);
  hi = fminf(a[2], b[2]);
  // exactly on a grid row the row itself applies
  if (fabsf(qf - a[0]) < 1e-6f) { lo = a[1]; hi = a[2]; }
  else if (fabsf(qf - b[0]) < 1e-6f) { lo = b[1]; hi = b[2]; }
}

int enforceLimits(float q[HEX_SERVOS]) {
  int changed = 0;
  auto set = [&](float& v, float nv) { if (v != nv) { v = nv; ++changed; } };
  for (int leg = 0; leg < 6; ++leg) {
    float* j = q + 3 * leg;
    for (int k = 0; k < 3; ++k) if (!std::isfinite(j[k])) j[k] = 0;
    set(j[0], clampf(j[0], kCoxaMin, kCoxaMax));
    set(j[1], clampf(j[1], kFemurMin, kFemurMax));
    float lo, hi;
    tibiaRange(j[1], lo, hi);
    set(j[2], clampf(j[2], fmaxf(lo, kTibiaMin), fminf(hi, kTibiaMax)));
  }
  return changed;
}

void toTicks(const float q[HEX_SERVOS], uint16_t ticks[HEX_SERVOS]) {
  for (int s = 0; s < HEX_SERVOS; ++s) ticks[s] = usToTicks(pulseUs(s, q[s]));
}

}  // namespace servo_out
