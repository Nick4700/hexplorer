#pragma once
// Joint angle -> servo pulse (manual 4 section 5), with joint limits enforced here whatever the gait sends.
//   pulse_us = center_us + direction * (q + offset) * us_per_rad, clamped to the servo's pulse limits.
#include <stdint.h>

#include "hal/hal.h"

namespace servo_out {

constexpr uint16_t kTicksPerPeriod = 4096;
constexpr float kPeriodUs = 20000.0f;   // 50 Hz

float pulseUs(int servo, float q_rad);                 // calibrated, clamped
float pulseUsRaw(int servo, float raw_rad);            // calibration mode: no offset, only the pulse limits
uint16_t usToTicks(float us);                          // PCA9685 off-tick, 0 = channel off

// Clamp q[18] in place to geometry.yaml limits: coxa and femur by their ranges, tibia by the coupled table
// (intersection of the two neighbouring rows). Returns how many joints were changed.
int enforceLimits(float q[HEX_SERVOS]);
void tibiaRange(float q_femur, float& lo, float& hi);

void toTicks(const float q[HEX_SERVOS], uint16_t ticks[HEX_SERVOS]);

}  // namespace servo_out
