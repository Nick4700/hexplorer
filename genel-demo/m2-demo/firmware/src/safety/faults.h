#pragma once
// Fault bits for HexTelemetry.faults. protocol.h says "defined by M2". Bits 0-6 are the M5 demo's proposal
// (m5-demo/hexproto.py FAULTS) and are used unchanged; 7-10 are M2's additions. To be agreed, then moved to protocol.h.
#include <stdint.h>

enum HexFault : uint32_t {
  HEX_FAULT_COMM_LOST       = 1u << 0,  // no valid command within the watchdog timeout (clears with the next valid command)
  HEX_FAULT_JOINT_LIMIT     = 1u << 1,  // the hardware layer clamped a joint (held ~1 s so it is visible at 50 Hz)
  HEX_FAULT_BATTERY_WARNING = 1u << 2,
  HEX_FAULT_BATTERY_CUTOFF  = 1u << 3,  // latched until reboot
  HEX_FAULT_ESTOP           = 1u << 4,  // e-stop input pressed
  HEX_FAULT_IK_UNREACHABLE  = 1u << 5,  // reserved for the motion library
  HEX_FAULT_LIMITED         = 1u << 6,  // reserved for the motion library (step made smaller than asked)
  HEX_FAULT_IMU_MISSING     = 1u << 7,  // MPU6050 failed at boot: leveling and upside-down detection disabled
  HEX_FAULT_POWER_MISSING   = 1u << 8,  // INA226 failed at boot: battery cut-off disabled (hardware buzzer still works)
  HEX_FAULT_TOF_MISSING     = 1u << 9,  // at least one VL53L0X failed at boot: that slot reports 0xFFFF
  HEX_FAULT_SERVO_DRIVER    = 1u << 10, // a PCA9685 did not answer at boot: no servo output, cannot arm
};
