#pragma once
// The control task (manual 6.1; M2 S3): one tick = latest command -> state machine -> motion step -> servo write ->
// sensor reads. Servo writes come first so sensor reads never delay them. Plain C++, no Arduino.
#include <stdint.h>

#include <estimation/orientation.h>
#include <protocol.h>

#include "comms/comms.h"
#include "comms/seqlock.h"
#include "hal/hal.h"
#include "motion/motion.h"
#include "safety/safety.h"

constexpr uint32_t kTickMs = 20;                 // 50 Hz = PCA9685 refresh
constexpr float kMaxJointRate = 5.0f;            // rad/s, a servo speed cap on every joint (MG90S no-load is about 13)
constexpr uint32_t kArmSettleMs = 500;           // time for the servos to reach the stand pose after OE goes on
constexpr uint32_t kCalibrationHoldMs = 3000;    // a raw-angle command is held this long, then the servo is released
constexpr uint32_t kLimitFaultHoldTicks = 50;    // JOINT_LIMIT stays set ~1 s so the 50 Hz telemetry shows it

class HexController {
 public:
  HexController(HexHal& hal, HexComms& comms, HexMotion& motion) : hal_(hal), comms_(comms), motion_(motion) {}

  void boot();                       // BOOT -> IDLE (or FAULT). Servos stay off.
  void tick();                       // call every kTickMs
  uint8_t state() const { return state_; }
  uint32_t faults() const { return faults_; }
  const float* qOut() const { return q_out_; }
  bool outputEnabled() const { return oe_; }
  bool telemetry(HexTelemetry& out) const { return telem_.read(out); }   // for the network core (seq set by the sender)

 private:
  void setState(uint8_t s);
  void outputsOff();
  void writeServos(const float q[HEX_SERVOS]);
  void readSensors(float dt);
  void publish(uint32_t loop_us);

  HexHal& hal_;
  HexComms& comms_;
  HexMotion& motion_;

  uint8_t state_ = HEX_STATE_BOOT;
  uint32_t faults_ = 0;
  uint32_t boot_faults_ = 0;
  bool oe_ = false;
  uint32_t armed_since_ms_ = 0;
  uint32_t last_us_ = 0;
  uint32_t tick_count_ = 0;
  uint32_t limit_hold_ = 0;
  uint8_t last_action_counter_ = 0;
  bool action_counter_seen_ = false;
  bool sw_estop_ = false;           // the dashboard e-stop (action STOP) is held until the bridge disarms
  uint32_t cal_counter_seen_ = 0;
  uint32_t cal_until_ms_ = 0;
  int cal_servo_ = -1;
  float cal_raw_ = 0;
  bool oe_pending_ = false;

  float q_out_[HEX_SERVOS] = {};
  bool q_valid_ = false;
  HexMotionOut mo_ = {};

  EstopInput estop_;
  BatteryMonitor battery_;
  hexplorer::Orientation orientation_;
  hexplorer::Attitude att_ = {0, 0, false};
  float v_ = 0, a_ = 0, energy_wh_ = 0;
  uint16_t tof_[HEX_NUM_TOF];
  int sched_ = 0;
  uint32_t last_cmd_seq_ = 0;
  SeqLock<HexTelemetry> telem_;
};
