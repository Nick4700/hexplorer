#include "fsm/controller.h"

#include <math.h>
#include <string.h>

#include "generated/hex_tables.h"
#include "hal/servo_out.h"

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void HexController::setState(uint8_t s) { state_ = s; }

void HexController::outputsOff() {
  uint16_t off[HEX_SERVOS] = {};
  hal_.setOutputEnable(false);
  hal_.writeServoTicks(off);
  oe_ = false;
  oe_pending_ = false;
  q_valid_ = false;
}

void HexController::writeServos(const float q[HEX_SERVOS]) {
  uint16_t ticks[HEX_SERVOS];
  servo_out::toTicks(q, ticks);
  hal_.writeServoTicks(ticks);
}

void HexController::boot() {
  setState(HEX_STATE_BOOT);
  hal_.setOutputEnable(false);                 // servos off until boot ends
  boot_faults_ = hal_.init();
  for (int i = 0; i < HEX_NUM_TOF; ++i) tof_[i] = 0xFFFF;
  uint16_t off[HEX_SERVOS] = {};
  hal_.writeServoTicks(off);
  memcpy(mo_.q, kStandQ, sizeof mo_.q);
  memcpy(mo_.foot, kStandFoot, sizeof mo_.foot);
  faults_ = boot_faults_;
  last_us_ = hal_.nowUs();
  setState((boot_faults_ & HEX_FAULT_SERVO_DRIVER) ? HEX_STATE_FAULT : HEX_STATE_IDLE);
  publish(0);
}

void HexController::tick() {
  const uint32_t t0 = hal_.nowUs();
  const uint32_t now_ms = t0 / 1000;
  float dt = (uint32_t)(t0 - last_us_) * 1e-6f;
  last_us_ = t0;
  dt = clampf(dt, 0.001f, 0.1f);
  ++tick_count_;

  HexCommand cmd;
  const bool have_cmd = comms_.latest(cmd);
  const bool link = have_cmd && comms_.linkAlive(now_ms, kWatchdogMs);
  const bool want_armed = link && cmd.armed;

  // ---- safety inputs (e-stop and battery were read on earlier ticks) ----
  const bool estop = estop_.update(hal_.estopPressed());
  if (battery_.state() == HexBattery::CUTOFF) faults_ |= HEX_FAULT_BATTERY_CUTOFF;
  if (battery_.state() == HexBattery::WARNING) faults_ |= HEX_FAULT_BATTERY_WARNING; else faults_ &= ~HEX_FAULT_BATTERY_WARNING;
  if (estop || sw_estop_) faults_ |= HEX_FAULT_ESTOP; else faults_ &= ~HEX_FAULT_ESTOP;

  // ---- state machine ----
  bool just_armed = false;
  if (state_ == HEX_STATE_FAULT) {
    // battery cut-off latches until reboot; a missing servo driver cannot recover. OE stays off.
  } else if (battery_.state() == HexBattery::CUTOFF) {
    outputsOff();
    setState(HEX_STATE_FAULT);
  } else if (estop) {
    if (state_ != HEX_STATE_ESTOP) outputsOff();
    setState(HEX_STATE_ESTOP);
  } else if (state_ == HEX_STATE_ESTOP) {
    // released: leave only after the bridge sends armed = 0 (no automatic re-arming)
    if (!estop && link && !cmd.armed) { sw_estop_ = false; faults_ &= ~HEX_FAULT_ESTOP; setState(HEX_STATE_IDLE); }
  } else if (state_ == HEX_STATE_IDLE) {
    if (want_armed) {
      just_armed = true;
      motion_.reset();
      memcpy(q_out_, kStandQ, sizeof q_out_);        // servos jump straight to the stand pose: no feedback to ramp from
      action_counter_seen_ = false;                  // an old STOP in the counter must not trigger on the first tick
      writeServos(q_out_);                           // PWM first,
      q_valid_ = true;
      oe_pending_ = true;                            // OE one tick later, after the pulses are on the lines
      armed_since_ms_ = now_ms;
      cal_servo_ = -1;
      setState(HEX_STATE_ARMED);
    }
  } else {  // ARMED or ACTIVE
    if (!(have_cmd && cmd.armed)) {                  // disarm = the dashboard e-stop: outputs off at once
      outputsOff();
      setState(HEX_STATE_IDLE);
    } else if (state_ == HEX_STATE_ARMED && now_ms - armed_since_ms_ >= kArmSettleMs && link) {
      setState(HEX_STATE_ACTIVE);
    }
  }

  const bool powered = (state_ == HEX_STATE_ARMED || state_ == HEX_STATE_ACTIVE);

  // ---- link loss: stable stop in every mode; the next valid command resumes ----
  if (powered && !link) faults_ |= HEX_FAULT_COMM_LOST; else faults_ &= ~HEX_FAULT_COMM_LOST;

  if (powered) {
    if (oe_pending_ && !just_armed) { hal_.setOutputEnable(true); oe_ = true; oe_pending_ = false; }   // the tick after the first pulses
    // one-shot actions (rule 2): act on a new counter only. STOP is the dashboard e-stop (M5 contract, M2 P4):
    // outputs off at once, held until the bridge disarms.
    if (have_cmd) {
      if (!action_counter_seen_) { last_action_counter_ = cmd.action_counter; action_counter_seen_ = true; }
      else if (cmd.action_counter != last_action_counter_) {
        last_action_counter_ = cmd.action_counter;
        if (cmd.action == HEX_ACTION_STOP) {
          sw_estop_ = true;
          faults_ |= HEX_FAULT_ESTOP;
          outputsOff();
          setState(HEX_STATE_ESTOP);
          last_cmd_seq_ = comms_.lastSeq();
          readSensors(dt);
          publish(hal_.nowUs() - t0);
          return;
        }
      }
      last_cmd_seq_ = comms_.lastSeq();
    }
    // no link, or still settling: the motion library gets "stop" = come to a stable pose
    const bool stop = !link || state_ == HEX_STATE_ARMED;
    HexCommand safe = have_cmd ? cmd : HexCommand{};
    if (stop) { safe.v_forward = safe.v_sideways = safe.yaw_rate = 0; }
    motion_.step(safe, dt, stop, mo_);

    float target[HEX_SERVOS];
    memcpy(target, mo_.q, sizeof target);
    int clamped = servo_out::enforceLimits(target);
    if (clamped) limit_hold_ = kLimitFaultHoldTicks;
    if (limit_hold_) { faults_ |= HEX_FAULT_JOINT_LIMIT; --limit_hold_; } else faults_ &= ~HEX_FAULT_JOINT_LIMIT;

    // servo speed cap: a stop from any pose is a bounded-time move to the stand pose
    const float step = kMaxJointRate * dt;
    for (int i = 0; i < HEX_SERVOS; ++i) q_out_[i] += clampf(target[i] - q_out_[i], -step, step);
    writeServos(q_out_);                             // servo write first
  } else if (state_ == HEX_STATE_IDLE) {
    // calibration: raw angle of one servo, only while idle (manual protocol: "accepted only while idle")
    HexCalRequest cr;
    if (comms_.calibration(cr) && cr.counter != cal_counter_seen_) {
      cal_counter_seen_ = cr.counter;
      cal_servo_ = cr.servo; cal_raw_ = cr.raw_angle;
      cal_until_ms_ = now_ms + kCalibrationHoldMs;
    }
    if (cal_servo_ >= 0 && (int32_t)(now_ms - cal_until_ms_) < 0) {
      uint16_t ticks[HEX_SERVOS] = {};
      ticks[cal_servo_] = servo_out::usToTicks(servo_out::pulseUsRaw(cal_servo_, cal_raw_));
      hal_.writeServoTicks(ticks);
      if (!oe_) { hal_.setOutputEnable(true); oe_ = true; }
    } else if (cal_servo_ >= 0 || oe_) {
      cal_servo_ = -1;
      outputsOff();
    }
  }
  // in ESTOP / FAULT the outputs are already off (outputsOff on entry)

  // ---- sensors: after the servo write; IMU every tick, then one of 7 ToF / power, round robin ----
  readSensors(dt);

  // ---- indicators ----
  const bool blink = (tick_count_ / 25) & 1;       // 1 Hz
  hal_.setLed(state_ == HEX_STATE_ACTIVE || (state_ == HEX_STATE_ARMED && blink) || (state_ == HEX_STATE_IDLE && blink && !(faults_ & ~HEX_FAULT_COMM_LOST)));
  hal_.setBuzzer(battery_.state() != HexBattery::OK && blink);

  publish(hal_.nowUs() - t0);
}

void HexController::readSensors(float dt) {
  HexImuSample s;
  if (!(boot_faults_ & HEX_FAULT_IMU_MISSING) && hal_.readImu(s)) {
    hexplorer::Attitude a;
    if (orientation_.update({s.ax, s.ay, s.az}, {s.gx, s.gy, s.gz}, dt, a)) att_ = a;
  }
  const int slot = sched_++ % 8;
  if (slot < HEX_NUM_TOF) {
    tof_[slot] = hal_.readTofMm(slot);
  } else if (!(boot_faults_ & HEX_FAULT_POWER_MISSING)) {
    float v, a;
    if (hal_.readPower(v, a)) {
      v_ = v; a_ = a;
      battery_.update(v, dt * 8);                    // read every 8th tick
      energy_wh_ += v * a * (dt * 8) / 3600.0f;
    }
  }
}

void HexController::publish(uint32_t loop_us) {
  HexTelemetry t;
  memset(&t, 0, sizeof t);
  t.hdr = {HEX_MAGIC, HEX_PROTOCOL_VERSION, HEX_MSG_TELEMETRY, 0};   // seq: set by the sender
  t.t_ms = hal_.nowUs() / 1000;
  t.state = state_;
  t.faults = faults_;
  t.last_cmd_seq = last_cmd_seq_;
  memcpy(t.q_cmd, q_valid_ ? q_out_ : kStandQ, sizeof t.q_cmd);
  memcpy(t.foot_pos, mo_.foot, sizeof t.foot_pos);
  t.roll = att_.roll_rad;
  t.pitch = att_.pitch_rad;
  t.yaw = 0;                                         // M3's estimator gives roll, pitch and the flag; no yaw (gyro-only drifts)
  t.upside_down = att_.upside_down ? 1 : 0;
  for (int i = 0; i < HEX_NUM_TOF; ++i) t.tof_mm[i] = tof_[i];
  t.bus_voltage = v_;
  t.current = a_;
  t.power = v_ * a_;
  t.energy = energy_wh_;
  t.battery_state = (uint8_t)battery_.state();
  t.gait_phase = mo_.phase;
  t.swing_mask = mo_.swing_mask;
  t.loop_time_us = (uint16_t)(loop_us > 65535 ? 65535 : loop_us);
  telem_.write(t);
}
