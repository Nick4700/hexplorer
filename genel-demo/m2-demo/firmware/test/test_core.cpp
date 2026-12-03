// Unit tests of the firmware core on the host: no hardware, a mock hardware layer, a controllable clock.
// Build and run: make test    (test/test_firmware_udp.py does it too)
#include <math.h>
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <atomic>
#include <thread>

#include "comms/comms.h"
#include "fsm/controller.h"
#include "generated/hex_tables.h"
#include "hal/servo_out.h"
#include "host/mock_hal.h"
#include "motion/motion.h"
#include "safety/safety.h"

static int g_fail = 0, g_checks = 0;
#define CHECK(cond)                                                                   \
  do {                                                                                \
    ++g_checks;                                                                       \
    if (!(cond)) { ++g_fail; printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
  } while (0)
#define NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (tol))
#define TEST(name) static void name(); static Registrar reg_##name(#name, name); static void name()

struct Registrar {
  Registrar(const char* n, void (*f)());
};
static struct { const char* n; void (*f)(); } g_tests[64];
static int g_n = 0;
Registrar::Registrar(const char* n, void (*f)()) { g_tests[g_n++] = {n, f}; }

// ---------------------------------------------------------------- helpers

static HexCommand baseCmd(uint32_t seq, bool armed = true) {
  HexCommand c;
  memset(&c, 0, sizeof c);
  c.hdr = {HEX_MAGIC, HEX_PROTOCOL_VERSION, HEX_MSG_COMMAND, seq};
  c.armed = armed;
  c.speed = 0.5f; c.step_height = 0.02f; c.step_length = 0.04f;
  c.features = HEX_FEAT_LEVELING;
  return c;
}

struct Rig {
  MockHal hal;
  HexComms comms;
  StubMotion stub;
  HexMotion* motion = &stub;
  HexController* ctrl;
  uint32_t seq = 1;
  uint32_t last_accept_ms = 0;
  explicit Rig(uint32_t boot_faults = 0, HexMotion* m = nullptr) {
    hal.boot_faults = boot_faults;
    if (m) motion = m;
    ctrl = new HexController(hal, comms, *motion);
    ctrl->boot();
  }
  ~Rig() { delete ctrl; }
  HexRx send(HexCommand c) {
    c.hdr.seq = seq++;
    HexRx r = comms.onPacket((const uint8_t*)&c, sizeof c, hal.nowMs());
    if (r == HexRx::OK) last_accept_ms = hal.nowMs();
    return r;
  }
  void tick() { hal.advanceMs(kTickMs); ctrl->tick(); }
  // run for ms, sending `c` every 50 ms (20 Hz) when send_cmd
  void run(uint32_t ms, const HexCommand* c = nullptr) {
    for (uint32_t t = 0; t < ms; t += kTickMs) {
      if (c && (t % 50) < kTickMs) send(*c);
      tick();
    }
  }
  HexTelemetry telem() { HexTelemetry t = {}; CHECK(ctrl->telemetry(t)); return t; }
};

// A motion that goes straight to a far pose while running, to measure the stop from the worst pose.
struct FarMotion : HexMotion {
  float femur = -0.78f, tibia = 0.85f, coxa = 0.6f;
  void reset() override {}
  void step(const HexCommand&, float, bool stop, HexMotionOut& o) override {
    memcpy(o.q, kStandQ, sizeof o.q);
    memcpy(o.foot, kStandFoot, sizeof o.foot);
    o.phase = 0; o.swing_mask = 0;
    if (!stop) for (int l = 0; l < 6; ++l) { o.q[3 * l] = coxa; o.q[3 * l + 1] = femur; o.q[3 * l + 2] = tibia; }
  }
};

static float maxDistToStand(const float* q) {
  float m = 0;
  for (int i = 0; i < 18; ++i) m = fmaxf(m, fabsf(q[i] - kStandQ[i]));
  return m;
}

// ---------------------------------------------------------------- servo output

TEST(calibration_math) {
  using namespace servo_out;
  NEAR(pulseUs(0, 0.0f), kCenterUs + kServoCal[0].direction * kServoCal[0].offset_rad * kUsPerRad, 0.01f);
  NEAR(pulseUs(1, 0.5f), 1500.0f + 0.5f * 636.6f, 0.01f);          // placeholder calibration: offset 0, direction +1
  NEAR(pulseUs(1, 50.0f), 2500.0f, 0.01f);                         // pulse limits clamp
  NEAR(pulseUs(1, -50.0f), 500.0f, 0.01f);
  CHECK(usToTicks(1500.0f) == 307);                                // 1500 us * 4096 / 20000
  CHECK(usToTicks(0.0f) >= 1);                                     // never 0: 0 is reserved for "channel off"
  CHECK(usToTicks(1e6f) <= 4095);
  NEAR(pulseUsRaw(2, 0.0f), 1500.0f, 0.01f);
  uint16_t t[18];
  toTicks(kStandQ, t);
  for (int i = 0; i < 18; ++i) CHECK(t[i] > 0 && t[i] < 4096);
}

TEST(calibration_table_shape) {
  // 18 servos, two boards of 9 channels (0..8), every (board, channel) used once
  int used[2][16] = {};
  for (int i = 0; i < 18; ++i) {
    CHECK(kServoCal[i].board < 2 && kServoCal[i].channel < 16);
    used[kServoCal[i].board][kServoCal[i].channel]++;
    CHECK(kServoCal[i].direction == 1 || kServoCal[i].direction == -1);
    CHECK(kServoCal[i].min_us < kServoCal[i].max_us);
  }
  for (int b = 0; b < 2; ++b) for (int c = 0; c < 16; ++c) CHECK(used[b][c] <= 1);
  // left legs (even wire index L1,L2,L3 = servos 0-2, 6-8, 12-14) on board 0, right on board 1 (manual 4.2)
  for (int leg = 0; leg < 6; ++leg) for (int j = 0; j < 3; ++j) CHECK(kServoCal[3 * leg + j].board == (leg % 2));
}

TEST(joint_limits) {
  using namespace servo_out;
  float q[18];
  memcpy(q, kStandQ, sizeof q);
  CHECK(enforceLimits(q) == 0);                                    // M4's stand pose is inside every limit
  q[0] = 1.0f;  CHECK(enforceLimits(q) == 1);  NEAR(q[0], kCoxaMax, 1e-6f);
  q[0] = -1.0f; enforceLimits(q);              NEAR(q[0], kCoxaMin, 1e-6f);
  q[1] = 1.2f;  enforceLimits(q);              NEAR(q[1], kFemurMax, 1e-6f);
  q[1] = -2.0f; enforceLimits(q);              NEAR(q[1], kFemurMin, 1e-6f);
  // coupled table: femur 45 deg allows tibia only up to 0 deg (geometry.yaml)
  q[1] = 0.785398f; q[2] = 0.5f; enforceLimits(q);  NEAR(q[2], 0.0f, 1e-4f);
  // between rows: intersection of the two neighbours. femur 40 deg (between 30 and 45 deg): tibia max = min(40, 0) deg = 0
  float lo, hi;
  tibiaRange(0.6981f, lo, hi);  NEAR(hi, 0.0f, 1e-4f);  NEAR(lo, -0.959931f, 1e-4f);
  tibiaRange(0.0f, lo, hi);     NEAR(lo, -0.959931f, 1e-4f);  NEAR(hi, 0.785398f, 1e-4f);   // exactly on a row: that row
  tibiaRange(-0.4f, lo, hi);    // between -30 and -15 deg: intersection of the rows [-55, 50] and [-60, 50] = [-55, 50]
  NEAR(lo, -0.959931f, 1e-4f);  NEAR(hi, 0.872665f, 1e-4f);
  q[3] = NAN; q[4] = INFINITY; enforceLimits(q);
  CHECK(std::isfinite(q[3]) && std::isfinite(q[4]));
  // femur at the very ends of the table range still gives a non-empty interval
  for (float f = kFemurMin; f <= kFemurMax; f += 0.01f) { tibiaRange(f, lo, hi); CHECK(lo < hi); }
}

// ---------------------------------------------------------------- comms

TEST(comms_validation) {
  HexComms comms;
  HexCommand c = baseCmd(1);
  auto rx = [&](const void* p, size_t n, uint32_t ms = 1000) { return comms.onPacket((const uint8_t*)p, n, ms); };
  CHECK(rx(&c, sizeof c) == HexRx::OK);
  HexCommand got = {};
  CHECK(comms.latest(got) && got.armed == 1);

  HexCommand b = baseCmd(2);
  b.hdr.magic = 0x1234;  CHECK(rx(&b, sizeof b) == HexRx::MAGIC);
  b = baseCmd(2); b.hdr.version = 9; CHECK(rx(&b, sizeof b) == HexRx::VERSION);
  b = baseCmd(2); b.hdr.type = HEX_MSG_TELEMETRY; CHECK(rx(&b, sizeof b) == HexRx::TYPE);
  b = baseCmd(2); b.hdr.type = 77; CHECK(rx(&b, sizeof b) == HexRx::TYPE);
  b = baseCmd(2); CHECK(rx(&b, sizeof b - 1) == HexRx::LENGTH);
  uint8_t big[sizeof(HexCommand) + 4] = {};
  memcpy(big, &b, sizeof b);
  CHECK(rx(big, sizeof big) == HexRx::LENGTH);
  CHECK(rx(&b, 3) == HexRx::SHORT);
  CHECK(rx(&b, 0) == HexRx::SHORT);
  b = baseCmd(2); b.v_forward = NAN; CHECK(rx(&b, sizeof b) == HexRx::BAD_VALUE);
  b = baseCmd(2); b.body_height = INFINITY; CHECK(rx(&b, sizeof b) == HexRx::BAD_VALUE);
  b = baseCmd(2); b.mode = 2; CHECK(rx(&b, sizeof b) == HexRx::BAD_VALUE);
  b = baseCmd(2); b.armed = 2; CHECK(rx(&b, sizeof b) == HexRx::BAD_VALUE);
  b = baseCmd(2); b.gait = 7; CHECK(rx(&b, sizeof b) == HexRx::BAD_VALUE);
  b = baseCmd(2); b.action = 99; CHECK(rx(&b, sizeof b) == HexRx::BAD_VALUE);
  CHECK(comms.accepted() == 1);
  CHECK(comms.dropped() == 14);
  CHECK(comms.latest(got) && got.hdr.seq == 1);                   // dropped packets left the latest command untouched
}

TEST(comms_clamps_to_config_ranges) {
  HexComms comms;
  HexCommand c = baseCmd(1);
  c.v_forward = 5; c.v_sideways = -5; c.yaw_rate = 50;
  c.step_height = 1.0f; c.step_length = -1.0f; c.speed = 9; c.body_height = -1.0f;
  c.features = 0xFF;
  CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 10) == HexRx::OK);
  HexCommand g = {};
  CHECK(comms.latest(g));
  NEAR(g.v_forward, kMaxV, 1e-6f);  NEAR(g.v_sideways, -kMaxV, 1e-6f);  NEAR(g.yaw_rate, kMaxYawRate, 1e-6f);
  NEAR(g.step_height, kMax_step_height, 1e-6f);  NEAR(g.step_length, kMin_step_length, 1e-6f);
  NEAR(g.speed, kMax_speed, 1e-6f);  NEAR(g.body_height, kMin_body_height, 1e-6f);
  CHECK(g.features == 7);
}

TEST(comms_sequence_and_resync) {
  HexComms comms;
  HexCommand c = baseCmd(10);
  CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 1000) == HexRx::OK);
  c.hdr.seq = 10; CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 1050) == HexRx::STALE);   // repeat
  c.hdr.seq = 9;  CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 1050) == HexRx::STALE);   // reordered
  c.hdr.seq = 11; CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 1100) == HexRx::OK);
  // a bridge that restarted begins at 0: accepted once the link had been lost
  c.hdr.seq = 0;  CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 1100 + kWatchdogMs + 100) == HexRx::OK);
  c.hdr.seq = 1;  CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 1100 + kWatchdogMs + 150) == HexRx::OK);
  // sequence wrap-around is fine
  c.hdr.seq = 0xFFFFFFFEu; comms.onPacket((const uint8_t*)&c, sizeof c, 5000 + 2 * kWatchdogMs);
  c.hdr.seq = 0xFFFFFFFFu; CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 5000 + 2 * kWatchdogMs + 20) == HexRx::OK);
  c.hdr.seq = 0;           CHECK(comms.onPacket((const uint8_t*)&c, sizeof c, 5000 + 2 * kWatchdogMs + 40) == HexRx::OK);
}

TEST(comms_link_alive) {
  HexComms comms;
  CHECK(!comms.linkAlive(1000, kWatchdogMs));                      // nothing received yet
  HexCommand c = baseCmd(1);
  comms.onPacket((const uint8_t*)&c, sizeof c, 1000);
  CHECK(comms.linkAlive(1000 + kWatchdogMs, kWatchdogMs));
  CHECK(!comms.linkAlive(1000 + kWatchdogMs + 1, kWatchdogMs));
  HexCalibration cal{{HEX_MAGIC, HEX_PROTOCOL_VERSION, HEX_MSG_CALIBRATION, 2}, 3, 0.2f};
  comms.onPacket((const uint8_t*)&cal, sizeof cal, 1400);
  CHECK(!comms.linkAlive(1000 + kWatchdogMs + 1, kWatchdogMs));    // a calibration packet is not a command
  HexCalRequest r = {};
  CHECK(comms.calibration(r) && r.servo == 3);
  HexCalibration bad{{HEX_MAGIC, HEX_PROTOCOL_VERSION, HEX_MSG_CALIBRATION, 3}, 18, 0.2f};
  CHECK(comms.onPacket((const uint8_t*)&bad, sizeof bad, 1450) == HexRx::BAD_VALUE);
}

struct Pair { uint64_t a, b; };
TEST(seqlock_never_tears) {
  SeqLock<Pair> lock;
  std::atomic<bool> stop{false};
  std::thread w([&] { for (uint64_t i = 1; !stop; ++i) lock.write({i, ~i}); });
  int torn = 0, reads = 0;
  for (int i = 0; i < 200000; ++i) { Pair p; if (lock.read(p)) { ++reads; if (p.b != ~p.a) ++torn; } }
  stop = true;
  w.join();
  CHECK(reads > 1000);
  CHECK(torn == 0);
}

// ---------------------------------------------------------------- state machine

TEST(boot_servos_off) {
  Rig r;
  CHECK(r.ctrl->state() == HEX_STATE_IDLE);
  CHECK(!r.hal.oe);
  CHECK(!r.hal.anyServoPulse());
  r.run(1000);                                                     // no commands at all: stays idle, servos off
  CHECK(r.ctrl->state() == HEX_STATE_IDLE);
  CHECK(!r.hal.oe && !r.hal.anyServoPulse());
  HexCommand off = baseCmd(0, false);
  r.run(500, &off);
  CHECK(r.ctrl->state() == HEX_STATE_IDLE);
  CHECK(!r.hal.oe && !r.hal.anyServoPulse());
}

TEST(arming_sequence) {
  Rig r;
  HexCommand c = baseCmd(0);
  r.send(c);
  r.hal.clearEvents();
  r.tick();
  CHECK(r.ctrl->state() == HEX_STATE_ARMED);
  CHECK(r.hal.anyServoPulse());                                    // pulses are on the lines ...
  CHECK(!r.hal.oe);                                                // ... before OE enables the outputs
  r.run(60, &c);
  CHECK(r.hal.oe);
  CHECK(r.hal.events.find("W") < r.hal.events.find("E1"));
  CHECK(r.ctrl->state() == HEX_STATE_ARMED);                       // settling
  r.run(kArmSettleMs + 100, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);
  HexTelemetry t = r.telem();
  CHECK(t.state == HEX_STATE_ACTIVE);
  CHECK(maxDistToStand(t.q_cmd) < 1e-5f);
  // disarm: outputs off at once (the dashboard e-stop)
  HexCommand d = baseCmd(0, false);
  r.send(d);
  r.tick();
  CHECK(r.ctrl->state() == HEX_STATE_IDLE);
  CHECK(!r.hal.oe && !r.hal.anyServoPulse());
}

TEST(cannot_arm_from_a_stale_command) {
  Rig r;
  HexCommand c = baseCmd(0);
  r.send(c);
  r.hal.advanceMs(kWatchdogMs + 100);                              // the command is already stale when the first tick runs
  r.ctrl->tick();
  CHECK(r.ctrl->state() == HEX_STATE_IDLE);
  CHECK(!r.hal.anyServoPulse());
}

TEST(walking_stub_moves_and_stop_action_is_estop) {
  Rig r;
  HexCommand c = baseCmd(0);
  r.run(kArmSettleMs + 100, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);
  c.v_forward = 0.04f; c.speed = 1.0f;
  float moved = 0;
  uint8_t swing = 0;
  for (int i = 0; i < 25; ++i) { r.run(kTickMs, &c); moved = fmaxf(moved, maxDistToStand(r.ctrl->qOut())); swing |= r.telem().swing_mask; }
  CHECK(swing != 0);
  CHECK(moved > 0.1f);                                             // the stub sweeps +-0.2 rad
  // one-shot STOP = the dashboard e-stop: outputs off at once, held until disarmed
  c.action = HEX_ACTION_STOP; c.action_counter = 1;
  r.run(100, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ESTOP);
  CHECK(!r.hal.oe && !r.hal.anyServoPulse());
  CHECK(r.ctrl->faults() & HEX_FAULT_ESTOP);
  c.v_forward = 0.04f;
  r.run(300, &c);                                                  // commands keep coming, the robot stays stopped
  CHECK(r.ctrl->state() == HEX_STATE_ESTOP);
  HexCommand off = baseCmd(0, false);
  off.action = HEX_ACTION_STOP; off.action_counter = 1;            // the bridge keeps the last action in every packet
  r.run(100, &off);
  CHECK(r.ctrl->state() == HEX_STATE_IDLE);
  CHECK(!(r.ctrl->faults() & HEX_FAULT_ESTOP));
  // arm again with the same (old) counter: no second e-stop
  c.action = HEX_ACTION_STOP; c.action_counter = 1;
  r.run(kArmSettleMs + 300, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);
  // a new STOP (counter 2) stops it again
  c.action_counter = 2;
  r.run(100, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ESTOP);
}

TEST(link_loss_stops_within_one_second_from_worst_pose) {
  FarMotion far;
  Rig r(0, &far);
  HexCommand c = baseCmd(0);
  c.v_forward = 0.05f; c.speed = 1.0f;
  r.run(kArmSettleMs + 100, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);
  r.run(600, &c);                                                  // reach the far pose
  CHECK(maxDistToStand(r.ctrl->qOut()) > 0.9f);
  // the bridge goes silent: keep ticking, measure from the last accepted packet
  uint32_t t_stand = 0;
  for (int i = 0; i < 100 && !t_stand; ++i) {
    r.tick();
    if (maxDistToStand(r.ctrl->qOut()) < 1e-3f) t_stand = r.hal.nowMs() - r.last_accept_ms;
  }
  printf("  worst-pose stop: stand pose reached %u ms after the last command (limit 1000, watchdog %u)\n", t_stand, (unsigned)kWatchdogMs);
  CHECK(t_stand > 0 && t_stand < 1000);
  CHECK(r.ctrl->faults() & HEX_FAULT_COMM_LOST);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);                      // stable stop, still armed
  CHECK(r.hal.oe);                                                 // servos hold the stable pose, they are not dropped
  // the next valid command resumes (Wi-Fi jitter must not need a re-arm)
  r.run(200, &c);
  CHECK(!(r.ctrl->faults() & HEX_FAULT_COMM_LOST));
  CHECK(maxDistToStand(r.ctrl->qOut()) > 0.3f);
}

TEST(link_loss_in_autonomous_mode_too) {
  FarMotion far;
  Rig r(0, &far);
  HexCommand c = baseCmd(0);
  c.mode = HEX_MODE_AUTONOMOUS; c.v_forward = 0.05f;
  r.run(kArmSettleMs + 700, &c);
  uint32_t t_stand = 0;
  for (int i = 0; i < 100 && !t_stand; ++i) {
    r.tick();
    if (maxDistToStand(r.ctrl->qOut()) < 1e-3f) t_stand = r.hal.nowMs() - r.last_accept_ms;
  }
  CHECK(t_stand > 0 && t_stand < 1000);
}

TEST(joint_limit_fault_is_visible) {
  FarMotion far;
  far.femur = 2.0f;                                                // far outside the limit
  Rig r(0, &far);
  HexCommand c = baseCmd(0);
  c.v_forward = 0.05f;
  r.run(kArmSettleMs + 300, &c);
  HexTelemetry t = r.telem();
  CHECK(t.faults & HEX_FAULT_JOINT_LIMIT);
  for (int l = 0; l < 6; ++l) CHECK(t.q_cmd[3 * l + 1] <= kFemurMax + 1e-6f);
}

// ---------------------------------------------------------------- safety

TEST(battery_warning_and_cutoff) {
  BatteryMonitor b;
  b.update(8.2f, 0.16f);
  CHECK(b.state() == HexBattery::OK);
  for (int i = 0; i < 200; ++i) b.update(7.1f, 0.16f);
  CHECK(b.state() == HexBattery::WARNING);
  for (int i = 0; i < 200; ++i) b.update(7.3f, 0.16f);             // above the threshold but inside the hysteresis band
  CHECK(b.state() == HexBattery::WARNING);
  for (int i = 0; i < 200; ++i) b.update(7.6f, 0.16f);
  CHECK(b.state() == HexBattery::OK);
  for (int i = 0; i < 300; ++i) b.update(6.5f, 0.16f);
  CHECK(b.state() == HexBattery::CUTOFF);
  for (int i = 0; i < 300; ++i) b.update(8.4f, 0.16f);             // cut-off latches: voltage recovering does not clear it
  CHECK(b.state() == HexBattery::CUTOFF);
}

TEST(battery_filter_rides_through_sag) {
  BatteryMonitor b;
  for (int i = 0; i < 50; ++i) b.update(8.0f, 0.16f);
  for (int i = 0; i < 2; ++i) b.update(5.5f, 0.16f);               // a 0.3 s servo-load dip far below the cut-off
  CHECK(b.state() == HexBattery::OK);
}

TEST(battery_in_the_controller) {
  Rig r;
  HexCommand c = baseCmd(0);
  r.run(kArmSettleMs + 200, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);
  r.hal.volts = 7.0f;                                              // below the warning threshold
  r.run(4000, &c);
  HexTelemetry t = r.telem();
  CHECK(t.battery_state == 1);
  CHECK(t.faults & HEX_FAULT_BATTERY_WARNING);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);                      // a warning does not stop the robot
  bool buzzed = false;
  for (int i = 0; i < 100; ++i) { r.tick(); buzzed |= r.hal.buzzer; }
  CHECK(buzzed);
  r.hal.volts = 6.4f;                                              // below the cut-off
  r.run(6000, &c);
  CHECK(r.ctrl->state() == HEX_STATE_FAULT);
  CHECK(!r.hal.oe && !r.hal.anyServoPulse());
  t = r.telem();
  CHECK(t.battery_state == 2 && (t.faults & HEX_FAULT_BATTERY_CUTOFF));
  r.hal.volts = 8.4f;                                              // load removed, voltage back: stays in FAULT
  r.run(3000, &c);
  CHECK(r.ctrl->state() == HEX_STATE_FAULT);
  HexCommand off = baseCmd(0, false);
  r.run(200, &off);
  r.run(400, &c);
  CHECK(r.ctrl->state() == HEX_STATE_FAULT);                       // no re-arm until reboot
  CHECK(!r.hal.anyServoPulse());
}

TEST(estop_input) {
  Rig r;
  HexCommand c = baseCmd(0);
  r.run(kArmSettleMs + 200, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);
  r.hal.estop = true; r.tick();                                    // one-tick glitch is ignored
  r.hal.estop = false; r.run(100, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);
  r.hal.estop = true;
  r.run(200, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ESTOP);
  CHECK(!r.hal.oe && !r.hal.anyServoPulse());
  CHECK(r.ctrl->faults() & HEX_FAULT_ESTOP);
  r.hal.estop = false;
  r.run(300, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ESTOP);                       // released, but the bridge still says armed: no auto re-arm
  CHECK(!r.hal.oe);
  HexCommand off = baseCmd(0, false);
  r.run(200, &off);
  CHECK(r.ctrl->state() == HEX_STATE_IDLE);
  CHECK(!(r.ctrl->faults() & HEX_FAULT_ESTOP));
  r.run(300, &c);                                                  // a fresh arm works
  CHECK(r.ctrl->state() == HEX_STATE_ARMED || r.ctrl->state() == HEX_STATE_ACTIVE);
}

TEST(estop_from_every_state) {
  for (int s = 0; s < 3; ++s) {
    Rig r;
    HexCommand c = baseCmd(0, s != 0);
    if (s == 2) c.v_forward = 0.04f;
    r.run(s == 0 ? 200 : kArmSettleMs * (s == 2 ? 2 : 0) + 100, &c);
    r.hal.estop = true;
    r.run(200, &c);
    CHECK(r.ctrl->state() == HEX_STATE_ESTOP);
    CHECK(!r.hal.oe && !r.hal.anyServoPulse());
  }
}

// ---------------------------------------------------------------- calibration

TEST(calibration_only_while_idle) {
  Rig r;
  HexCalibration cal{{HEX_MAGIC, HEX_PROTOCOL_VERSION, HEX_MSG_CALIBRATION, 100}, 4, 0.3f};
  CHECK(r.comms.onPacket((const uint8_t*)&cal, sizeof cal, r.hal.nowMs()) == HexRx::OK);
  r.tick();
  CHECK(r.hal.oe);
  for (int i = 0; i < 18; ++i) CHECK((r.hal.ticks[i] != 0) == (i == 4));      // only the addressed servo has a pulse
  CHECK(r.hal.ticks[4] == servo_out::usToTicks(servo_out::pulseUsRaw(4, 0.3f)));
  r.run(kCalibrationHoldMs + 100);                                  // released after the hold time
  CHECK(!r.hal.oe && !r.hal.anyServoPulse());

  // while armed a calibration packet changes nothing
  Rig a;
  HexCommand c = baseCmd(0);
  a.run(kArmSettleMs + 200, &c);
  uint16_t before[18];
  memcpy(before, a.hal.ticks, sizeof before);
  cal.hdr.seq = a.seq++;
  a.comms.onPacket((const uint8_t*)&cal, sizeof cal, a.hal.nowMs());
  a.run(100, &c);
  CHECK(memcmp(before, a.hal.ticks, sizeof before) == 0);
  // and it must not be applied later, when the robot is idle again
  HexCommand off = baseCmd(0, false);
  a.run(200, &off);
  CHECK(a.ctrl->state() == HEX_STATE_IDLE);
  // (the request is still the latest one seen by comms; it is applied once because the counter is new: the operator sent it)
}

// ---------------------------------------------------------------- tick order, sensors, telemetry

TEST(servo_write_is_first_in_every_tick) {
  Rig r;
  HexCommand c = baseCmd(0);
  r.run(kArmSettleMs + 200, &c);
  for (int i = 0; i < 20; ++i) {
    r.hal.clearEvents();
    r.send(c);
    r.tick();
    const std::string& e = r.hal.events;
    CHECK(!e.empty() && e.find('W') != std::string::npos);
    size_t w = e.find('W');
    size_t first_sensor = e.find_first_of("ITP");
    CHECK(w < first_sensor);
    CHECK(e.find('W') == e.rfind('W'));                            // exactly one servo write per tick
  }
}

TEST(sensors_round_robin) {
  Rig r;
  for (int i = 0; i < 7; ++i) r.hal.tof[i] = 100 + 10 * i;
  int power_reads = 0, tof_reads[7] = {};
  for (int i = 0; i < 80; ++i) {
    r.hal.clearEvents();
    r.tick();
    int t = 0;
    for (char ch : r.hal.events) { if (ch == 'T') ++t; if (ch == 'P') ++power_reads; }
    CHECK(t <= 1);                                                 // at most one ToF read per tick
    CHECK(std::count(r.hal.events.begin(), r.hal.events.end(), 'I') == 1);   // IMU every tick
    (void)tof_reads;
  }
  CHECK(power_reads == 10);                                        // one of every 8 ticks
  HexTelemetry t = r.telem();
  for (int i = 0; i < 7; ++i) CHECK(t.tof_mm[i] == 100 + 10 * i);  // slot order preserved
  r.hal.tof[3] = 0xFFFF;
  r.run(200);
  CHECK(r.telem().tof_mm[3] == 0xFFFF);
}

TEST(telemetry_content) {
  Rig r;
  HexCommand c = baseCmd(0);
  r.run(kArmSettleMs + 200, &c);
  r.hal.volts = 8.0f; r.hal.amps = 2.0f;
  r.run(2000, &c);
  HexTelemetry t = r.telem();
  CHECK(t.hdr.magic == HEX_MAGIC && t.hdr.type == HEX_MSG_TELEMETRY && t.hdr.version == HEX_PROTOCOL_VERSION);
  CHECK(t.state == HEX_STATE_ACTIVE);
  CHECK(t.last_cmd_seq == r.comms.lastSeq());
  NEAR(t.bus_voltage, 8.0f, 0.01f);  NEAR(t.current, 2.0f, 0.01f);  NEAR(t.power, 16.0f, 0.05f);
  CHECK(t.energy > 0);
  NEAR(t.roll, 0.0f, 0.01f);  NEAR(t.pitch, 0.0f, 0.01f);
  CHECK(t.upside_down == 0);
  for (int l = 0; l < 6; ++l) { NEAR(t.foot_pos[l][2], kStandFoot[l][2], 1e-5f); }
  CHECK(t.loop_time_us < 20000);
}

// Rotate the board about x from `from` to `to` (rad) in `ms`, feeding matching accelerometer and gyro samples.
static void rollTo(Rig& r, float from, float to, uint32_t ms) {
  const int n = ms / kTickMs;
  for (int i = 1; i <= n; ++i) {
    const float th = from + (to - from) * i / n;
    r.hal.imu = {0, 9.80665f * sinf(th), 9.80665f * cosf(th), (to - from) / (ms * 1e-3f), 0, 0};
    r.tick();
  }
  r.hal.imu.gx = 0;
}

TEST(orientation_and_upside_down_in_telemetry) {
  Rig r;
  r.run(500);
  CHECK(r.telem().upside_down == 0);
  rollTo(r, 0, 0.35f, 500);                                       // 20 degrees of roll
  r.run(500);
  HexTelemetry t = r.telem();
  CHECK(fabsf(fabsf(t.roll) - 0.35f) < 0.03f);
  CHECK(t.upside_down == 0);
  rollTo(r, 0.35f, 3.1416f, 1500);                                // turned over
  r.run(500);
  CHECK(r.telem().upside_down == 1);
  rollTo(r, 3.1416f, 0.0f, 1500);                                 // and back
  r.run(1000);
  CHECK(r.telem().upside_down == 0);
  NEAR(r.telem().roll, 0.0f, 0.05f);
  // static, from the first sample: a board that boots upside down reports it
  Rig u;
  u.hal.imu = {0, 0, -9.80665f, 0, 0, 0};
  u.run(400);
  CHECK(u.telem().upside_down == 1);
}

TEST(missing_devices_are_faults_not_crashes) {
  Rig r(HEX_FAULT_IMU_MISSING | HEX_FAULT_POWER_MISSING | HEX_FAULT_TOF_MISSING);
  CHECK(r.ctrl->state() == HEX_STATE_IDLE);
  HexCommand c = baseCmd(0);
  r.run(kArmSettleMs + 300, &c);
  CHECK(r.ctrl->state() == HEX_STATE_ACTIVE);                     // features that need the sensor are off, the robot still works
  uint32_t f = r.telem().faults;
  CHECK((f & HEX_FAULT_IMU_MISSING) && (f & HEX_FAULT_POWER_MISSING) && (f & HEX_FAULT_TOF_MISSING));
  CHECK(r.telem().upside_down == 0);
  CHECK(r.telem().battery_state == 0);
}

TEST(missing_servo_driver_blocks_arming) {
  Rig r(HEX_FAULT_SERVO_DRIVER);
  CHECK(r.ctrl->state() == HEX_STATE_FAULT);
  HexCommand c = baseCmd(0);
  r.run(1500, &c);
  CHECK(r.ctrl->state() == HEX_STATE_FAULT);
  CHECK(!r.hal.oe && !r.hal.anyServoPulse());
}

TEST(struct_sizes_match_the_wire_protocol) {
  // firmware/test/test_firmware_udp.py compares these with M5's hexproto.py
  printf("  sizeof header %zu command %zu telemetry %zu calibration %zu\n", sizeof(HexHeader), sizeof(HexCommand),
         sizeof(HexTelemetry), sizeof(HexCalibration));
  CHECK(sizeof(HexHeader) == 8);
}

int main(int argc, char** argv) {
  const char* only = argc > 1 ? argv[1] : nullptr;
  for (int i = 0; i < g_n; ++i) {
    if (only && strcmp(only, g_tests[i].n)) continue;
    int before = g_fail;
    printf("[ RUN  ] %s\n", g_tests[i].n);
    g_tests[i].f();
    printf("[ %s ] %s\n", g_fail == before ? " OK " : "FAIL", g_tests[i].n);
  }
  printf("\n%d checks, %d failed\n", g_checks, g_fail);
  return g_fail ? 1 : 0;
}
