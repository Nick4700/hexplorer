#pragma once
// Motion library entry point as the firmware sees it (M2 spec: "M4's motion library with one step entry point").
// The real implementation is gait/ (M4), the same code that runs in simulation. Until it is linked in, StubMotion
// stands (fixed pose) or sweeps (a bench test), as the M2 spec's "stub motion library".
#include <math.h>
#include <string.h>

#include <protocol.h>

#include "generated/hex_tables.h"

struct HexMotionOut {
  float q[HEX_NUM_JOINTS];
  float foot[HEX_NUM_LEGS][3];
  float phase;
  uint8_t swing_mask;
};

class HexMotion {
 public:
  virtual ~HexMotion() {}
  // One step. `stop` = link lost or stop action: the library must come to a stable pose.
  virtual void step(const HexCommand& cmd, float dt, bool stop, HexMotionOut& out) = 0;
  virtual void reset() = 0;
};

class StubMotion : public HexMotion {
 public:
  void reset() override { phase_ = 0; }
  void step(const HexCommand& cmd, float dt, bool stop, HexMotionOut& out) override {
    memcpy(out.q, kStandQ, sizeof out.q);
    memcpy(out.foot, kStandFoot, sizeof out.foot);
    out.swing_mask = 0;
    const bool moving = !stop && (fabsf(cmd.v_forward) > 1e-3f || fabsf(cmd.v_sideways) > 1e-3f ||
                                  fabsf(cmd.yaw_rate) > 1e-3f);
    if (moving) {                                    // bench sweep of every femur, +-0.2 rad, 1 Hz at speed 1
      phase_ += dt * cmd.speed;
      if (phase_ >= 1.0f) phase_ -= 1.0f;
      const float s = 0.2f * sinf(6.2831853f * phase_);
      for (int leg = 0; leg < 6; ++leg) out.q[3 * leg + 1] += s;
      out.swing_mask = 0x15;                         // tripod A as a visible pattern in the dashboard
    }
    out.phase = phase_;
  }
 private:
  float phase_ = 0;
};
