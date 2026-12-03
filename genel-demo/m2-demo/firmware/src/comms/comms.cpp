#include "comms/comms.h"

#include <math.h>
#include <string.h>

#include "generated/hex_tables.h"

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

bool HexComms::finite(float v) { return std::isfinite(v); }

uint32_t HexComms::ageMs(uint32_t now_ms) const {
  if (!have_rx_.load()) return UINT32_MAX;
  return now_ms - last_rx_ms_.load();
}

HexRx HexComms::onPacket(const uint8_t* data, size_t n, uint32_t now_ms) {
  auto drop = [&](HexRx r) { dropped_++; return r; };
  if (n < sizeof(HexHeader)) return drop(HexRx::SHORT);
  HexHeader h;
  memcpy(&h, data, sizeof h);
  if (h.magic != HEX_MAGIC) return drop(HexRx::MAGIC);
  if (h.version != HEX_PROTOCOL_VERSION) return drop(HexRx::VERSION);
  if (h.type != HEX_MSG_COMMAND && h.type != HEX_MSG_CALIBRATION) return drop(HexRx::TYPE);
  if (n != (h.type == HEX_MSG_COMMAND ? sizeof(HexCommand) : sizeof(HexCalibration))) return drop(HexRx::LENGTH);

  // Old or repeated packets are dropped (UDP can reorder). After the link was lost the sequence restarts: a bridge
  // that was restarted begins at 0 and must be accepted again.
  const bool lost = now_ms - last_any_ms_.load() > kWatchdogMs;
  if (have_seq_.load() && !lost && (int32_t)(h.seq - last_seq_.load()) <= 0) return drop(HexRx::STALE);

  if (h.type == HEX_MSG_CALIBRATION) {
    HexCalibration c;
    memcpy(&c, data, sizeof c);
    if (c.servo >= HEX_NUM_JOINTS || !finite(c.raw_angle)) return drop(HexRx::BAD_VALUE);
    HexCalRequest r{++cal_counter_, c.servo, clampf(c.raw_angle, -3.2f, 3.2f)};
    cal_.write(r);   // a calibration packet is not a command: it does not keep the command link alive
  } else {
    HexCommand c;
    memcpy(&c, data, sizeof c);
    const float fl[] = {c.v_forward, c.v_sideways, c.yaw_rate, c.step_height, c.step_length, c.speed, c.body_height,
                        c.action_arg};
    for (float v : fl)
      if (!finite(v)) return drop(HexRx::BAD_VALUE);
    if (c.mode > HEX_MODE_AUTONOMOUS || c.armed > 1 || c.gait > HEX_GAIT_RIPPLE || c.action > HEX_ACTION_CLIMB)
      return drop(HexRx::BAD_VALUE);
    c.v_forward   = clampf(c.v_forward, -kMaxV, kMaxV);
    c.v_sideways  = clampf(c.v_sideways, -kMaxV, kMaxV);
    c.yaw_rate    = clampf(c.yaw_rate, -kMaxYawRate, kMaxYawRate);
    c.step_height = clampf(c.step_height, kMin_step_height, kMax_step_height);
    c.step_length = clampf(c.step_length, kMin_step_length, kMax_step_length);
    c.speed       = clampf(c.speed, kMin_speed, kMax_speed);
    c.body_height = clampf(c.body_height, kMin_body_height, kMax_body_height);
    c.features   &= (HEX_FEAT_LEVELING | HEX_FEAT_AUTO_SELF_RIGHT | HEX_FEAT_TOF_REFLEX);
    cmd_.write(c);
    last_rx_ms_.store(now_ms);
    have_rx_.store(true);
  }
  last_seq_.store(h.seq);
  last_any_ms_.store(now_ms);
  have_seq_.store(true);
  accepted_++;
  return HexRx::OK;
}
