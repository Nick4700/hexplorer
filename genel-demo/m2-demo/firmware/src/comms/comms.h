#pragma once
// Robot side of the UDP link (manual 10, M2 S2): validate, clamp, keep only the latest command.
// onPacket runs on the network core; the control task only reads the latest values.
#include <stddef.h>
#include <stdint.h>

#include <protocol.h>

#include "comms/seqlock.h"

enum class HexRx : uint8_t { OK, SHORT, MAGIC, VERSION, TYPE, LENGTH, BAD_VALUE, STALE };

struct HexCalRequest {
  uint32_t counter;   // increments with every accepted calibration packet
  uint8_t servo;
  float raw_angle;
};

class HexComms {
 public:
  // Rule 3: magic, version and exact length are checked first; a bad packet is dropped, never partly used.
  // Rule 5: numbers are clamped to config/ ranges. NaN or infinity drops the packet.
  HexRx onPacket(const uint8_t* data, size_t n, uint32_t now_ms);

  // Control side. Returns false until the first valid command.
  bool latest(HexCommand& out) const { return cmd_.read(out); }
  bool calibration(HexCalRequest& out) const { return cal_.read(out); }
  // Milliseconds since the last valid command; UINT32_MAX if none yet.
  uint32_t ageMs(uint32_t now_ms) const;
  bool linkAlive(uint32_t now_ms, uint32_t timeout_ms) const { return ageMs(now_ms) <= timeout_ms; }

  uint32_t lastSeq() const { return last_seq_.load(); }
  uint32_t accepted() const { return accepted_.load(); }
  uint32_t dropped() const { return dropped_.load(); }

 private:
  static bool finite(float v);
  SeqLock<HexCommand> cmd_;
  SeqLock<HexCalRequest> cal_;
  std::atomic<uint32_t> last_rx_ms_{0};
  std::atomic<bool> have_rx_{false};        // a valid command has arrived
  std::atomic<uint32_t> last_any_ms_{0};    // any accepted packet (for the sequence check)
  std::atomic<bool> have_seq_{false};
  std::atomic<uint32_t> last_seq_{0};
  std::atomic<uint32_t> accepted_{0}, dropped_{0};
  uint32_t cal_counter_ = 0;
};
