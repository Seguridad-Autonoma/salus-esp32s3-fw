#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
namespace salus {
// One PPM wire contains the channels. These are NOT separate PWM inputs.
struct RcInput {
  bool valid = false;
  int steer = 0, throttle = 0, reverse_switch = 0, safety_switch = 0;
  uint64_t timestamp_us = 0;
};
struct PpmSymbol {
  uint16_t duration0 = 0, duration1 = 0;
  uint8_t level0 = 0, level1 = 0;
};
struct PpmFrame {
  bool valid = false;
  uint8_t channelCount = 0;
  std::array<uint16_t, 12> channels{};
};
PpmFrame parsePpm(const PpmSymbol *, size_t count, uint8_t marker);
int ppmToPercent(uint32_t us);
struct RcSnapshot {
  RcInput input{};
  std::array<uint16_t, 12> channels{};
  bool polarity_locked = false;
  uint8_t marker_level = 0, channel_count = 0, trusted_frames = 0;
  uint64_t last_frame_us = 0, last_raw_us = 0;
  uint32_t raw_bursts = 0, decoded_frames = 0, decode_failures = 0;
};
class PpmDecoder {
  RcSnapshot state_{};

public:
  bool consume(const PpmSymbol *, size_t count, uint64_t received_us);
  RcSnapshot snapshot(uint64_t now);
  void resetTrust(bool reset_polarity = false);
};
struct RcDriveDecision {
  bool fresh = false, safety_lock = false, authority_allowed = false,
       armed = false;
  bool reverse_switch = false, reverse_requested = false, requested = false,
       using_latch = false;
  bool manual_brake = false, reset_speed = false, reentry_hold = false;
  int filtered_throttle = 0, normalized_throttle = 0, throttle_offset = 0;
  uint8_t brake_percent = 0;
  float raw_target_mps = 0, shaped_target_mps = 0, signed_target_mps = 0;
};
class RcDrivePolicy {
  bool filter_initialized_ = false, allow_offset_ = true;
  int filtered_ = 0, offset_ = 0;
  uint64_t throttle_stamp_ = 0, last_fresh_ = 0, neutral_since_ = 0,
           release_until_ = 0, last_step_ = 0;
  bool armed_ = false, reverse_ = false, latched_ = false,
       previous_brake_ = false;
  float shaped_ = 0, last_raw_target_ = 0;

public:
  RcDriveDecision step(const RcInput &, bool pi_fresh, bool pi_enable,
                       bool pi_estop, uint8_t pi_brake, float max_speed,
                       uint64_t now, float dt);
};
struct RcSteeringDecision {
  int command = 0, offset = 0;
  bool fresh = false, capturing_neutral = false;
};
class RcSteeringPolicy {
  bool was_fresh_ = false, capturing_ = false;
  uint64_t started_ = 0, last_step_ = 0;
  int sum_ = 0, count_ = 0, offset_ = 0;

public:
  RcSteeringDecision step(const RcInput &, uint64_t now);
};
} // namespace salus
