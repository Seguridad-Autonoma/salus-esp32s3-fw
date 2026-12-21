#pragma once
#include <cstdint>
namespace salus {
struct AngleSample {
  bool valid = false;
  float degrees = 0;
  uint16_t raw = 0;
  uint64_t timestamp_us = 0;
  int error = 0;
  uint32_t errors = 0;
};
struct HallConfig {
  bool active_low = true, inverted = true;
  uint8_t poles = 8;
  float reduction = 10, diameter_m = .45f;
  uint32_t timeout_us = 500000;
};
struct HallSnapshot {
  bool driver_ready = false, valid = false, has_transition = false;
  uint8_t mask = 0;
  int8_t direction = 0;
  uint64_t last_transition_us = 0, age_us = 0, period_us = 0;
  float motor_rpm = 0, speed_mps = 0;
  uint32_t ok = 0, invalid_state = 0, invalid_jump = 0, edges = 0;
};
class HallDecoder {
  HallConfig config_;
  HallSnapshot s_{};

public:
  explicit HallDecoder(HallConfig c = {}) : config_(c) {}
  void start(uint8_t mask) {
    s_ = {};
    s_.mask = mask;
    s_.driver_ready = true;
  }
  void edge(uint8_t mask, uint64_t now);
  HallSnapshot snapshot(uint64_t now) const;
};
struct SensorSnapshot {
  AngleSample angle{};
  HallSnapshot hall{};
  bool limit_left = false, limit_right = false;
  uint64_t timestamp_us = 0;
  bool limits_valid = false;
};
bool angleFresh(const AngleSample &, uint64_t now);
void decodeAngle(AngleSample &, bool io_ok, uint8_t msb, uint8_t lsb,
                 uint64_t now, int error);
// Runtime accessors are not used by pure-domain tests.
} // namespace salus
