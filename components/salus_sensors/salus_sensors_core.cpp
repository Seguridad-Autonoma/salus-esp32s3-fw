#include "salus_sensors.hpp"
#include <cmath>
namespace salus {
static constexpr uint8_t sequence[]{1, 5, 4, 6, 2, 3};
static int index(uint8_t mask) {
  for (int i = 0; i < 6; ++i)
    if (sequence[i] == mask)
      return i;
  return -1;
}
bool angleFresh(const AngleSample &s, uint64_t now) {
  return s.valid && now >= s.timestamp_us && now - s.timestamp_us <= 90000;
}
void decodeAngle(AngleSample &s, bool ok, uint8_t hi, uint8_t lo, uint64_t now,
                 int error) {
  s.timestamp_us = now;
  s.error = ok ? 0 : error;
  s.valid = ok && !(hi & 0xf0);
  if (s.valid) {
    s.raw = (uint16_t(hi) << 8) | lo;
    s.degrees = s.raw * 360.0f / 4096.0f;
  } else {
    ++s.errors;
    if (!s.error)
      s.error = -1;
  }
}
void HallDecoder::edge(uint8_t mask, uint64_t now) {
  ++s_.edges;
  uint8_t prev = s_.mask;
  s_.mask = mask;
  if (mask == prev || mask == 0 || mask == 7) {
    ++s_.invalid_state;
    return;
  }
  int a = index(prev), b = index(mask), sign = 0;
  if (a >= 0 && b >= 0) {
    if ((a + 1) % 6 == b)
      sign = 1;
    else if ((a + 5) % 6 == b)
      sign = -1;
  }
  if (!sign) {
    ++s_.invalid_jump;
    return;
  }
  s_.direction = config_.inverted ? -sign : sign;
  if (s_.last_transition_us && now > s_.last_transition_us) {
    s_.period_us = now - s_.last_transition_us;
    s_.has_transition = true;
    ++s_.ok;
  } else if (s_.last_transition_us && now <= s_.last_transition_us) {
    s_.has_transition = false;
    s_.period_us = 0;
  }
  s_.last_transition_us = now;
}
HallSnapshot HallDecoder::snapshot(uint64_t now) const {
  auto s = s_;
  s.age_us =
      now >= s.last_transition_us ? now - s.last_transition_us : UINT64_MAX;
  s.valid = s.driver_ready && s.has_transition &&
            s.age_us <= config_.timeout_us && s.period_us > 0 &&
            config_.poles >= 2 && config_.reduction > 0 &&
            config_.diameter_m > 0;
  if (s.valid) {
    s.motor_rpm =
        60000000.0f / (s.period_us * 6 * (config_.poles / 2)) * s.direction;
    s.speed_mps = s.motor_rpm / config_.reduction * 3.14159265358979323846f *
                  config_.diameter_m / 60;
  } else {
    s.direction = 0;
    s.motor_rpm = s.speed_mps = 0;
  }
  return s;
}
} // namespace salus
