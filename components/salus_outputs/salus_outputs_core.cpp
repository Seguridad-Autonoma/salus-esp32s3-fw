#include "salus_outputs.hpp"
#include <algorithm>
#include <cmath>
namespace salus {
bool OutputMapping::valid() const {
  for (int angle :
       {brake_release_a, brake_apply_a, brake_release_b, brake_apply_b})
    if (angle < 0 || angle > 180)
      return false;
  return ((servo_a_pin == 40 && servo_b_pin == 41) ||
          (servo_a_pin == 41 && servo_b_pin == 40)) &&
         reverse_bit >= 0 && reverse_bit < 7 && hazard_bit >= 0 &&
         hazard_bit < 7 && reverse_bit != hazard_bit &&
         (allowed_relay_mask & (1 << reverse_bit)) &&
         (allowed_relay_mask & (1 << hazard_bit)) &&
         !(allowed_relay_mask & 0x80);
}
uint8_t throttleDuty(float p) {
  if (!std::isfinite(p))
    p = 0;
  p = std::clamp(p, 0.0f, 100.0f);
  const int command = static_cast<int>(p + .5f);
  return command <= 15 ? 62 : 62 + ((command - 15) * 166) / 85;
}
uint16_t servoPulse(int angle) {
  angle = std::clamp(angle, 0, 180);
  return 500 + (2000 * angle) / 180;
}
OutputPlan planOutputs(const ControlResult &c, const SensorSnapshot &s,
                       const OutputMapping &m, bool authorized) {
  OutputPlan p;
  p.enabled = authorized && m.valid() && s.limits_valid;
  if (!p.enabled)
    return p;
  float steering = std::isfinite(c.steering_percent)
                       ? std::clamp(c.steering_percent, -100.0f, 100.0f)
                       : 0;
  if (!angleFresh(s.angle, c.timestamp_us))
    steering = 0;
  if ((s.limit_left && steering < 0) || (s.limit_right && steering > 0))
    steering = 0;
  if (steering > 0)
    p.right_duty = static_cast<int>(steering) * 255 / 100;
  if (steering < 0)
    p.left_duty = static_cast<int>(-steering) * 255 / 100;
  p.throttle_duty =
      throttleDuty(c.inhibit != Inhibit::None || c.brake_percent || c.switching
                       ? 0
                       : c.throttle_percent);
  int brake = std::min<int>(100, c.brake_percent);
  p.servo_a_us =
      servoPulse(m.brake_release_a +
                 ((m.brake_apply_a - m.brake_release_a) * brake) / 100);
  p.servo_b_us =
      servoPulse(m.brake_release_b +
                 ((m.brake_apply_b - m.brake_release_b) * brake) / 100);
  p.relays = m.relay_idle_pattern;
  auto bit = [&](int b, bool on, bool high) {
    const uint8_t mask = 1 << b;
    if (on == high)
      p.relays |= mask;
    else
      p.relays &= ~mask;
  };
  bit(m.reverse_bit, c.reverse, m.reverse_active_high);
  bit(m.hazard_bit, c.hazard, m.hazard_active_high);
  p.relays = (p.relays & m.allowed_relay_mask) |
             (m.relay_idle_pattern & ~m.allowed_relay_mask);
  return p;
}
bool applyOutputs(const OutputPlan &p, OutputSink &sink) {
  if (!p.enabled)
    return sink.inhibit();
  // Always break before make. On ANY IO failure inhibit and report failure.
  if (p.left_duty && p.right_duty) {
    sink.inhibit();
    return false;
  }
  if (!sink.bridge(0, 0) || !sink.relay(p.relays) ||
      !sink.servo(0, p.servo_a_us) || !sink.servo(1, p.servo_b_us) ||
      !sink.throttle(p.throttle_duty) ||
      !sink.bridge(p.left_duty, p.right_duty)) {
    sink.inhibit();
    return false;
  }
  return true;
}
} // namespace salus
