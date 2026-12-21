#include "salus_rc.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
namespace salus {
static bool fresh(const RcInput &rc, uint64_t now) {
  return rc.valid && rc.timestamp_us && now >= rc.timestamp_us &&
         now - rc.timestamp_us <= 50000;
}
static float slew(float current, float target, float dt) {
  if (!std::isfinite(current))
    current = 0;
  if (!std::isfinite(target))
    target = 0;
  if (!std::isfinite(dt) || dt <= 0)
    return target;
  if (target > current)
    return current + std::min(target - current, 4 * dt);
  return current - std::min(current - target, 5 * dt);
}
RcDriveDecision RcDrivePolicy::step(const RcInput &rc, bool pi_fresh,
                                    bool pi_enable, bool pi_estop,
                                    uint8_t pi_brake, float max_speed,
                                    uint64_t now, float dt) {
  if (last_step_ && now < last_step_) {
    *this = RcDrivePolicy{};
  }
  last_step_ = now;
  RcDriveDecision d;
  d.fresh = fresh(rc, now);
  const int raw = d.fresh ? std::clamp(rc.throttle, -100, 100) : 0;
  if (!filter_initialized_) {
    filtered_ = raw;
    offset_ = abs(raw) <= 15 ? raw : 0;
    filter_initialized_ = true;
  } else {
    filtered_ = (filtered_ + raw) / 2;
    if (allow_offset_ && abs(raw) < 15)
      offset_ = (offset_ * 3 + filtered_) / 4;
  }
  const int value = std::clamp(filtered_ - offset_, -100, 100);
  d.filtered_throttle = filtered_;
  d.normalized_throttle = value;
  d.throttle_offset = offset_;
  if (d.fresh) {
    throttle_stamp_ = rc.timestamp_us;
    last_fresh_ = now;
  }
  d.safety_lock = d.fresh && rc.safety_switch < -20;
  const bool blocks = pi_fresh && (pi_enable || pi_brake > 0 || pi_estop);
  d.authority_allowed = !d.safety_lock && !blocks;
  if (!d.authority_allowed)
    reverse_ = false;
  else if (d.fresh) {
    if (rc.reverse_switch >= 25)
      reverse_ = true;
    else if (rc.reverse_switch <= -25)
      reverse_ = false;
  }
  if (d.authority_allowed) {
    const bool throttle_fresh = filter_initialized_ && throttle_stamp_ &&
                                now >= throttle_stamp_ &&
                                now - throttle_stamp_ <= 60000;
    int brake_input = d.fresh ? value : throttle_fresh ? value : 0;
    if (brake_input < -15)
      d.brake_percent = 100;
  }
  if (d.safety_lock) {
    d.brake_percent = 100;
    reverse_ = false;
    armed_ = false;
  }
  d.manual_brake = d.authority_allowed && d.brake_percent > 0;
  enum class State { Stale, Brake, Accel, Neutral };
  State input = State::Stale;
  if (d.authority_allowed) {
    if (d.manual_brake)
      input = State::Brake;
    else if (d.fresh && value > 3)
      input = State::Accel;
    else if (d.fresh)
      input = State::Neutral;
  }
  if (input == State::Neutral && d.fresh) {
    if (!neutral_since_)
      neutral_since_ = now;
  } else
    neutral_since_ = 0;
  bool recently = d.fresh || (last_fresh_ && now >= last_fresh_ &&
                              now - last_fresh_ <= 150000);
  if (!d.authority_allowed || !recently)
    armed_ = false;
  else if (!armed_ && d.fresh && input == State::Neutral && neutral_since_ &&
           now - neutral_since_ >= 300000)
    armed_ = true;
  const bool eligible =
      d.authority_allowed && armed_ && d.fresh && !d.manual_brake;
  const bool can_latch = d.authority_allowed && armed_ && !d.manual_brake &&
                         !(pi_fresh && pi_estop);
  const bool grace = latched_ && can_latch && last_fresh_ &&
                     now >= last_fresh_ && now - last_fresh_ <= 150000;
  d.requested = eligible || grace;
  d.using_latch = !eligible && grace;
  d.reverse_requested = can_latch && (d.fresh || grace) && reverse_;
  if (!d.requested && latched_) {
    shaped_ = 0;
    last_raw_target_ = 0;
  }
  if (previous_brake_ && !d.manual_brake) {
    release_until_ = now + 200000;
    d.reset_speed = d.authority_allowed;
  }
  previous_brake_ = d.manual_brake;
  bool hold = release_until_ && now < release_until_;
  if (!hold)
    release_until_ = 0;
  allow_offset_ = d.fresh && input == State::Neutral && neutral_since_ &&
                  now - neutral_since_ >= 250000 && !d.requested;
  latched_ = d.requested;
  if (d.requested) {
    float instant =
        d.using_latch
            ? last_raw_target_
            : (value <= 3 ? 0 : std::min(value, 100) * max_speed / 100);
    if (!std::isfinite(instant) || instant < .08f)
      instant = 0;
    last_raw_target_ = instant;
    if (!d.using_latch) {
      shaped_ = slew(shaped_, instant, dt);
      if (instant <= 0 && fabsf(shaped_) < .08f)
        shaped_ = 0;
    }
    if (hold && input == State::Neutral) {
      d.reentry_hold = true;
      shaped_ = 0;
    }
    d.raw_target_mps = instant;
    d.shaped_target_mps = shaped_;
    d.signed_target_mps = d.reverse_requested ? -shaped_ : shaped_;
  } else {
    shaped_ = 0;
    last_raw_target_ = 0;
  }
  d.armed = armed_;
  d.reverse_switch = reverse_;
  return d;
}
RcSteeringDecision RcSteeringPolicy::step(const RcInput &rc, uint64_t now) {
  if (last_step_ && now < last_step_)
    *this = RcSteeringPolicy{};
  last_step_ = now;
  RcSteeringDecision d;
  d.fresh = fresh(rc, now);
  int value = d.fresh ? std::clamp(rc.steer, -100, 100) : 0;
  if (!was_fresh_ && d.fresh) {
    capturing_ = true;
    started_ = now;
    sum_ = count_ = 0;
  }
  if (capturing_) {
    if (!d.fresh)
      capturing_ = false;
    else if (now - started_ <= 800000) {
      d.capturing_neutral = true;
      if (abs(value) <= 30) {
        sum_ += value;
        ++count_;
      }
    } else {
      if (count_ >= 8)
        offset_ = std::lround(float(sum_) / count_);
      capturing_ = false;
    }
  }
  was_fresh_ = d.fresh;
  d.offset = offset_;
  d.command = d.fresh ? std::clamp(value - offset_, -100, 100) : 0;
  return d;
}
} // namespace salus
