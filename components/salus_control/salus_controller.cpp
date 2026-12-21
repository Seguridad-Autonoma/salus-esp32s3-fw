#include "salus_controller.hpp"
#include <algorithm>
#include <cmath>
namespace salus {
static float clamp(float x, float lo, float hi) {
  return std::min(hi, std::max(lo, x));
}
void ReverseState::update(bool requested, uint64_t now) {
  if (now < started) {
    phase = Idle;
    started = now;
  }
  switch (phase) {
  case Idle:
    if (requested != reverse) {
      phase = Before;
      started = now;
    }
    break;
  case Before:
    if (now - started >= 300000) {
      reverse = requested;
      phase = After;
      started = now;
    }
    break;
  case After:
    if (now - started >= 300000) {
      phase = Idle;
      if (requested != reverse) {
        phase = Before;
        started = now;
      }
    }
    break;
  }
}
bool SteeringCalibrationMachine::start(uint64_t now) {
  if (phase >= MoveRight && phase <= ReleaseLeft)
    return false;
  phase = MoveRight;
  started = last_motion = now;
  primed = false;
  return true;
}
float SteeringCalibrationMachine::step(const SensorSnapshot &s, uint64_t now,
                                       SteeringCalibrationData &result) {
  if (phase == Idle || phase == Complete || phase == Failed)
    return 0;
  if (now < started || !angleFresh(s.angle, now) || !s.limits_valid) {
    phase = Failed;
    return 0;
  }
  const bool moving = phase == MoveRight || phase == MoveLeft;
  bool stalled = false;
  if (moving) {
    if (!primed || fabsf(s.angle.degrees - previous) > .5f) {
      previous = s.angle.degrees;
      last_motion = now;
      primed = true;
    }
    stalled = now >= last_motion && now - last_motion >= 1200000;
  }
  auto next = [&](Phase p) {
    phase = p;
    started = now;
    primed = false;
  };
  if (phase == MoveRight) {
    if (s.limit_right || stalled) {
      right = s.angle.degrees;
      next(ReleaseRight);
      return 0;
    }
    if (now - started >= 10000000) {
      phase = Failed;
      return 0;
    }
    return 65;
  }
  if (phase == ReleaseRight) {
    if ((!s.limit_right && now - started >= 50000) || now - started >= 250000) {
      next(MoveLeft);
      return 0;
    }
    return s.limit_left ? 0 : -30;
  }
  if (phase == MoveLeft) {
    if (s.limit_left || stalled) {
      left = s.angle.degrees;
      next(ReleaseLeft);
      return 0;
    }
    if (now - started >= 10000000) {
      phase = Failed;
      return 0;
    }
    return -65;
  }
  if ((!s.limit_left && now - started >= 50000) || now - started >= 250000) {
    phase = steeringCalibrationApply(result, left, right, 0, now) ? Complete
                                                                  : Failed;
    return 0;
  }
  return s.limit_right ? 0 : 30;
}
bool SteeringSettings::valid() const {
  const float values[]{
      kp, ki, kd, integral_limit, deadband_percent, min_active_percent};
  for (float v : values)
    if (!std::isfinite(v) || v < 0)
      return false;
  return kp <= 500 && ki <= 500 && kd <= 500 && integral_limit <= 2000 &&
         deadband_percent <= 100 && min_active_percent <= 100;
}
Controller::Controller() {
  speed_.init(defaults::speed_tunings, defaults::speed_config);
  steering_.setTunings(defaults::PID_KP, defaults::PID_KI, defaults::PID_KD);
  steering_.setOutputLimits(-100, 100);
  steering_.setIntegralLimits(-50, 50);
  steering_.setEnabled(true);
  // Geometric fallback is explicitly NOT a physical calibration.
  steeringCalibrationApply(calibration_, 200, 280, 0, 0);
  calibration_.hasCalibration = false;
}
bool Controller::configure(const SpeedPidTunings &t, const SpeedPidConfig &c,
                           const SteeringCalibrationData &sc,
                           const SteeringSettings &settings) {
  if (!SpeedController::valid(t, c) || !steeringCalibrationValid(sc) ||
      !settings.valid())
    return false;
  if (!speed_.init(t, c))
    return false;
  calibration_ = sc;
  steering_settings_ = settings;
  steering_.setTunings(settings.kp, settings.ki, settings.kd);
  steering_.setIntegralLimits(-settings.integral_limit,
                              settings.integral_limit);
  steering_.reset();
  return true;
}
ControlResult Controller::step(const Command &command, const RcInput &rc,
                               const SensorSnapshot &s, uint64_t now) {
  ControlResult out;
  out.timestamp_us = now;
  float dt = last_ && now > last_ ? float(now - last_) * 1e-6f : .03f;
  bool time_ok = !last_ || (now > last_ && now - last_ <= 120000);
  last_ = now;
  const bool fresh = command.valid && now >= command.timestamp_us &&
                     now - command.timestamp_us <= 120000;
  const bool estop = fresh && command.estop;
  const uint8_t pi_brake =
      fresh ? (estop ? 100 : std::min<int>(100, command.brake)) : 0;
  auto rc_decision = rc_drive_.step(rc, fresh, command.enabled, estop, pi_brake,
                                    speed_.state().config.maxSpeedMps, now, dt);
  auto rc_steering = rc_steering_.step(rc, now);
  out.rc = rc_decision;
  out.rc_steering = rc_steering;
  const bool lock = rc_decision.safety_lock;
  if (rc_decision.reset_speed) {
    speed_.reset();
    missing_ = 0;
    seen_ = transition_primed_ = false;
    last_target_ = 0;
  }
  if (!lock && !estop && !pi_brake) {
    if (fresh && command.enabled)
      out.source = Source::Jetson;
    else if (rc_decision.requested)
      out.source = Source::RC;
  }
  out.hazard = fresh && command.hazard;
  float requested = 0;
  int steer = 0;
  if (out.source == Source::Jetson)
    requested = clamp(command.speed_mps, 0, speed_.state().config.maxSpeedMps) *
                (command.reverse ? -1 : 1);
  else if (out.source == Source::RC)
    requested = rc_decision.signed_target_mps;
  if (out.source != previous_source_) {
    speed_.reset();
    missing_ = 0;
    seen_ = transition_primed_ = false;
    last_target_ = 0;
  }
  const float max_reverse = std::min(1.30f, speed_.state().config.maxSpeedMps);
  const bool reverse_clamped = requested < -max_reverse;
  requested = clamp(requested, -max_reverse, speed_.state().config.maxSpeedMps);
  const float target = fabsf(requested),
              measured = s.hall.valid ? fabsf(s.hall.speed_mps) : 0;
  if (last_target_ <= .05f && target > .05f && measured <= .05f) {
    speed_.reset();
    missing_ = 0;
    seen_ = transition_primed_ = false;
  }
  last_target_ = target;
  bool feedback = false;
  if (s.hall.driver_ready) {
    if (!transition_primed_) {
      last_transitions_ = s.hall.ok;
      transition_primed_ = true;
    }
    bool event = s.hall.ok > last_transitions_;
    last_transitions_ = s.hall.ok;
    if (target <= .05f) {
      missing_ = 0;
      feedback = true;
    } else if (event && s.hall.valid) {
      missing_ = 0;
      seen_ = true;
      feedback = true;
    } else {
      if (!missing_)
        missing_ = now;
      feedback = now >= missing_ &&
                 now - missing_ <= (seen_ ? 1000000ULL : 2500000ULL);
    }
  } else
    missing_ = now;
  const bool stale_transition =
      !s.hall.has_transition || s.hall.age_us > 500000;
  if (out.source != Source::None) {
    const float unwind = reverse_clamped && measured < target - .10f ? 2.5f : 1;
    if (!speed_.compute(target, measured, feedback,
                        s.hall.driver_ready && requested > .05f &&
                            stale_transition,
                        dt, out.speed, unwind))
      out.speed.failsafeActive = true;
    out.throttle_percent = out.speed.throttlePercent;
    out.brake_percent =
        out.speed.feedbackOk && !out.speed.failsafeActive
            ? static_cast<uint8_t>(clamp(out.speed.brakePercent + .5f, 0, 100))
            : 0;
  } else
    speed_.reset();
  // Legacy direction requests return forward when no active throttle is
  // requested.
  reverse_.update((out.source == Source::RC && rc_decision.reverse_requested) ||
                      (out.source != Source::None && requested < -.05f),
                  now);
  out.reverse = reverse_.reverse;
  out.switching = reverse_.phase != ReverseState::Idle;
  out.brake_percent =
      std::max<uint8_t>(out.brake_percent,
                        std::max<uint8_t>(pi_brake, rc_decision.brake_percent));
  out.inhibit = Inhibit::None;
  if (out.source == Source::None)
    out.inhibit = Inhibit::NoCommand;
  if (out.source != Source::None &&
      ((!feedback && !out.speed.stallAssistActive) || out.speed.failsafeActive))
    out.inhibit = Inhibit::Feedback;
  if (out.switching)
    out.inhibit = Inhibit::Reverse;
  if (out.brake_percent)
    out.inhibit = Inhibit::Brake;
  if (estop)
    out.inhibit = Inhibit::Estop;
  if (lock)
    out.inhibit = Inhibit::RcLock;
  if (!time_ok) {
    out.inhibit = Inhibit::Timing;
    speed_.reset();
    steering_.reset();
  }
  if (out.inhibit != Inhibit::None || rc_decision.reentry_hold)
    out.throttle_percent = 0;
  // Steering historically follows ANY fresh Jetson frame, independently of
  // drive enable.
  if (fresh)
    steer = abs(command.steer) <= 1 ? 0 : command.steer;
  else if (rc_steering.capturing_neutral)
    steer = 0;
  else if (rc_steering.fresh)
    steer = abs(rc_steering.command) <= 4 ? 0 : rc_steering.command;
  else
    steer = 0;
  out.target_angle =
      mapRcValueToAngle(clamp(steer, -100, 100), calibration_, 240, 40);
  out.steering_sensor_valid = angleFresh(s.angle, now) && s.limits_valid;
  if (!out.steering_sensor_valid) {
    steering_.reset();
  } else if (time_ok && !lock && !estop) {
    out.angle_error = computeAngleError(out.target_angle, s.angle.degrees);
    out.steering_percent = steering_.update(out.angle_error, dt);
    if (fabsf(out.steering_percent) < steering_settings_.deadband_percent)
      out.steering_percent = 0;
    if (out.steering_percent &&
        fabsf(out.steering_percent) < steering_settings_.min_active_percent)
      out.steering_percent = std::copysign(
          steering_settings_.min_active_percent, out.steering_percent);
    if (steer == 0 && fabsf(out.angle_error) <= .6f) {
      out.steering_percent = 0;
      steering_.reset();
    }
    if ((s.limit_left && out.steering_percent < 0) ||
        (s.limit_right && out.steering_percent > 0)) {
      out.steering_percent = 0;
      steering_.reset();
    }
  } else
    steering_.reset();
  previous_source_ = out.source;
  return out;
}
} // namespace salus
