#pragma once
#include "salus_defaults.hpp"
#include "salus_rc.hpp"
#include "salus_sensors.hpp"
#include "salus_steering.hpp"
namespace salus {
struct Command {
  bool valid = false, enabled = false, estop = false, reverse = false,
       hazard = false;
  int steer = 0;
  float speed_mps = 0;
  uint8_t brake = 0;
  uint64_t timestamp_us = 0;
};
enum class Source : uint8_t { None, Jetson, RC };
enum class Inhibit : uint8_t {
  None,
  NoCommand,
  Estop,
  RcLock,
  Sensor,
  Feedback,
  Reverse,
  Brake,
  Timing
};
struct ControlResult {
  Source source = Source::None;
  Inhibit inhibit = Inhibit::NoCommand;
  float steering_percent = 0, target_angle = 0, angle_error = 0,
        throttle_percent = 0;
  uint8_t brake_percent = 0;
  bool reverse = false, switching = false, hazard = false;
  bool steering_sensor_valid = false;
  SpeedPidControlOutput speed{};
  RcDriveDecision rc{};
  RcSteeringDecision rc_steering{};
  uint64_t timestamp_us = 0;
};
struct ReverseState {
  enum Phase : uint8_t { Idle, Before, After };
  Phase phase = Idle;
  bool reverse = false;
  uint64_t started = 0;
  void update(bool requested, uint64_t now);
};
struct SteeringCalibrationMachine {
  enum Phase : uint8_t {
    Idle,
    MoveRight,
    ReleaseRight,
    MoveLeft,
    ReleaseLeft,
    Complete,
    Failed
  };
  Phase phase = Idle;
  uint64_t started = 0, last_motion = 0;
  float previous = 0, left = 0, right = 0;
  bool primed = false;
  bool start(uint64_t now);
  void cancel() { phase = Failed; }
  float step(const SensorSnapshot &, uint64_t now,
             SteeringCalibrationData &result);
};
struct SteeringSettings {
  float kp = 6, ki = 6, kd = 0, integral_limit = 50, deadband_percent = .25f,
        min_active_percent = 0;
  bool valid() const;
};
class Controller {
  SpeedController speed_;
  PidController steering_;
  SteeringCalibrationData calibration_{};
  SteeringSettings steering_settings_{};
  Source previous_source_ = Source::None;
  ReverseState reverse_{};
  uint64_t last_ = 0, missing_ = 0;
  bool seen_ = false, transition_primed_ = false;
  uint32_t last_transitions_ = 0;
  float last_target_ = 0;
  RcDrivePolicy rc_drive_;
  RcSteeringPolicy rc_steering_;

public:
  Controller();
  bool configure(const SpeedPidTunings &, const SpeedPidConfig &,
                 const SteeringCalibrationData &,
                 const SteeringSettings &settings = {});
  ControlResult step(const Command &, const RcInput &, const SensorSnapshot &,
                     uint64_t now);
};
} // namespace salus
