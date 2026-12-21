#pragma once
#include "salus_controller.hpp"
namespace salus {
struct OutputMapping {
  int servo_a_pin = -1, servo_b_pin = -1, reverse_bit = -1, hazard_bit = -1;
  int brake_release_a = 15, brake_apply_a = 110, brake_release_b = 130,
      brake_apply_b = 25;
  uint8_t allowed_relay_mask = 0, relay_idle_pattern = 0;
  bool reverse_active_high = false, hazard_active_high = false;
  bool valid() const;
};
struct OutputPlan {
  uint8_t left_duty = 0, right_duty = 0, throttle_duty = 62, relays = 0;
  uint16_t servo_a_us = 500, servo_b_us = 500;
  bool enabled = false;
};
uint8_t throttleDuty(float percent);
uint16_t servoPulse(int angle);
OutputPlan planOutputs(const ControlResult &, const SensorSnapshot &,
                       const OutputMapping &, bool authorized);
// A single owner applies plans through this injectable boundary.
struct OutputSink {
  virtual ~OutputSink() = default;
  virtual bool inhibit() = 0;
  virtual bool bridge(uint8_t left, uint8_t right) = 0;
  virtual bool throttle(uint8_t duty) = 0;
  virtual bool servo(unsigned index, uint16_t pulse_us) = 0;
  virtual bool relay(uint8_t complete_pattern) = 0;
};
bool applyOutputs(const OutputPlan &, OutputSink &);
} // namespace salus
