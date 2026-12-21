#pragma once
#include "salus_controller.hpp"
#include "salus_steering.hpp"
#include <cstddef>
namespace salus {
struct ControlConfig {
  SpeedPidTunings tunings{};
  SpeedPidConfig speed{};
  SteeringCalibrationData steering{};
  SteeringSettings steering_settings{};
};
ControlConfig defaultConfig();
bool validConfig(const ControlConfig &);
// Bounded, versioned record; all reads validate before publishing
// configuration.
constexpr size_t configRecordSize = sizeof(ControlConfig) + 16;
bool encodeConfig(const ControlConfig &, unsigned char *out, size_t size);
bool decodeConfig(const unsigned char *bytes, size_t size, ControlConfig &out);
} // namespace salus
