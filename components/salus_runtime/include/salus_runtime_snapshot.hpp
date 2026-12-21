#pragma once
#include "salus_controller.hpp"
#include "salus_outputs.hpp"
#include "salus_rc_runtime.hpp"
namespace salus {
struct RuntimeSnapshot {
  SensorSnapshot sensors{};
  RcRuntimeSnapshot rc{};
  int rc_start_error = 0;
  ControlResult requested{};
  OutputPlan planned{};
  bool outputs_enabled = false, applied = false;
  int config_error = 0, sensor_error = 0, output_error = 0;
  uint32_t cycles = 0, overruns = 0;
  uint64_t cycle_us = 0;
};
RuntimeSnapshot runtimeSnapshot();
} // namespace salus
