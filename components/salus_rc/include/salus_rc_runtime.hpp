#pragma once
#include "esp_err.h"
#include "salus_rc.hpp"
namespace salus {
struct RcRuntimeSnapshot {
  RcSnapshot ppm{};
  bool initialized = false, receiving = false;
  int last_error = 0;
  uint32_t receive_errors = 0, restarts = 0, restart_errors = 0,
           queue_overflows = 0;
  uint64_t last_restart_us = 0;
  uint32_t cycles = 0;
};
esp_err_t rcStart();
RcRuntimeSnapshot rcSnapshot();
} // namespace salus
