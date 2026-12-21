#pragma once
#include "esp_err.h"
#include "salus_config.hpp"
namespace salus {
esp_err_t loadConfig(ControlConfig &);
esp_err_t saveConfig(const ControlConfig &);
} // namespace salus
