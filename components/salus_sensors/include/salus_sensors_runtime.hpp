#pragma once
#include "esp_err.h"
#include "salus_sensors.hpp"
namespace salus {
esp_err_t sensorsStart();
SensorSnapshot sensorsSnapshot();
} // namespace salus
