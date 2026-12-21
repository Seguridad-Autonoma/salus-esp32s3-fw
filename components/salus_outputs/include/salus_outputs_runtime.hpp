#pragma once
#include "esp_err.h"
#include "salus_outputs.hpp"
namespace salus {
esp_err_t outputsInit(const OutputMapping &, bool enable);
bool outputsApply(const OutputPlan &);
bool outputsPhysicallyEnabled();
} // namespace salus
