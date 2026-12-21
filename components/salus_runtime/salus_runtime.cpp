#include "salus_runtime.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "salus_config_nvs.hpp"
#include "salus_outputs_runtime.hpp"
#include "salus_runtime_snapshot.hpp"
#include "salus_sensors_runtime.hpp"
namespace {
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
salus::Command incoming;
salus::RuntimeSnapshot published;
void task(void *) {
  salus::ControlConfig config;
  const auto config_error = salus::loadConfig(config);
  salus::Controller controller;
  controller.configure(config.tunings, config.speed, config.steering,
                       config.steering_settings);
  const salus::OutputMapping
      mapping{}; // Deliberately unassigned pending physical wiring.
  const auto output_error = salus::outputsInit(mapping, false);
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    const uint64_t start = esp_timer_get_time();
    salus::Command c;
    salus::RuntimeSnapshot s;
    portENTER_CRITICAL(&mux);
    c = incoming;
    s = published;
    portEXIT_CRITICAL(&mux);
    s.sensors = salus::sensorsSnapshot();
    s.rc = salus::rcSnapshot();
    s.requested = controller.step(c, s.rc.ppm.input, s.sensors, start);
    s.planned = salus::planOutputs(s.requested, s.sensors, mapping, false);
    bool io_ok = salus::outputsApply(s.planned);
    s.outputs_enabled = salus::outputsPhysicallyEnabled();
    s.applied = s.outputs_enabled && io_ok;
    s.config_error = config_error;
    s.output_error = io_ok ? output_error : ESP_FAIL;
    ++s.cycles;
    s.cycle_us = esp_timer_get_time() - start;
    if (s.cycle_us > 30000)
      ++s.overruns;
    portENTER_CRITICAL(&mux);
    published = s;
    portEXIT_CRITICAL(&mux);
    xTaskDelayUntil(&wake, pdMS_TO_TICKS(30));
  }
}
} // namespace
extern "C" esp_err_t salus_runtime_start(void) {
  const auto e = salus::sensorsStart();
  published.sensor_error = e;
  published.rc_start_error = salus::rcStart();
  return xTaskCreate(task, "control-shadow", 6144, nullptr, 4, nullptr) ==
                 pdPASS
             ? ESP_OK
             : ESP_ERR_NO_MEM;
}
extern "C" void salus_runtime_command(const salus_command_t *c, bool valid,
                                      uint64_t stamp) {
  salus::Command next{};
  if (valid && c) {
    next.valid = true;
    next.timestamp_us = stamp;
    next.enabled = c->flags & 2;
    next.estop = c->flags & 1;
    next.reverse = c->flags & 4;
    next.hazard = c->flags & 8;
    next.steer = c->steer_pct;
    next.speed_mps = c->speed_centi_mps * .01f;
    next.brake = c->brake_pct;
  }
  portENTER_CRITICAL(&mux);
  incoming = next;
  portEXIT_CRITICAL(&mux);
}
namespace salus {
RuntimeSnapshot runtimeSnapshot() {
  portENTER_CRITICAL(&mux);
  auto s = published;
  portEXIT_CRITICAL(&mux);
  return s;
}
} // namespace salus
