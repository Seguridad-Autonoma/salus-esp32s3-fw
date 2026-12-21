#include "salus_outputs_runtime.hpp"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "salus_board.h"
#include "salus_bus.h"
#include "sdkconfig.h"
namespace salus {
static bool active = false, ready = false;
class HardwareSink final : public OutputSink {
  bool pwm(unsigned ch, uint32_t duty) {
    return ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch, duty) ==
               ESP_OK &&
           ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)ch) == ESP_OK;
  }

public:
  bool inhibit() override {
    gpio_set_level((gpio_num_t)SALUS_PIN_HBRIDGE_EN, 0);
    gpio_set_level((gpio_num_t)SALUS_PIN_RELAY_OE, 1);
    if (!ready)
      return true;
    bool ok = true;
    for (unsigned i = 0; i < 5; ++i)
      if (ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0) != ESP_OK)
        ok = false;
    // No pulse is a bench inhibition, distinct from operating stop duty 62.
    active = false;
    return ok;
  }
  bool bridge(uint8_t l, uint8_t r) override {
    if (!active)
      return false;
    if (l && r)
      return false;
    if (!pwm(0, 0) || !pwm(1, 0))
      return false;
    if (!pwm(0, l) || !pwm(1, r))
      return false;
    return gpio_set_level((gpio_num_t)SALUS_PIN_HBRIDGE_EN, (l || r) ? 1 : 0) ==
           ESP_OK;
  }
  bool throttle(uint8_t duty) override { return active && pwm(2, duty); }
  bool servo(unsigned i, uint16_t us) override {
    return active && i < 2 && pwm(3 + i, (uint32_t(us) * 16383) / 20000);
  }
  bool relay(uint8_t bits) override {
    if (!active)
      return false;
    if (salus_bus_relays(bits) != ESP_OK)
      return false;
    return gpio_set_level((gpio_num_t)SALUS_PIN_RELAY_OE, 0) == ESP_OK;
  }
};
static HardwareSink sink;
esp_err_t outputsInit(const OutputMapping &m, bool enable) {
  sink.inhibit();
  if (!enable)
    return ESP_OK;
#ifndef CONFIG_SALUS_OUTPUTS_ENABLE
  (void)m;
  return ESP_ERR_NOT_SUPPORTED;
#else
  if (!m.valid())
    return ESP_ERR_INVALID_ARG;
  ledc_timer_config_t t{};
  t.speed_mode = LEDC_LOW_SPEED_MODE;
  t.timer_num = LEDC_TIMER_0;
  t.duty_resolution = LEDC_TIMER_8_BIT;
  t.freq_hz = 20000;
  t.clk_cfg = LEDC_AUTO_CLK;
  auto e = ledc_timer_config(&t);
  if (e != ESP_OK)
    return e;
  t.timer_num = LEDC_TIMER_1;
  t.duty_resolution = LEDC_TIMER_14_BIT;
  t.freq_hz = 50;
  e = ledc_timer_config(&t);
  if (e != ESP_OK)
    return e;
  ready = true;
  const int pins[]{SALUS_PIN_L_PWM, SALUS_PIN_R_PWM, SALUS_PIN_THROTTLE,
                   m.servo_a_pin, m.servo_b_pin};
  for (unsigned i = 0; i < 5; ++i) {
    ledc_channel_config_t c{};
    c.gpio_num = pins[i];
    c.speed_mode = LEDC_LOW_SPEED_MODE;
    c.channel = (ledc_channel_t)i;
    c.timer_sel = i < 3 ? LEDC_TIMER_0 : LEDC_TIMER_1;
    c.duty =
        i == 2 ? 62
               : 0; // Calibrated operating stop, never throttle zero on enable.
    e = ledc_channel_config(&c);
    if (e != ESP_OK) {
      sink.inhibit();
      return e;
    }
  }
  active = true;
  return ESP_OK;
#endif
}
bool outputsApply(const OutputPlan &p) { return applyOutputs(p, sink); }
bool outputsPhysicallyEnabled() { return active; }
} // namespace salus
