#include "salus_sensors_runtime.hpp"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "salus_board.h"
#include <initializer_list>
namespace salus {
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static SensorSnapshot published;
static HallDecoder hall;
static uint8_t mask() {
  return (!gpio_get_level((gpio_num_t)SALUS_PIN_HALL_A)) |
         ((!gpio_get_level((gpio_num_t)SALUS_PIN_HALL_B)) << 1) |
         ((!gpio_get_level((gpio_num_t)SALUS_PIN_HALL_C)) << 2);
}
static void hallEdge(void *) {
  const auto now = esp_timer_get_time();
  const auto m = mask();
  portENTER_CRITICAL_ISR(&mux);
  hall.edge(m, now);
  portEXIT_CRITICAL_ISR(&mux);
}
static void task(void *) {
  i2c_master_bus_handle_t bus = nullptr;
  i2c_master_dev_handle_t device = nullptr;
  i2c_master_bus_config_t bc{};
  bc.i2c_port = I2C_NUM_0;
  bc.sda_io_num = (gpio_num_t)SALUS_PIN_I2C_SDA;
  bc.scl_io_num = (gpio_num_t)SALUS_PIN_I2C_SCL;
  bc.clk_source = I2C_CLK_SRC_DEFAULT;
  bc.glitch_ignore_cnt = 7;
  bc.flags.enable_internal_pullup = true;
  esp_err_t setup = i2c_new_master_bus(&bc, &bus);
  if (setup == ESP_OK) {
    i2c_device_config_t dc{};
    dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dc.device_address = 0x36;
    dc.scl_speed_hz = 100000;
    setup = i2c_master_bus_add_device(bus, &dc, &device);
  }
  AngleSample angle;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    uint8_t reg = 0x0e, rx[2]{};
    const auto e = setup == ESP_OK
                       ? i2c_master_transmit_receive(device, &reg, 1, rx, 2, 5)
                       : setup;
    decodeAngle(angle, e == ESP_OK, rx[0], rx[1], esp_timer_get_time(), e);
    SensorSnapshot s;
    s.angle = angle;
    s.timestamp_us = esp_timer_get_time();
    s.limit_left = !gpio_get_level((gpio_num_t)SALUS_PIN_FC_LEFT);
    s.limit_right = !gpio_get_level((gpio_num_t)SALUS_PIN_FC_RIGHT);
    s.limits_valid = true;
    portENTER_CRITICAL(&mux);
    s.hall = hall.snapshot(s.timestamp_us);
    published = s;
    portEXIT_CRITICAL(&mux);
    xTaskDelayUntil(&wake, pdMS_TO_TICKS(30));
  }
}
esp_err_t sensorsStart() {
  gpio_config_t cfg{};
  cfg.pin_bit_mask = (1ULL << SALUS_PIN_HALL_A) | (1ULL << SALUS_PIN_HALL_B) |
                     (1ULL << SALUS_PIN_HALL_C) | (1ULL << SALUS_PIN_FC_LEFT) |
                     (1ULL << SALUS_PIN_FC_RIGHT);
  cfg.mode = GPIO_MODE_INPUT;
  cfg.pull_up_en = GPIO_PULLUP_ENABLE;
  auto e = gpio_config(&cfg);
  if (e != ESP_OK)
    return e;
  e = gpio_install_isr_service(0);
  if (e != ESP_OK && e != ESP_ERR_INVALID_STATE)
    return e;
  hall.start(mask());
  for (int pin : {SALUS_PIN_HALL_A, SALUS_PIN_HALL_B, SALUS_PIN_HALL_C}) {
    e = gpio_set_intr_type((gpio_num_t)pin, GPIO_INTR_ANYEDGE);
    if (e != ESP_OK)
      return e;
    e = gpio_isr_handler_add((gpio_num_t)pin, hallEdge, nullptr);
    if (e != ESP_OK)
      return e;
  }
  return xTaskCreate(task, "sensors", 3072, nullptr, 3, nullptr) == pdPASS
             ? ESP_OK
             : ESP_ERR_NO_MEM;
}
SensorSnapshot sensorsSnapshot() {
  portENTER_CRITICAL(&mux);
  auto s = published;
  portEXIT_CRITICAL(&mux);
  const uint64_t now = esp_timer_get_time();
  s.angle.valid = angleFresh(s.angle, now);
  if (now < s.timestamp_us || now - s.timestamp_us > 90000) {
    s.limits_valid = false;
    s.hall.valid = false;
  }
  return s;
}
} // namespace salus
