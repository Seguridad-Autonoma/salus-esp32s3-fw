#include "salus_rc_runtime.hpp"
#include "driver/gpio.h"
#include "driver/rmt_rx.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "salus_board.h"
#include <algorithm>
namespace salus {
namespace {
static constexpr size_t capacity = 96;
struct Event {
  size_t count;
  uint64_t stamp;
  bool overflow;
};
StaticQueue_t queue_storage;
uint8_t queue_bytes[sizeof(Event)];
QueueHandle_t events;
rmt_symbol_word_t buffer[capacity];
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
RcRuntimeSnapshot published;
TaskHandle_t owner = nullptr;
bool done(rmt_channel_handle_t, const rmt_rx_done_event_data_t *data, void *) {
  Event e{data->num_symbols, (uint64_t)esp_timer_get_time(),
          data->num_symbols >= capacity};
  BaseType_t wake = pdFALSE;
  if (xQueueSendFromISR(events, &e, &wake) != pdTRUE) {
    portENTER_CRITICAL_ISR(&mux);
    ++published.queue_overflows;
    portEXIT_CRITICAL_ISR(&mux);
  }
  return wake == pdTRUE;
}
void task(void *) {
  rmt_channel_handle_t channel = nullptr;
  bool enabled = false, armed = false;
  PpmDecoder decoder;
  RcRuntimeSnapshot state;
  uint64_t retry = 0, last_restart = 0;
  for (;;) {
    uint64_t now = esp_timer_get_time();
    if (!channel && now >= retry) {
      xQueueReset(events);
      rmt_rx_channel_config_t cfg{};
      cfg.gpio_num = (gpio_num_t)SALUS_PIN_RC_PPM;
      cfg.clk_src = RMT_CLK_SRC_DEFAULT;
      cfg.resolution_hz = 1000000;
      cfg.mem_block_symbols = 48;
      auto e = rmt_new_rx_channel(&cfg, &channel);
      if (e == ESP_OK) {
        rmt_rx_event_callbacks_t cb{};
        cb.on_recv_done = done;
        e = rmt_rx_register_event_callbacks(channel, &cb, nullptr);
      }
      if (e == ESP_OK) {
        e = rmt_enable(channel);
        enabled = e == ESP_OK;
      }
      if (e == ESP_OK)
        e = gpio_set_pull_mode((gpio_num_t)SALUS_PIN_RC_PPM, GPIO_PULLUP_ONLY);
      if (e != ESP_OK) {
        if (channel) {
          if (enabled)
            rmt_disable(channel);
          rmt_del_channel(channel);
        }
        channel = nullptr;
        enabled = false;
        state.last_error = e;
        ++state.receive_errors;
        retry = now + 500000;
        decoder.resetTrust(true);
      }
    }
    Event event;
    if (xQueueReceive(events, &event, pdMS_TO_TICKS(10)) == pdTRUE) {
      armed = false;
      if (event.overflow || event.count > capacity) {
        decoder.resetTrust();
        ++state.receive_errors;
        state.last_error = ESP_ERR_INVALID_SIZE;
      } else {
        PpmSymbol symbols[capacity];
        for (size_t i = 0; i < event.count; ++i)
          symbols[i] = {(uint16_t)buffer[i].duration0,
                        (uint16_t)buffer[i].duration1,
                        (uint8_t)buffer[i].level0, (uint8_t)buffer[i].level1};
        decoder.consume(symbols, event.count, event.stamp);
      }
    }
    now = esp_timer_get_time(); // RX callback may have completed after loop
                                // entry.
    auto rc = decoder.snapshot(now);
    bool stalled = rc.last_frame_us && now >= rc.last_frame_us &&
                   now - rc.last_frame_us >= 200000;
    if (channel && stalled && (!last_restart || now - last_restart >= 500000)) {
      ++state.restarts;
      last_restart = now;
      state.last_restart_us = now;
      auto e = rmt_disable(channel);
      if (e == ESP_OK) {
        enabled = false;
        e = rmt_enable(channel);
        enabled = e == ESP_OK;
      }
      decoder.resetTrust(true);
      armed = false;
      xQueueReset(events);
      if (e != ESP_OK) {
        state.last_error = e;
        ++state.restart_errors;
        if (enabled)
          rmt_disable(channel);
        rmt_del_channel(channel);
        channel = nullptr;
        enabled = false;
        retry = now + 500000;
      }
    }
    if (channel && !armed && now >= retry) {
      rmt_receive_config_t cfg{};
      cfg.signal_range_min_ns = 1000;
      cfg.signal_range_max_ns = 3000000;
      auto e = rmt_receive(channel, buffer, sizeof(buffer), &cfg);
      if (e == ESP_OK) {
        armed = true;
        state.last_error = ESP_OK;
      } else {
        state.last_error = e;
        ++state.receive_errors;
        decoder.resetTrust(true);
        if (enabled)
          rmt_disable(channel);
        rmt_del_channel(channel);
        channel = nullptr;
        enabled = false;
        retry = now + 500000;
      }
    }
    state.ppm = decoder.snapshot(now);
    state.initialized = channel && enabled;
    state.receiving = armed;
    ++state.cycles;
    portENTER_CRITICAL(&mux);
    state.queue_overflows = published.queue_overflows;
    published = state;
    portEXIT_CRITICAL(&mux);
  }
}
} // namespace
esp_err_t rcStart() {
  if (owner)
    return ESP_ERR_INVALID_STATE;
  events = xQueueCreateStatic(1, sizeof(Event), queue_bytes, &queue_storage);
  if (!events)
    return ESP_ERR_NO_MEM;
  return xTaskCreate(task, "rc-ppm", 4096, nullptr, 4, &owner) == pdPASS
             ? ESP_OK
             : ESP_ERR_NO_MEM;
}
RcRuntimeSnapshot rcSnapshot() {
  portENTER_CRITICAL(&mux);
  auto s = published;
  portEXIT_CRITICAL(&mux);
  uint64_t now = esp_timer_get_time();
  if (!s.initialized || now < s.ppm.input.timestamp_us ||
      now - s.ppm.input.timestamp_us > 75000) {
    s.ppm.input.valid = false;
    s.ppm.input.steer = s.ppm.input.throttle = s.ppm.input.reverse_switch =
        s.ppm.input.safety_switch = 0;
  }
  return s;
}
} // namespace salus
