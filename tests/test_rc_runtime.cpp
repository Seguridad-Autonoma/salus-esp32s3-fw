#include "driver/rmt_rx.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "salus_rc_runtime.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace salus;
static uint64_t clock_us = 1, next_frame = 600001;
static int creates = 0, enables = 0, disables = 0;
static bool armed = false, saw_valid = false, overflow_injected = false,
            enabled = false;
static callback_t callback = nullptr;
static void (*worker)(void *) = nullptr;
static rmt_symbol_word_t *target;
struct End {};
int64_t esp_timer_get_time() { return clock_us; }
int gpio_set_pull_mode(int pin, int mode) {
  assert(pin == 16 && mode == GPIO_PULLUP_ONLY);
  return 0;
}
QueueHandle_t xQueueCreateStatic(unsigned n, size_t size, unsigned char *bytes,
                                 StaticQueue_t *storage) {
  assert(n == 1);
  *storage = {bytes, size, false};
  return storage;
}
int xQueueSendFromISR(QueueHandle_t q, const void *data, BaseType_t *) {
  if (q->full)
    return 0;
  memcpy(q->bytes, data, q->size);
  q->full = true;
  return 1;
}
int xQueueReceive(QueueHandle_t q, void *out, TickType_t wait) {
  assert(wait == 10);
  saw_valid |= rcSnapshot().ppm.input.valid;
  if (clock_us > 3000000)
    throw End{};
  uint64_t until = clock_us + wait * 1000;
  if (armed) {
    while (next_frame < clock_us)
      next_frame += 20000;
    if (next_frame <= until) {
      clock_us = next_frame;
      next_frame += 20000;
      // No PPM from 1.0 to 1.6 s, then recover. Inject one overflow later.
      if (!(clock_us >= 1000000 && clock_us < 1600000)) {
        size_t count = 10;
        for (size_t i = 0; i < count; ++i) {
          target[i] = {};
          target[i].duration0 = 300;
          target[i].level0 = 0;
          target[i].level1 = 1;
          target[i].duration1 = i == 0 ? 3200 : i == 9 ? 0 : 1200;
        }
        if (clock_us > 2200000 && !overflow_injected) {
          count = 96;
          overflow_injected = true;
        }
        armed = false;
        rmt_rx_done_event_data_t event{target, count};
        callback((void *)1, &event, nullptr);
      }
    } else
      clock_us = until;
  } else
    clock_us = until;
  if (!q->full)
    return 0;
  memcpy(out, q->bytes, q->size);
  q->full = false;
  return 1;
}
void xQueueReset(QueueHandle_t q) { q->full = false; }
int xTaskCreate(void (*fn)(void *), const char *, unsigned stack, void *,
                int priority, TaskHandle_t *owner) {
  assert(stack == 4096 && priority == 4);
  worker = fn;
  *owner = (void *)1;
  return 1;
}
esp_err_t rmt_new_rx_channel(const rmt_rx_channel_config_t *c,
                             rmt_channel_handle_t *out) {
  assert(c->gpio_num == 16 && c->resolution_hz == 1000000 &&
         c->mem_block_symbols == 48);
  if (++creates == 1)
    return ESP_ERR_NO_MEM;
  *out = (void *)1;
  return 0;
}
esp_err_t rmt_rx_register_event_callbacks(rmt_channel_handle_t,
                                          const rmt_rx_event_callbacks_t *c,
                                          void *) {
  callback = c->on_recv_done;
  return 0;
}
esp_err_t rmt_enable(rmt_channel_handle_t) {
  enabled = true;
  ++enables;
  return 0;
}
esp_err_t rmt_disable(rmt_channel_handle_t) {
  enabled = false;
  armed = false;
  ++disables;
  return 0;
}
esp_err_t rmt_del_channel(rmt_channel_handle_t) { return 0; }
esp_err_t rmt_receive(rmt_channel_handle_t, void *buffer, size_t bytes,
                      const rmt_receive_config_t *c) {
  assert(enabled && !armed && bytes == 96 * sizeof(rmt_symbol_word_t));
  assert(c->signal_range_min_ns == 1000 && c->signal_range_max_ns == 3000000);
  target = (rmt_symbol_word_t *)buffer;
  armed = true;
  return 0;
}
int main() {
  assert(rcStart() == 0 && rcStart() == ESP_ERR_INVALID_STATE);
  try {
    worker(nullptr);
  } catch (const End &) {
  }
  auto state = rcSnapshot();
  assert(creates == 2 && enables >= 2 && disables >= 1 && saw_valid &&
         overflow_injected);
  assert(state.restarts >= 1 && state.receive_errors >= 2 &&
         state.ppm.decoded_frames > 10 && state.initialized);
  puts("RMT adapter: one GPIO16, bounded buffer, acquisition, loss/recovery, "
       "init retry and overflow passed");
}
