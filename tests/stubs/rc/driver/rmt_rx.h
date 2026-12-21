#pragma once
#include "esp_err.h"
#include "gpio.h"
#include <cstddef>
#include <cstdint>
constexpr int RMT_CLK_SRC_DEFAULT=1;
using rmt_channel_handle_t=void*;
struct rmt_symbol_word_t{uint32_t duration0:15;uint32_t level0:1;uint32_t duration1:15;uint32_t level1:1;};
struct rmt_rx_done_event_data_t{rmt_symbol_word_t* received_symbols;size_t num_symbols;};
using callback_t=bool(*)(rmt_channel_handle_t,const rmt_rx_done_event_data_t*,void*);
struct rmt_rx_channel_config_t{gpio_num_t gpio_num;int clk_src;uint32_t resolution_hz;size_t mem_block_symbols;};
struct rmt_rx_event_callbacks_t{callback_t on_recv_done;};
struct rmt_receive_config_t{uint32_t signal_range_min_ns,signal_range_max_ns;};
esp_err_t rmt_new_rx_channel(const rmt_rx_channel_config_t*,rmt_channel_handle_t*);
esp_err_t rmt_rx_register_event_callbacks(rmt_channel_handle_t,const rmt_rx_event_callbacks_t*,void*);
esp_err_t rmt_enable(rmt_channel_handle_t);
esp_err_t rmt_disable(rmt_channel_handle_t);
esp_err_t rmt_del_channel(rmt_channel_handle_t);
esp_err_t rmt_receive(rmt_channel_handle_t,void*,size_t,const rmt_receive_config_t*);
