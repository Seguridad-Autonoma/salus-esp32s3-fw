#pragma once
using gpio_num_t=int;
constexpr int GPIO_PULLUP_ONLY=1;
int gpio_set_pull_mode(int,int);
