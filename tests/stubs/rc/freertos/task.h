#pragma once
#include "FreeRTOS.h"
using TaskHandle_t=void*;
int xTaskCreate(void(*)(void*),const char*,unsigned,void*,int,TaskHandle_t*);
