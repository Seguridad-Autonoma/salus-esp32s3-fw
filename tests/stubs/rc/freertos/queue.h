#pragma once
#include "FreeRTOS.h"
#include <cstddef>
struct StaticQueue_t {unsigned char* bytes;size_t size;bool full;};
using QueueHandle_t=StaticQueue_t*;
QueueHandle_t xQueueCreateStatic(unsigned,size_t,unsigned char*,StaticQueue_t*);
int xQueueSendFromISR(QueueHandle_t,const void*,BaseType_t*);
int xQueueReceive(QueueHandle_t,void*,TickType_t);
void xQueueReset(QueueHandle_t);
