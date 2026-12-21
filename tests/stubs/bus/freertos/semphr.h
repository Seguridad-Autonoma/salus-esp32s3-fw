#pragma once
typedef struct {int held;} StaticSemaphore_t;
typedef StaticSemaphore_t* SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t*);
int xSemaphoreTake(SemaphoreHandle_t,int);
void xSemaphoreGive(SemaphoreHandle_t);
