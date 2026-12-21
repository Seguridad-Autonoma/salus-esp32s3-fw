#pragma once
#include "esp_err.h"
#include "salus_protocol.h"
#ifdef __cplusplus
extern "C" {
#endif
esp_err_t salus_runtime_start(void);
void salus_runtime_command(const salus_command_t *, bool valid,
                           uint64_t original_received_us);
#ifdef __cplusplus
}
#endif
