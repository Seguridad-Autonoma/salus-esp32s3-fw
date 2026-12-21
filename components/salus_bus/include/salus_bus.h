#pragma once
#include "driver/spi_master.h"
#ifdef __cplusplus
extern "C" {
#endif
esp_err_t salus_bus_init(void);
esp_err_t salus_bus_transfer(spi_device_handle_t device,
                             spi_transaction_t *transaction);
esp_err_t salus_bus_relays(uint8_t complete_pattern);
#ifdef __cplusplus
}
#endif
