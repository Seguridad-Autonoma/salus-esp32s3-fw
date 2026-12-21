#include "salus_bus.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "salus_board.h"
static SemaphoreHandle_t mutex;
static StaticSemaphore_t mutex_storage;
static spi_device_handle_t relay;
esp_err_t salus_bus_init(void) {
  if (mutex)
    return ESP_OK;
  spi_bus_config_t c = {.mosi_io_num = SALUS_PIN_SPI_MOSI,
                        .miso_io_num = SALUS_PIN_SPI_MISO,
                        .sclk_io_num = SALUS_PIN_SPI_CLOCK,
                        .quadwp_io_num = -1,
                        .quadhd_io_num = -1,
                        .max_transfer_sz = 33};
  esp_err_t e = spi_bus_initialize(SPI2_HOST, &c, SPI_DMA_DISABLED);
  if (e != ESP_OK)
    return e;
  spi_device_interface_config_t d = {.clock_speed_hz = 4000000,
                                     .mode = 0,
                                     .spics_io_num = -1,
                                     .queue_size = 1};
  e = spi_bus_add_device(SPI2_HOST, &d, &relay);
  if (e != ESP_OK)
    return e;
  mutex = xSemaphoreCreateMutexStatic(&mutex_storage);
  return mutex ? ESP_OK : ESP_ERR_NO_MEM;
}
esp_err_t salus_bus_transfer(spi_device_handle_t d, spi_transaction_t *t) {
  if (!mutex)
    return ESP_ERR_INVALID_STATE;
  if (xSemaphoreTake(mutex, pdMS_TO_TICKS(5)) != pdTRUE)
    return ESP_ERR_TIMEOUT;
  esp_err_t e = spi_device_transmit(d, t);
  xSemaphoreGive(mutex);
  return e;
}
esp_err_t salus_bus_relays(uint8_t pattern) {
  if (!mutex)
    return ESP_ERR_INVALID_STATE;
  if (xSemaphoreTake(mutex, pdMS_TO_TICKS(5)) != pdTRUE)
    return ESP_ERR_TIMEOUT;
  spi_transaction_t t = {.length = 8, .tx_buffer = &pattern};
  esp_err_t e = spi_device_transmit(relay, &t);
  // Mutex remains held until after latch: no BMI088 bytes can be latched.
  if (e == ESP_OK) {
    gpio_set_level(SALUS_PIN_RELAY_LATCH, 1);
    gpio_set_level(SALUS_PIN_RELAY_LATCH, 0);
  }
  xSemaphoreGive(mutex);
  return e;
}
