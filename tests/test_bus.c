#include "salus_bus.h"
#include "salus_board.h"
#include "freertos/semphr.h"
#include <assert.h>
#include <stdio.h>
static int held,shifted=-1,latched=-1,fail;
static spi_device_handle_t relay_handle=(void*)1;
SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t* m){return m;}
int xSemaphoreTake(SemaphoreHandle_t m,int timeout){(void)timeout;if(m->held)return 0;m->held=1;held=1;return 1;}
void xSemaphoreGive(SemaphoreHandle_t m){assert(m->held);m->held=0;held=0;}
esp_err_t spi_bus_initialize(int host,const spi_bus_config_t*c,int dma){assert(host==2&&dma==0&&c->max_transfer_sz>=33);return 0;}
esp_err_t spi_bus_add_device(int host,const spi_device_interface_config_t*c,spi_device_handle_t*out){assert(host==2&&c->spics_io_num==-1);*out=relay_handle;return 0;}
esp_err_t spi_device_transmit(spi_device_handle_t d,spi_transaction_t*t){
 assert(held);
 if(d==relay_handle){assert(t->length==8);shifted=*(const unsigned char*)t->tx_buffer;
  // A simulated IMU task attempts transmission during the full relay write.
  spi_transaction_t imu={0};assert(salus_bus_transfer((void*)2,&imu)==ESP_ERR_TIMEOUT);
  if(fail)return 99;
 }else shifted=0x5a; // Normal IMU traffic shifts HC595 but must NOT latch.
 return 0;
}
int gpio_set_level(int pin,int value){assert(pin==SALUS_PIN_RELAY_LATCH&&held);if(value)latched=shifted;return 0;}
int main(void){
 spi_transaction_t t={0};assert(salus_bus_transfer((void*)2,&t)==ESP_ERR_INVALID_STATE);
 assert(salus_bus_init()==0);assert(salus_bus_relays(0xa3)==0&&latched==0xa3&&!held);
 assert(salus_bus_transfer((void*)2,&t)==0&&latched==0xa3&&shifted==0x5a);
 assert(salus_bus_relays(0x10)==0&&latched==0x10);fail=1;
 assert(salus_bus_relays(0xff)==99&&latched==0x10&&!held);
 puts("shared SPI: full pattern + atomic latch and failed-transfer preservation passed");
}
