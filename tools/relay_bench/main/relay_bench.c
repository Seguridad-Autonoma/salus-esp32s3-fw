#include "salus_board.h"
#include "salus_bus.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/usb_serial_jtag.h"
#include "sdkconfig.h"

#if !CONFIG_USJ_ENABLE_USB_SERIAL_JTAG
#error "Bench firmware must keep native USB Serial/JTAG enabled"
#endif

/* Deliberately separate test image: never linked into the normal firmware.
 * J9.3 -> U6.15 (collector 2) -> U6.2 -> U5.QB, bit 1.
 * Other shift-register inputs stay zero; actuator PWM is never initialized.
 * Starts once per boot. Restore the normal firmware after observing the test.
 */
volatile unsigned salus_relay_bench_phase;
volatile esp_err_t salus_relay_bench_error;

void app_main(void)
{
    esp_err_t err = salus_board_init();
    usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    if (err == ESP_OK) err = usb_serial_jtag_driver_install(&usb);
    if (err == ESP_OK) err = salus_bus_init();
    if (err == ESP_OK) err = salus_bus_relays(0);
    salus_relay_bench_error = err;
    if (err != ESP_OK) return; /* OE remains disabled. */
    salus_relay_bench_phase = 1;
    vTaskDelay(pdMS_TO_TICKS(15000));
    for (unsigned i = 0; i < 2; ++i) {
        err = salus_bus_relays(1u << 1);
        if (err != ESP_OK) break;
        salus_relay_bench_phase = 2 + i * 2;
        gpio_set_level(SALUS_PIN_RELAY_OE, 0);
        vTaskDelay(pdMS_TO_TICKS(2000));
        gpio_set_level(SALUS_PIN_RELAY_OE, 1);
        err = salus_bus_relays(0);
        if (err != ESP_OK) break;
        salus_relay_bench_phase = 3 + i * 2;
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    gpio_set_level(SALUS_PIN_RELAY_OE, 1);
    salus_relay_bench_error = err;
    salus_relay_bench_phase = 6;
}
