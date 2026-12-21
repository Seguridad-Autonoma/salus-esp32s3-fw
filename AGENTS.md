# AGENTS — firmware SALUS ESP32-S3

Aplicar también la guía global de `../AGENTS.md`.

## USB obligatorio en todas las imágenes

USB Serial/JTAG es el enlace para comunicación, programación y depuración de
esta placa. Debe permanecer disponible durante la ejecución de **toda imagen**,
incluidas las pruebas mínimas, temporales y de banco. No introducir Wi-Fi ni OTA
como alternativa para recuperar una imagen que deshabilite USB.

- Incluir explícitamente `esp_driver_usb_serial_jtag` en las dependencias CMake
  del componente que lo utiliza e inicializar el driver. Con `MINIMAL_BUILD`,
  escribir `CONFIG_USJ_ENABLE_USB_SERIAL_JTAG=y` en `sdkconfig.defaults` **no
  alcanza** si el componente queda fuera del proyecto.
- Verificar en el sdkconfig **generado para esa imagen** que
  `CONFIG_USJ_ENABLE_USB_SERIAL_JTAG=y`. Mantener un guard de compilación
  `#if !CONFIG_USJ_ENABLE_USB_SERIAL_JTAG` / `#error` en cada aplicación.
- No reutilizar GPIO19/20, apagar el PHY/reloj USB ni introducir modos de sueño
  que interrumpan el enlace sin resolver y verificar su recuperación.
- Después de flashear, comprobar USB con la aplicación ejecutándose y después
  de terminar la prueba. La enumeración en modo download no demuestra que el
  USB funcione en la aplicación. Verificar también que pueda volver al cargador
  y programarse sin botones.
- Antes de cargar una prueba temporal, conservar el binario de la aplicación
  instalada y prever su restauración. Al finalizar, restaurar el firmware
  normal, comprobar su protocolo y registrar cuál quedó instalado. No dar por
  completada la restauración solo porque esptool verificó la escritura.
- Si el reinicio RTS deja la placa en download después de una entrada manual,
  se comprobó `esptool --after watchdog-reset` para volver a la aplicación.
  No cambiar eFuses ni borrar NVS para resolver este caso.
- Usar un solo consumidor del puerto serie; el protocolo normal es binario.
  Conservar calibraciones y configuración al programar.

## Antecedente y evidencia

El 2026-11-06 una imagen mínima de relés omitió la dependencia USB. ESP-IDF
6.0.2 desactivó los pads y el reloj USB al arrancar, aunque el relé funcionaba;
reiniciar repetía el problema y fue necesario entrar manualmente a download.
Se corrigió la dependencia, se verificó USB durante y después de la prueba y
se restauró el firmware normal automáticamente.

Ver [evidencia del banco](docs/migration/BANCO_2026-11-06.md) y
[prueba aislada de relé](tools/relay_bench/README.md).
