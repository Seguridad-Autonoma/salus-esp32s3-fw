# Prueba aislada de J9.3

Imagen de banco independiente del firmware normal. Solo para un módulo de relé
conectado a J9.3 (IN), +5 V y GND, con los contactos sin carga y las demás
salidas desconectadas. No prueba todos los canales ni confirma la polaridad de
un módulo externo. No conectar una bobina directamente: COM del ULN2003 está NC.

Según el mapa de pads de la PCB: J9.3 → U6.15 → entrada U6.2 → U5.QB,
bit 1 (`0x02`). El ULN2003 lleva esa señal a masa cuando se activa el bit.

Al arrancar inicializa las salidas en inhibición y carga cero en el HC595.
Espera 15 segundos y realiza dos pulsos de 2 segundos separados por 2 segundos.
Al terminar deja OE alto. Un reinicio repite la secuencia; **restaurar siempre
la aplicación normal al terminar**. No inicia IMU, control, RC ni PWM.

Compilar desde la raíz del repositorio, con ESP-IDF 6.0.2 activo:

```bash
"$IDF_PYTHON_ENV_PATH/bin/python" "$IDF_PATH/tools/idf.py" \
  -C tools/relay_bench -B "$PWD/build/relay-bench-j9-3" \
  -D SDKCONFIG="$PWD/build/relay-bench-j9-3/sdkconfig" build
```

La escritura de banco debe cambiar únicamente la aplicación en `0x10000`,
conservar una copia de la aplicación instalada y restaurarla al terminar.
No borrar NVS ni escribir la tabla de particiones como parte de esta prueba.
Las variables `salus_relay_bench_phase` (6 = terminado) y
`salus_relay_bench_error` permiten inspección mediante JTAG; no sustituyen
la observación eléctrica o del módulo.

El componente `esp_driver_usb_serial_jtag` es una dependencia explícita y su
driver se instala al arrancar. No quitarlo: con compilación mínima, el símbolo
`CONFIG_USJ_ENABLE_USB_SERIAL_JTAG` no existe si el componente queda fuera,
aunque aparezca en `sdkconfig.defaults`. ESP-IDF deshabilita entonces el PHY y
reloj USB al iniciar la aplicación. Una comprobación `#error` impide compilar
esta prueba o el firmware normal con USB Serial/JTAG deshabilitado.

Si se entró manualmente al cargador y el reinicio RTS deja la placa en download,
usar `esptool --after watchdog-reset` para arrancar la aplicación. Se comprobó
en este banco; no requiere cambiar eFuses.
