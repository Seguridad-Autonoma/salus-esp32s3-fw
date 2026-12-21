# Evidencia de planificación — 2026-10-15

Inspección local de solo lectura de las fuentes, seguida de edición documental.
No se contactó Jetson, no se construyó ni flasheó firmware, no hubo mediciones,
launches reales, pruebas de actuadores ni nueva revisión ERC/DRC/EMC/SPICE.
Se reutilizó la revisión de hardware indicada por el operador; esta tarea es
planificación de firmware, no aprobación de diseño o fabricación.

## Rutas para reproducir la inspección

- Hardware: `/home/leosole/Desktop/KiCAD/PCB_SALUS_v3`.
- Clásico: `/home/leosole/Desktop/SALUS/ESP32_SALUS`.
- Destino: `/home/leosole/Desktop/SALUS/salus-esp32s3-fw`.
- Jetson (fuentes locales): `/home/leosole/Desktop/SALUS/salus_robot`.

En cada repositorio consultar `git status --short`, `git branch --show-current`
y `git rev-parse HEAD`. Las revisiones iniciales completas y hashes de archivos
relevantes están en `sources.json`; regenerarlos explícitamente en otra ronda,
no interpretar este manifiesto como seguimiento automático del árbol.

## Hallazgos trazables

| Observación | Fuente |
| --- | --- |
| Esqueleto reinicia periódicamente | `salus-esp32s3-fw/main/hello_world_main.c` |
| Defaults de memoria, sin decisión USB reproducible | `sdkconfig.defaults`; contraste con `sdkconfig` local (consola secundaria USB) |
| Calibración throttle/frenos y tareas | `ESP32_SALUS/src/main.cpp` |
| Stop conserva mínimo PWM | `ESP32_SALUS/src/quad_functions.cpp`, `quadThrottleStop` |
| Arbitraje no trivial, rearme RC y tiempos | `quad_functions.cpp`, `pid.cpp`, `fs_ia6.cpp` |
| CRC y tramas actuales | `pi_comms.cpp`; Python `rpy_esp32_comms/protocol.py` |
| UART/control real ya existe | `salus_control/launch/control_real_uart.launch.py`, `transport.py` |
| Resolver prioriza CP2102 | `salus_control/salus_control/serial_port_resolver.py` |
| Solo gyro Z de IMU fusionado localmente | `salus_localization/config/localization_local_real.yaml`, máscara `imu0_config` |
| GNSS direct_usb pendiente | `salus_hardware/salus_hardware/pixhawk_rtk_adapter.py`, error explícito |
| D9 DNP, alimentación externa, sin VBUS sense | PCB `DECISIONES_Y_PENDIENTES.md` |
| Pinout nuevo y bus compartido | PCB nativa U8, símbolo embebido y `REVISION_COMPLETA.md` |

Confianza alta para existencia de código, valores literales y consistencia de
pads/redes; ninguna confianza física asignada sin medición. La revisión PCB
original no cubría extracción tipada completa de datasheets; no elevar sus
estimaciones térmicas/eléctricas a validaciones del robot.

## Estado de migración

Completado: inventario inicial, propuesta de arquitectura, mapa de pines y gates.
Pendiente: caracterización ejecutable M0 y todas las implementaciones M1–M9.
La matriz de entregas en `PLAN.md` es el mapa de estado del firmware. El
`salus_robot/docs/migration-status.yaml` conserva su autoridad para ROS; no fue
alterado porque esta entrega no implementa ni cambia ningún contrato ROS.

## Asistente local de calibración — 2026-11-05

Se incorporaron `tools/imu_calibration_app.py`/`.html` y pruebas de estado,
HTTP, repetición, fallo, cancelación y generación de perfil. La lectura binaria
ahora devuelve vectores SI como listas, coherentes con el validador de dominio;
antes devolvía tuplas en memoria y una captura real fallaba antes de serializar
JSON. Prueba de regresión: snapshots binarios decodificados alimentan summarize.

`python3 -m unittest discover -s tests -p 'test_calibration*.py' -v`:
19 pruebas correctas (12 existentes, 7 nuevas). `git diff --check` correcto.
Interfaz revisada en navegador y comprobación puntual con la PCB real: lectura
aproximada (-0.009, 0.120, 9.789) m/s², temperatura 24.13 °C. No se ejecutaron
capturas físicas completas, no se generó perfil real, no se flasheó ni se
actuó sobre salidas. Calibración física a cargo del operador desde la interfaz.

## Visor IMU — 2026-11-05

Se añadió observación bajo solicitud tipo 02 nominalmente a 20 Hz, historial
acotado a 300 puntos, gráficas de acel/giro, cuentas crudas y comparación con
perfil de la sesión o cargado con `--profile`. No calcula velocidad lineal ni
actitud. El mismo propietario serie impide calibrar y observar simultáneamente;
cancelación/parada libera el puerto y se marca la lectura detenida.

Pasaron 23 pruebas de calibración/asistente, incluyendo buffer acotado,
corrección con perfil, rechazo de datos inválidos y peticiones solo diagnósticas.
JavaScript verificado con `node --check`; `git diff --check` correcto.
Prueba real del visor por API: 80 muestras en 4 s, sin error, perfil completo
SALUS-V3-001 aplicado. Parada confirmada con busy=false/viewing=false.
No se generaron nuevas calibraciones ni se escribieron firmware o actuadores.


## Port de sensores, control y salidas — 2026-11-05

Fuente clásica `037c1ed`, identificada con hashes en `control-sources.json`.
Ver [implementación y límites](SENSORS_CONTROL_OUTPUTS.md). Se incorporaron
AS5600 I2C, Hall/FC, PID de velocidad/dirección, calibración de dirección,
supervisor por snapshots, salidas LEDC/HC595 y persistencia NVS versionada.
RC físico queda diferido. No se tocó ROS, no se flasheó ni se probaron actuadores.

Resultados:

- `python3 tools/test_control.py`: dominio sensores/control/salidas correcto,
  SPI real con transporte simulado correcto, NVS con backend simulado correcto;
  traza diferencial de 1800 pasos coincide con speed_pid.cpp clásico sin modificar.
  Inventario de defaults clásico correcto. Dominios/bus con ASan y UBSan.
- `python3 tools/test_protocol.py ../salus_robot/src/salus_control/salus_control/rpy_esp32_comms`:
  parser y compatibilidad Jetson correctos (256 vectores CRC, 16 combinaciones).
- `python3 tools/test_imu.py`: API Bosch con SPI simulado y paquete C/Python correctos.
- `python3 -m unittest discover -s tests -p 'test_calibration*.py' -q`:
  23 pruebas correctas.
- Build ESP-IDF 6.0.2 correcto con `CONFIG_SALUS_OUTPUTS_ENABLE` desactivado.
  Rama de inicialización LEDC física también compilada expresamente con toolchain
  S3, sin ejecución ni cambio del sdkconfig de banco.
- `git diff --check` correcto.

Logs locales temporales: `/tmp/salus-control-tests.log`,
`/tmp/salus-control-build.log`, `/tmp/salus-control-imu-regression.log`,
`/tmp/salus-control-protocol-regression.log`,
`/tmp/salus-control-calibration-regression.log`.

La comparación diferencial acredita ese algoritmo y escenarios, no paridad del
supervisor completo ni respuesta eléctrica. Cambios deliberados: reloj monotónico
64 bits, validez explícita, E-stop también inhibe dirección y guardia del lazo.
Persistencia nueva no importa automáticamente datos del robot clásico. Mapping
A/B/relés no asignado; runtime inhibido incluso si se compila soporte físico.
El perfil BMI088 real de SALUS-V3-001 permanece en su carpeta local, sin cambios.


### Seguimiento de carga del port

Después de las pruebas de software el operador autorizó flashear: carga USB
correcta con verificación de hashes, reinicio automático y prueba de banco de
1297 muestras/65 s sin fallos. Salidas continúan inhibidas y no hay validación
de periféricos externos. Los dos comandos de prueba solo acreditan recepción y
caducidad; JTAG no estuvo disponible por permisos USB. Registro completo en
[BANCO_2026-11-05.md](BANCO_2026-11-05.md) y
[bank-control-2026-11-05.json](bank-control-2026-11-05.json).


## Migración de RC PPM — 2026-11-05

[Contrato/implementación RC](RC_PPM.md) y [fuentes verificadas](rc-sources.json).
Se completaron parser, confianza, RMT RX IDF 6.0.2, filtros y neutros, armado,
pérdida/rearme, reversa, freno, CH6 y prioridades con Jetson. Una sola entrada
PPM en GPIO16; los ocho canales exigidos son lógicos dentro de esa señal.
El runtime usa snapshots de RC y mantiene salidas físicas inhibidas.

Verificación final:

- `python3 tools/test_rc.py`: dominio RC correcto; adaptador RMT con backend
  simulado correcto (fallo/reintento de inicio, RX, pérdida/recuperación y
  overflow); comparación con parser clásico ambas polaridades y 0–12 canales;
  3000 conversiones de pulsos coincidentes; trazas diferenciales de 800 pasos de
  tracción RC y 600 de neutro de dirección coincidentes con sentencias clásicas.
- `python3 tools/test_control.py`: sensores/control/config/salidas y cadena PPM
  sintética→Controller→plan inhibido correctos; SPI y NVS simulados correctos;
  PID de velocidad coincide en 1800 pasos con clásico; defaults sin cambios.
- Regresiones `tools/test_imu.py` y `tools/test_protocol.py` correctas; 23 tests
  de calibración/asistente correctos.
- Build final ESP-IDF 6.0.2 correcto, aplicación 0x3d630 bytes (251440),
  aproximadamente 76 % de la partición de aplicación libre. Sin warnings nuevos.
- `git diff --check` correcto. Sin flasheo ni lectura/control de hardware en esta tarea.

Logs temporales: `/tmp/salus-rc-tests.log`, `/tmp/salus-rc-control-regression.log`,
`/tmp/salus-rc-build.log`, `/tmp/salus-rc-calibration-regression.log`,
`/tmp/salus-rc-imu-regression.log`, `/tmp/salus-rc-protocol-regression.log`.
El binario/ELF anterior efectivamente cargado se conservaron bajo
`build/flashed-control-20261105-d8bdd629/`; su binario mantiene SHA256
`d8bdd629640ea72c35c685a4aa7e159f9aa67b31cd4767c64ed83b78f1ea7a00`.
Falta receptor/transmisor físico para validar señal, canales y failsafe RF.


### Seguimiento: carga RC PPM en placa

Posteriormente el operador autorizó flashear. Aplicación SHA256 `493991ce…`
cargada y verificada. Snapshot JTAG confirma rc-ppm activo, RMT inicializado,
entrada RC inválida/desarmada sin señal y salidas deshabilitadas. Tras reanudar:
400 muestras USB/IMU en 20 s, cero errores/timeouts/reinicios, calibración intacta.
Ver [banco](BANCO_2026-11-05.md) y [manifiesto](bank-rc-2026-11-05.json).
Sin receptor ni actuadores externos conectados; su validación funcional queda pendiente.
