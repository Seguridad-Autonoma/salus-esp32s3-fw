# Control RC por PPM en ESP32-S3

Fecha: 2026-11-05. Fuente: `ESP32_SALUS@037c1ed`, incluyendo correcciones de
polaridad/reinicio RMT, rechazo de tramas incompletas y bloqueo CH6.
**Código migrado, comprobado por software, compilado y cargado en banco.**
Inicialización RMT y continuidad USB/IMU comprobadas en placa; recepción con
receptor/transmisor físicos aún pendiente. Ver [evidencia de banco](BANCO_2026-11-05.md).

## Una señal, varios canales

El receptor usa **PPM por una sola entrada GPIO16**, red RF_PPM de J15.
No se configuran ocho entradas PWM ni ocho salidas RC. Los canales son intervalos
dentro de esa única señal. Se mantiene el contrato clásico de al menos **ocho
canales lógicos** por trama; hasta doce se almacenan para diagnóstico.

| Canal dentro de PPM | Uso |
| --- | --- |
| CH1, índice 0 | Dirección |
| CH2, índice 1 | Aceleración/freno |
| CH5, índice 4 | Selector de reversa |
| CH6, índice 5 | Bloqueo de seguridad |
| CH3/4/7/8 y adicionales | No ordenan actuadores, pero participan del formato PPM |

Este contrato no equivale a que el receptor tenga ocho conectores PWM. No se
portaron iBus ni los antiguos stubs de lectura PWM individual, que no forman
parte de la recepción operativa usada por el clásico.

## Recepción y confianza

`salus_rc` separa parser, confianza, políticas de mando y adaptador IDF.
El parser usa intervalos y niveles, igual que `fs_ia6.cpp` clásico:

- Marker entre 100 y 500 us, polaridad detectada y bloqueada automáticamente.
- Canales entre 900 y 2100 us; separación/sync a partir de 2700 us.
- Conversión clásica 1000–2000 us → −100..100, con saturación y división entera.
- Parser reconoce tramas parciales de cuatro canales para análisis, pero el
  receptor **solo acepta ocho o más** para renovar confianza.
- Se requieren tres tramas aceptadas para publicar entrada válida. Una trama
  malformada/incompleta reinicia la confianza; no renueva el timestamp válido.
- Sin una trama válida durante más de 75 ms se pierde la confianza y se exige
  readquirir tres tramas. Los consumidores de control exigen edad ≤50 ms.
- Timestamp monotónico de recepción; el task no convierte una trama vieja en
  fresca al consultarla. Datos inválidos se entregan con mandos neutros/valid=false.

El parser, selección de polaridad y saturación preservan los criterios clásicos,
incluida la capacidad máxima de doce canales. No se presenta ese parser como
un protocolo con CRC o un detector de enlace RF.

## Adaptador RMT de ESP-IDF 6.0.2

Se reemplazó `driver/rmt.h` por `driver/rmt_rx.h`. RMT RX a 1 MHz, bloque S3
48 símbolos, sin DMA, buffer de usuario acotado a 96 símbolos y recepción parcial
deshabilitada. Filtrado mínimo 1000 ns (equivalente a 80 ticks del reloj APB de
80 MHz clásico), fin de recepción con nivel sostenido 3000000 ns.

La ISR solo publica longitud y tiempo mediante una cola estática de una entrada.
El buffer pertenece a una recepción detenida: se decodifica antes de rearmar RX,
por lo que no se lee mientras RMT lo vuelve a escribir. Un buffer lleno se
rechaza como potencialmente truncado. Hay contadores de recepción, errores,
reinicios y cola llena. No se hacen logs de texto en el USB binario.

El task `rc-ppm` tiene prioridad 4 y stack 4096 bytes. Espera evento hasta 10 ms;
se despierta al completarse una captura y rearma sin esperar un período fijo,
para no perder el principio de la siguiente trama. En ausencia de señal sigue
publicando su estado sin bloquear el control, USB, I2C o IMU.

Si ya se recibieron tramas y pasan 200 ms sin una válida, reinicia RX con
cooldown de 500 ms, reiniciando confianza/polaridad. Un fallo de configuración
se publica y se reintenta a intervalos de 500 ms. No hay fallback GPIO paralelo:
el clásico lo tenía deshabilitado, y mezclar dos fuentes podría duplicar tramas.
Los símbolos/colas son acotados y no hay asignaciones de aplicación en ISR.

## Políticas de control conservadas

Las políticas `RcDrivePolicy` y `RcSteeringPolicy` sustituyen la implementación
preparatoria del port anterior. Se usan en `Controller::step` y producen datos
de diagnóstico dentro de `ControlResult`.

**Aceleración y freno:** promedio entero `(anterior + entrada)/2`, offset inicial
si el stick está cerca de neutro y actualización condicionada del offset. Se
mantiene la dependencia de la autorización calculada en el ciclo anterior,
igual que el clásico. Neutral de tracción es valor filtrado ≤3 salvo freno;
freno manual si el normalizado es <−15. Se conserva la tolerancia del filtro
para freno con última recepción de hasta 60 ms.

**Armado:** requiere 300 ms de neutral válido y autoridad RC permitida. Una
reconexión con acelerador alto no arma automáticamente. Al salir del freno hay
200 ms de retención de reentrada en neutral. CH5 usa histéresis: ≥25 solicita
reversa y ≤−25 la retira. La solicitud se conserva durante la gracia y también
puede seleccionar reversa con stick neutro si el RC sigue armado.

**Consigna:** escala del stick al máximo configurado; objetivo menor a 0,08 m/s
se considera cero. Shaping 4 m/s² al subir y 5 m/s² al bajar; el primer escalón
positivo no se recorta a cero. La reversa sigue limitada por el supervisor a
1,30 m/s y pasa por las esperas del relé ya implementadas.

**Pérdida de PPM:** consumidor fresco hasta 50 ms; cuando ya controlaba RC,
retiene la última consigna durante hasta 150 ms desde el último ciclo de
control que observó RC fresco. No se siguen aplicando rampas nuevas durante
esa retención. Después pierde autoridad y armado, y exige neutral para rearmar.
Ese plazo es desde la observación de control, no necesariamente desde la última
trama física; se conservan las capas de tiempo distintas del clásico.

**Prioridad Jetson:** una trama USB fresca con DRIVE_EN, freno o E-stop bloquea
RC de tracción. Una trama Jetson pasiva permite RC. CH6 <−20, estando RC fresco,
inhibe tanto giro como acelerador y pide freno completo, incluso con Jetson activo.
No se portan overrides de Telnet/Wi-Fi a este firmware.

**Dirección:** en cada recuperación de RC fresco se capturan hasta 800 ms de
neutro, aceptando muestras |steer|≤30 y exigiendo al menos ocho observaciones.
Al finalizar se resta el promedio redondeado como offset y se limita a ±100.
Durante la captura se mantiene consigna neutra de dirección RC. Steer Jetson
fresco conserva prioridad propia, incluso si DRIVE_EN está desactivado. El
deadband continúa en ±4 para RC y ±1 para Jetson. Los offsets RC permanecen en
RAM y no alteran la calibración mecánica de dirección ni NVS.

## Integración y límites

`salus_runtime` inicia RC, copia `rcSnapshot().ppm.input` al controlador y conserva
el snapshot completo, errores de arranque y decisiones para inspección JTAG.
Los contadores del receptor y las decisiones puras son estados internos; no se
agregaron tramas USB ni se mezclaron logs con el protocolo.

**Las salidas continúan inhibidas.** Tener PPM válido no habilita GPIO/PWM ni
cambia READY a true en la composición de banco. No se modificaron protocolos
UART/USB, perfil BMI088, configuración de NVS ni ROS.

El firmware con RC se cargó después con autorización del operador; SHA256 de
aplicación `493991ce737c57bea1460fed076ee607ca64eaac0d90e5c3732480cde4837d20`.
Su binario y ELF se conservaron en `build/flashed-rc-20261105-493991ce/`.
La imagen anterior y su ELF permanecen en `build/flashed-control-20261105-d8bdd629/`.
Para JTAG usa el ELF correspondiente a la imagen que realmente esté cargada.

Pendiente físico: niveles de J15, formato/polaridad reales, rate y recuperación,
mapa de canales del transmisor, neutros, reversa, CH6 y comportamiento al apagar
el transmisor. PPM válido **no garantiza enlace RF válido**: un receptor puede
seguir generando tramas de failsafe o sostener canales; la configuración real del
receptor debe comprobarse antes de cualquier uso con actuadores.

## Pruebas reproducibles, sin receptor

Requiere compilador C/C++ del host y el checkout hermano `../ESP32_SALUS` con
la fuente de referencia. No usa el puerto USB ni genera pulsos físicos.

```bash
python3 tools/test_rc.py
python3 tools/test_control.py
python3 -m unittest discover -s tests -p 'test_calibration*.py' -q
python3 tools/test_imu.py
python3 tools/test_protocol.py ../salus_robot/src/salus_control/salus_control/rpy_esp32_comms
# Con ESP-IDF 6.0.2 activado:
./tools/build.sh
```

- Parser original compilado desde funciones clásicas: ambas polaridades,
  0–12 canales y 3000 conversiones de ancho de pulso.
- Comparación diferencial de 800 pasos del filtro/arbitraje/shaping RC con
  sentencias extraídas del clásico sin reescribir la referencia.
- Comparación diferencial de 600 pasos del neutro/reconexión de dirección.
- Parser/confianza: tres tramas, huecos, ruido, polaridad, seis canales
  rechazados, caducidad 75/50 ms y readquisición.
- Políticas: reconectar acelerado, neutral, gracia/timeout, Jetson pasivo/activo,
  CH6, freno y liberación, dirección y offset.
- Adaptador RMT real compilado con backend simulado: pin16 único, buffers,
  fallo inicial/reintento, eventos RX, pérdida/recuperación y overflow.
- Cadena PPM sintética → snapshot → Controller → OutputPlan inhibido.

Estas pruebas usan ASan/UBSan. No acreditan polaridad eléctrica, latencia real
ni funcionamiento del vehículo. La comparación cubre RC sin overrides Telnet;
no afirma equivalencia de todos los modos históricos eliminados deliberadamente.
