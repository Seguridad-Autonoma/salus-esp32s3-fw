# Sensores, control y salidas: migración sin periféricos

Fecha: 2026-11-05. Fuente clásica: `ESP32_SALUS@037c1ed`.
Implementación en ESP-IDF 6.0.2 para la PCB v3. **Probada por software, compilada
y cargada en banco con salidas inhibidas.** Arranque, comunicación e IMU
comprobados; sensores/actuadores externos sin validar. Ver la
[evidencia de carga y sus límites](BANCO_2026-11-05.md#carga-del-port-de-sensorescontrolsalidas-y-comprobación-posterior).

## Arquitectura implementada

```text
AS5600 I2C + Hall GPIO35/36/37 + finales GPIO1/2
                     |
            SensorSnapshot con tiempos/validez
                     |
USB v2 -> Command -> Controller (dirección + velocidad + frenos/reversa)
                     |
              ControlResult (solicitado)
                     |
       planOutputs -> OutputPlan -> único OutputSink
                     |
         GPIO / LEDC / HC595, inhibidos por defecto
```

Componentes: `salus_sensors`, `salus_control`, `salus_config`, `salus_outputs`,
`salus_bus` y `salus_runtime`. El dominio C++ no depende de Arduino, FreeRTOS,
GPIO ni relojes globales. Tiene estado por instancia y entradas explícitas.
Los adaptadores IDF son separados; USB e IMU conservan sus contratos.

## Sensores

AS5600: I2C0, SDA7/SCL8, dirección 0x36, 100 kHz. Lee ANGLE 0x0E/0x0F cada
30 ms, timeout I2C de 5 ms. Conserva conversión `raw * 360 / 4096` y publica
error/contador/tiempo/validez. Un fallo invalida la muestra; no fabrica un cero.
Una lectura posterior válida recupera el estado. Los 90 ms de antigüedad máxima
son un límite inicial de software, pendiente de comprobación física. El bus
usa pull-ups internos de apoyo; no acredita integridad eléctrica del I2C externo.
La validez indica éxito de lectura angular; todavía no certifica el imán mediante
STATUS/AGC/MAGNITUDE, igual que el camino de control angular clásico.

Hall: ISR en ambos flancos, `gpio_get_level` compatible con pines mayores a 31,
secuencia `001,101,100,110,010,011`, inversión y contadores clásicos. Se conserva
el cálculo por seis transiciones por par de polos; ocho polos, reducción 10,
rueda 0,45 m y timeout 500 ms. Los tiempos nuevos son monotónicos de 64 bits.
El primer flanco válido establece referencia; se requiere el segundo para un
período. Se distingue driver inicializado, existencia de transición y velocidad
válida. En ausencia de transición fresca, la velocidad numérica cae a cero pero
`valid=false`: no demuestra que el vehículo esté inmóvil ni detecta por sí solo
un cable Hall desconectado. Hall sin movimiento se trata según las gracias
heredadas del control, no como una medición ficticia fresca.

Finales: entradas con pull-up y activo bajo. Un final bloquea el giro hacia ese
lado y deja salir en el contrario. La ausencia de un interruptor no puede
identificarse como tal con este cableado: una entrada alta solo significa inactiva.
Si la tarea de sensores no publica durante 90 ms, invalida el snapshot para control.

La tarea de sensores tiene prioridad 3, stack 3072 bytes y período nominal 30 ms.
La ISR Hall solo actualiza la secuencia y tiempos; no hace cálculos de coma
flotante. Las secciones críticas protegen copias completas, no transferencias I2C.
La ausencia del AS5600 no bloquea indefinidamente el lazo ni altera el USB binario.

## Control

La aritmética del PID de velocidad se extrajo del archivo clásico, preservando
filtrado de medida/derivada, saturación, integral, feedforward, rampas, asistencia
de arranque, gracia de feedback, asistencia de atasco, bloqueo y exceso de velocidad.
El control acepta `dt` explícito y conserva su normalización clásica. Los valores
numéricos y expresiones de configuración están inventariados en
`tests/fixtures/control_defaults.json`; el test los contrasta con `main.cpp` clásico.

Valores destacados:

| Función | Defaults heredados |
| --- | --- |
| Dirección | centro geométrico 240°, span 40°, PID 6/6/0, integral ±50, deadband 0,25 % |
| Velocidad | PID 10/2/0, máximo 4,17 m/s, rampa 2 m/s² |
| Throttle slew | subida 30 %/s, bajada 45 %/s |
| Reversa | máximo 1,30 m/s; 300 ms antes y 300 ms después del cambio |
| Anti-windup reversa | escala 2,5 cuando el límite de reversa está activo y error supera 0,10 m/s |
| Feedback Hall | gracia externa 2500 ms antes de ver transiciones, luego 1000 ms |
| Comunicación | comando Jetson válido hasta 120 ms inclusive |
| Frenos | máximo entre freno manual/E-stop y automático; con freno se inhibe throttle |

La calibración de dirección tiene su propia máquina pura: buscar derecho,
liberar derecho, buscar izquierdo, liberar izquierdo; búsqueda 65 %, liberación
30 %, timeout por búsqueda 10 s, detección de estancamiento 0,5°/1200 ms y
liberación 50–250 ms. Se inicia solo por llamada explícita; el runtime no la
solicita al arrancar y todavía no existe un comando USB de mantenimiento para
invocarla. No se confunde con la calibración BMI088 ya realizada.

La función de calibración conserva cálculo circular de extremos/centro y offset.
Se rechazan geometrías inconsistentes/no finitas. El fallback 200°/280° sirve al
cálculo pero se marca `hasCalibration=false`: no es calibración del vehículo.
Tunings, límite integral, deadband y mínimo activo de dirección son configurables.

### Supervisión e invariantes

`Command` lleva validez, recepción original, enable, E-stop, reversa, hazard,
steer, velocidad y freno. Cada iteración evalúa la edad original, sin refrescar
comandos por volver a copiarlos. El arbitraje conserva `piBlocksRc`: enable,
freno o E-stop frescos bloquean el mando RC de tracción. El contrato `RcInput`
ahora procede del [receptor PPM migrado](RC_PPM.md). Las políticas completas de
filtro, neutral, armado, retención, reversa y prioridad reemplazan al consumidor
preparatorio. Hay comparación diferencial con el clásico; la validación con
radio física sigue pendiente.
No se inventan entradas RC para permitir movimiento.

Dirección conserva autoridad independiente de tracción: cualquier trama Jetson
fresca puede suministrar steer aunque DRIVE_EN sea falso; sin ella, se usa steer
RC fresco o centro neutro. El centro es una consigna calculada, no actuación.
AS5600 inválido o finales no frescos detienen el cálculo de giro y reinician su PID.

Dos decisiones explícitas del supervisor nuevo, además de la inhibición global:
E-stop fresco también cancela el giro (el task clásico solo comprobaba bloqueo
RC en ese camino), y una regresión/salto del reloj del lazo mayor a 120 ms inhibe
throttle/giro y reinicia términos. No se presentan como equivalencia literal del
supervisor completo; las políticas de velocidad sí tienen comparación diferencial.

El comportamiento del PID ante feedback inválido sin candidato de atasco conserva
el clásico: tras failsafe puede volver a entrar en gracia si el mismo objetivo
sigue activo. No se modifica silenciosamente en el port. El supervisor conserva
el bloqueo de throttle sin feedback ni asistencia de atasco; cualquier revisión
de esa política requiere evidencia y decisión posterior.

## Salidas y recursos S3

| Recurso | Pines | Configuración |
| --- | --- | --- |
| Puente H | L5 / R4 / EN6 | LEDC low-speed canales 0/1, timer0, 20 kHz, 8 bits |
| Acelerador | GPIO21 | canal2, timer0, 20 kHz, 8 bits |
| Servos | GPIO40/41, A/B sin asignar | canales3/4, timer1, 50 Hz, 14 bits |
| Relés | SPI MOSI11/CLK12, LATCH38/OE39 | patrón completo de 8 bits, asignaciones de cargas sin confirmar |
| IMU | SPI2, CS9/10 | 4 MHz modo0, sin DMA; DRDY14/15 |

No se copian los canales 8/9 ni la resolución de 16 bits del ESP32 clásico.
Los servos mantienen la conversión lógica 500–2500 us y la resolución del S3
introduce cuantización de menos de 1,3 us. Se preservan los extremos por defecto
A 15°/110° y B 130°/25°; pueden configurarse en `OutputMapping`.

Acelerador: se redondea el porcentaje como en el supervisor clásico; magnitud
hasta 15 da duty 62 y desde ahí se interpola hasta 228. **Parada operativa es 62,
no cero.** Inhibición de banco significa no configurar ese PWM, con la entrada
pull-down del soporte de placa. No es una parada operativa calibrada.

`OutputMapping` no tiene servo A/B ni bits reverse/hazard asignados por defecto.
Requiere ambos conectores diferentes, bits distintos 0..6, máscara permitida,
polaridades y patrón de reposo definidos; no deduce polaridades del viejo GPIO32.
`OutputPlan` identifica expresamente si está autorizado. `applyOutputs` usa un
único `OutputSink`, apaga ambos canales antes de aplicar giro y vuelve a inhibir
si cualquier operación falla. Los finales se comprueban también al construir el plan.

Para relés, `salus_bus` inicializa SPI2 una vez antes de las tareas. Una exclusión
mutua con herencia de prioridad protege tanto cada acceso IMU como la secuencia
completa transmitir byte→LATCH alto→LATCH bajo. No se latchea tráfico BMI088.
Un timeout de adquisición es de 5 ms; aún requiere medir impacto real en DRDY.
La prioridad IMU continúa en 5. El servicio GPIO ISR se instala antes de las tareas.

### Inhibición por defecto

`CONFIG_SALUS_OUTPUTS_ENABLE` es `n`. Incluso compilado con soporte físico,
`salus_runtime` llama `outputsInit(mapping, false)` y `planOutputs(..., false)`.
Activar Kconfig por sí solo no habilita nada. Para probar físicamente harán falta
mapping confirmado, autorización explícita y una modificación posterior de
bringup/armado. El firmware no incorpora una orden USB oculta para puentearlo.

El runtime tiene prioridad 4, stack 6144 bytes y período 30 ms. Mantiene
`RuntimeSnapshot` de sensores, cálculo solicitado, plan, errores, ciclos y
sobreruns accesible al depurador; no los confunde con salidas aplicadas.
USB conserva `READY=0`, FAILSAFE, source NONE y sentinelas N/A. No se han añadido
tramas nuevas ni se han atribuido datos físicos a una telemetría simulada.
El estado ampliado aún no se expone en el visor de calibración.

## Persistencia

NVS de IDF, namespace nuevo `salus_v3`, blob `control_v1`. Registro versionado,
longitud/tipo y CRC32; decodificación completa antes de sustituir defaults.
Incluye tunings/configuración de velocidad, geometría de dirección y tunings de
dirección. El registro es local al layout/tamaño de esta versión de firmware;
no es un formato de intercambio entre plataformas ni un dump antiguo compatible.

Fallos de inicialización/lectura, tamaño, versión o CRC dejan defaults y el error
en snapshot. Nunca se llama `nvs_flash_erase`, no se guardan defaults al arrancar
ni se sobrescriben namespaces clásicos. `saveConfig` es una operación explícita
con un blob y commit; tampoco se invoca en el arranque. Las calibraciones antiguas
requieren respaldo y traslado explícito desde el vehículo: no se extrajeron ni
se inventaron valores para una placa nueva. El perfil BMI088 del host no se altera.

## Verificación reproducible

```bash
python3 tools/test_control.py
python3 -m unittest discover -s tests -p 'test_calibration*.py' -v
python3 tools/test_imu.py
python3 tools/test_protocol.py ../salus_robot/src/salus_control/salus_control/rpy_esp32_comms
# Con ESP-IDF 6.0.2 activado:
./tools/build.sh
```

Requiere compiladores C/C++ del host y el checkout hermano `../ESP32_SALUS`
en la revisión de referencia para la comparación diferencial.

El test de control compila el `speed_pid.cpp` clásico sin modificar, con Arduino/
Preferences sustituidos únicamente en el ejecutable de referencia (NVS ausente).
Compara una traza de 1800 pasos con el PID migrado y verifica el inventario de
defaults. Los tests adicionales ejercitan sensores, wrap angular, saturación,
calibración de dirección, E-stop, comandos vencidos, bloqueo RC, finales,
reversa, atasco, frenos, configuración corrupta y secuencia de salidas.
El adaptador NVS también se ejercita con almacenamiento simulado: ausencia,
lectura válida, commit fallido, corrupción e inicialización fallida.
ASan/UBSan habilitados para los dominios y la simulación del bus compartido.

El test SPI ejecuta el código de bus real con transporte simulado, intenta
intercalar una operación IMU antes del latch y comprueba que no entra. También
verifica que un fallo de transferencia no produzca latch y que las lecturas IMU
normales no cambien la salida latcheada. No sustituye una medición eléctrica.
La rama de inicialización física LEDC también se compila con el toolchain IDF,
pero no se ejecuta ni flashea.

Pendiente físico: niveles y polaridades, geometría/tunings del vehículo,
correspondencia A/B, máscara de relés, pulsos/voltajes, fallos y latencias reales.
Pendiente de integración: gateway USB/ROS, validación física RC,
interfaz de mantenimiento para guardar/cargar configuraciones y calibrar dirección.
