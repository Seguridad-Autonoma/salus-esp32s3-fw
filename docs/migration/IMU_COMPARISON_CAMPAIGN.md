# Campaña BMI088 frente a Pixhawk — 2026-11-10

## Objetivo y estado

Evaluar si la PCB puede sustituir la señal inercial utilizada por ROS.
Se inició la captura simultánea sin cambiar selectores, EKF, TF ni servicio
operativo. No se flasheó la placa ni se enviaron comandos de movimiento.
Estado: comparación estática preliminar, sin paridad ni retiro de Pixhawk.

## Sistema observado

- Jetson: alias SSH `jetson`, checkout desplegado `/opt/salus_robot` en
  `e90bc79`, servicio `salus-robot-real.service` activo.
- Pixhawk en `ttyACM0`. `/hardware/imu_primary/data` sale del adaptador;
  `/imu_selector` publica `/salus/imu/data`. Los parámetros vivos de
  `/salus_local_ekf` habilitan únicamente `angular_velocity.z` de esa IMU.
  También consume la IMU seleccionada `global_stationary_gates`.
- Referencia operativa observada: unos 10 Hz. El tópico
  `/mavros_node/mavros_node/data_raw` llega a unos 2 Hz; no confundirlo con
  la señal efectiva del EKF ni con la frecuencia interna del sensor.
- PCB USB `SERIAL_DE_LA_PLACA` en `ttyACM2`, conectada directamente.
  No aparecía mediante el hub Raspberry Pi. La causa específica hub/cable
  no quedó aislada. Directamente, diagnóstico BMI088 válido y sin errores MCU.
- Perfil SALUS-V3-001: `perfil-de-banco`, SHA256
  `7c2e35b172e59aacf46de0c7234be1ec3d70b813c98ec42c08a1c17c8e6cd7de`.
  Se aplica en el host; no se escribió calibración en la PCB.

El operador confirmó robot quieto y X positivo hacia delante en ambas placas.
En las primeras capturas la PCB estaba apoyada. Para la revisión USB posterior
confirmó que ya estaba fija y que el robot seguía quieto. Falta verificar
experimentalmente todos los signos. ROS utiliza X delante, Y izquierda, Z arriba;
la flecha de una controladora no sustituye verificar su frame publicado.

## Captura y evidencia

Se reutilizó el observador de `salus_robot@6775e242ba146883e6e8f55e2aff4f48c6b0dd67`
(rama `agent/bmi088-ros-output`), extraído a una carpeta aislada de campaña.
No se cambió el checkout desplegado ni se fusionó esa rama. Contenedor efímero
con la misma imagen del runtime, red host y acceso únicamente al USB candidato.
Consultas opcode 03; un solo lector de la PCB, cerrado al finalizar la captura.

Se conservaron giro original/corregido, aceleración original/corregida,
referencia y fuente seleccionada, timestamps y tiempos de recepción. En la
repetición también se guardaron estados del observador. Sin orientación
fusionada BMI088 ni TF de montaje publicada.

Resúmenes: [evidencia inicial](imu-campaign-2026-11-10/pixhawk-reference-audit.json),
[captura simultánea de 30 s](imu-campaign-2026-11-10/simultaneous-summary.json) y
[repetición de 60 s](imu-campaign-2026-11-10/repeat-60s-summary.json).
Los flags de montaje/quietud del harness son conservadores y no reemplazan
la confirmación del operador registrada aquí; no se configuró rotación por TF.

Datos completos en `~/salus-imu-campaign-20261110/results` en Jetson;
copia local en `calibrations/campaign-20261110/`, ignorada por Git: respaldar
por separado. El observador y script de captura permanecen en la carpeta de
campaña de Jetson para reproducirla; no forman parte del runtime operativo.

## Resultados preliminares

En la repetición de 60 s, con quietud confirmada por el operador:

| Medida | BMI088 calibrado | Pixhawk operativo |
| --- | --- | --- |
| Muestras de giro recibidas | 5518 | 600 |
| Frecuencia recibida | 92.00 Hz | 10.00 Hz |
| Media de giro Z | -0.000169 rad/s | -0.000126 rad/s |
| Desviación típica de giro Z | 0.001523 rad/s | 0.000136 rad/s |
| Mayor hueco entre recepciones | 1.064 s | 0.116 s |
| Retrocesos de timestamp | 0 | 0 |

Norma media de aceleración calibrada BMI088: 9.8089 m/s². Las medias de giro
están próximas a cero; esto caracteriza reposo y no demuestra escala dinámica.
La candidata muestra más dispersión en este ensayo; no atribuir la diferencia
solo al chip: montaje apoyado, filtros y tasas son distintos.

En cada captura apareció un timeout del observador. El de 60 s registra
`timed BMI088 response unavailable`; su cliente cierra y reabre el puerto con
espera fija de 1 s después de un error. Eso explica gran parte del hueco, pero
no identifica todavía por qué venció la consulta inicial. El firmware mantuvo
el mismo boot ID, un solo init y cero errores/muestras perdidas por sus
contadores MCU. Investigar y repetir antes de seleccionar esta fuente: el
timeout actual del EKF es 0.2 s, menor que el hueco observado.

Ver [manifest de procedencia y contexto](imu-campaign-2026-11-10/manifest.json)
y [script de repetición](imu-campaign-2026-11-10/capture-readonly.py). El script
usa rutas de montaje internas del contenedor `/campaign` y `/out`; requiere
extraer los tres módulos del observador indicados en el manifest y el perfil.

## Diagnóstico USB con la PCB fija

Se usó el mismo cliente de consultas temporizadas de la campaña desde Python
en la Jetson, fuera de ROS. El puerto quedó abierto durante tres ventanas de
30 segundos y, tras un timeout, se continuó con un token nuevo. Se recibieron
7384 respuestas con el mismo boot ID y un timeout en total.

| Solicitudes nominales | Respuestas | Timeouts | RTT p99 | Mayor hueco |
| --- | ---: | ---: | ---: | ---: |
| 100 Hz | 2946 | 1 | 4.23 ms | 59.82 ms |
| 50 Hz | 1486 | 0 | 4.20 ms | 25.80 ms |
| 100 Hz | 2952 | 0 | 4.37 ms | 15.40 ms |

El timeout aislado también ocurre fuera de ROS. La siguiente consulta respondió
por el mismo puerto y el MCU conservó su boot ID. El origen exacto de la
respuesta ausente sigue abierto. El observador original añade una espera de
1 s y reabre el puerto por cualquier timeout de 50 ms, lo que explica por qué
el hueco observado en ROS era de aproximadamente 1.06 s.

Se probó un único reintento inmediato por timeout en una copia aislada del
observador en Jetson (`salus-imu-usb-retry-20261110`). La segunda consulta usa
un token nuevo y sus propios tiempos. Si también falla, sigue el camino
original de reconexión. El contador `timeout_retries` registra cada reintento.
Durante 60 s hubo dos timeouts recuperados, cero reconexiones, 5619 muestras de
giro recibidas a 93.68 Hz y un hueco máximo de 66.66 ms. El MCU mantuvo un solo
boot ID y no reportó errores ni pérdidas de adquisición. El resultado valida
la recuperación de fallos aislados en esta captura. Queda pendiente identificar
la causa de los timeouts y medir estabilidad en una sesión más larga.
Ver [resumen de la captura](imu-campaign-2026-11-10/usb-retry-60s-summary.json).

## Captura de 10 minutos con la PCB fija

El observador con reintento recibió 56 050 muestras de giro a 93.42 Hz.
Recuperó 22 timeouts sin reconectar. El MCU conservó un solo boot ID y sus
contadores de errores de lectura e interrupciones perdidas quedaron en cero.

Hubo cuatro huecos de recepción de la candidata por encima de 200 ms
(278, 416, 485 y 643 ms). Los cuatro coincidieron con huecos en ambos tópicos
del Pixhawk y en la publicación de estado del observador. No hubo incrementos
de reintentos en esas ventanas. El peor hueco del Pixhawk seleccionado fue
680 ms. Esto apunta a una pausa compartida en la captura o la Jetson. El
registro no permite atribuirla a un componente específico ni determinar si el
EKF operativo sufrió los mismos huecos. El mayor hueco de la candidata fuera
de esos cuatro eventos fue 177 ms.

La captura completa no cumple el criterio preliminar de 200 ms. Se puede
avanzar con la comparación en giros. Antes del cambio operativo queda
pendiente medir la recepción con un registrador independiente del observador.
Ver [resumen y ventanas coincidentes](imu-campaign-2026-11-10/usb-rest-600s-summary.json).
Datos crudos en `results/usb-rest-600s.qeYElL/` en la Jetson y
`calibrations/campaign-20261110/usb-rest-600s.jsonl.gz` localmente.

## Comparación durante manejo manual

En la captura autorizada de 180 s se registraron 16 593 muestras de giro de
la PCB y 1800 de la referencia operativa del Pixhawk. Se comparó Z con la PCB
fija, sin rotación TF aplicada. Se seleccionaron muestras de referencia con
|giro Z| ≥ 0.03 rad/s y se interpoló la candidata solo entre muestras separadas
por hasta 60 ms.

Con los timestamps originales, 914 pares dieron 98.8 % de coincidencia de
signo, correlación 0.993 y error RMS de 0.042 rad/s. Al explorar desplazamientos
de ±250 ms, la correlación máxima apareció al comparar la PCB 60 ms antes que
la referencia. Ese ajuste sobre la misma captura dio 916 pares, 99.9 % de
coincidencia de signo, pendiente 0.993 y RMS de 0.015 rad/s. Es un desfase
aparente de ambas señales publicadas. Falta validarlo en otra captura antes
de usarlo como compensación.

El mayor hueco de recepción fue 192 ms para la PCB y 268 ms para el Pixhawk
seleccionado. Se recuperaron seis timeouts sin reconectar. Hubo advertencias
de temperatura del perfil de calibración, que deben revisarse en ensayos
posteriores. Esta captura apoya la equivalencia de signo y escala para giro Z.
La validación de continuidad en el consumidor y el replay del EKF siguen
pendientes antes de cambiar la fuente.

Ver [resumen](imu-campaign-2026-11-10/dynamic-summary.json) y
[script de análisis](imu-campaign-2026-11-10/analyze-dynamic.py). Datos crudos en
`results/dynamic.FnRyM1/` en la Jetson y
`calibrations/campaign-20261110/dynamic.FnRyM1.jsonl.gz` localmente.

## Preparación del replay del EKF

La captura de manejo anterior contiene las dos IMU pero no la odometría de
ruedas. La búsqueda de bags contemporáneos en la Jetson no encontró otra
grabación de ese recorrido.

Se verificó una nueva captura en reposo de 10.9 s con 110 mensajes de
`/wheel/odometry`, 110 de `/salus/imu/data`, 1030 de la IMU de la PCB, estado
del observador y `/tf` y `/tf_static`. Se guardaron los parámetros vivos del
EKF. El bag y las salidas están en `results/ekf-capture.SqbUs3/` de la campaña
en la Jetson.

Dos instancias de `robot_localization` reprodujeron ese bag en un contenedor
sin red, con reloj simulado, TF de salida deshabilitada y los mismos
parámetros efectivos. Para volver a cargar el dump se omitieron las entradas
no configuradas que ROS exporta como `null`. Se reprodujeron solo ruedas, IMU
y TF estática. Se usó una transformación identidad para verificar el cableado
ROS de la candidata en este smoke. Se registraron 323 mensajes de odometría de
la copia PCB y 192 de la copia Pixhawk. La diferencia de recuentos queda
pendiente de aclarar antes de usar la cadencia como métrica comparativa.
Esta prueba verifica que ambas copias producen salida. La comparación de
trayectorias requiere el bag simultáneo de una nueva vuelta y verificar la
transformación de montaje.

## Segunda vuelta con ruedas y GPS

Ambas bases SQLite del directorio de campaña `results/ekf-capture.bK9An4/`
pasaron `quick_check` y sus mensajes se decodificaron. El bag principal
contiene 17 171 muestras de giro de la PCB, 1792 del Pixhawk y 1791 de ruedas.
Hay giros de ambos signos. En 128.8 s de solapamiento útil se registraron
258 mensajes de posición GPS y 1065 muestras de ruedas con |velocidad| mayor
que 0.05 m/s. El estado GPS registrado fue `STATUS_FIX`. Este campo por sí
solo no identifica la calidad RTK.

La candidata tuvo un hueco máximo de recepción de 65.7 ms en el bag
principal. El observador recuperó seis timeouts, sin reconexiones ni errores
de lectura de la IMU y con un solo boot ID.

El análisis de giro reprodujo el desfase aparente de 60 ms. Con los
timestamps originales hubo 765 pares activos, 97.9 % de coincidencia de
signo y RMS de 0.052 rad/s. Con el ajuste exploratorio hubo 766 pares,
99.5 % de coincidencia de signo, pendiente 0.986 y RMS de 0.019 rad/s.
El replay del EKF conserva los timestamps originales.

El replay aislado de la vuelta completa produjo 2746 salidas del EKF Pixhawk
y 5364 del EKF PCB. Se usó la misma configuración operativa y una
transformación identidad provisional para la candidata. Se compararon por
timestamp con interpolación entre salidas de la PCB separadas por hasta 150 ms.
El máximo bruto de 34.87 m se ubicó a los 39 ms del primer resultado Pixhawk.
En el bag, el Pixhawk entregó giro antes que la primera muestra de ruedas.
La PCB empezó a publicar después de tres muestras de ruedas. Su EKF arrancó
directamente en la posición inicial de ruedas, a 39.62 m del origen de
odometría. El EKF Pixhawk incorporó esa posición progresivamente. La última
diferencia mayor a 1 m ocurrió a los 1.174 s de la primera salida.

Con una ventana explícita de arranque de 3 s, quedaron 2696 pares. El p95
fue 1.06 cm en posición y 1.19° en rumbo. Los máximos fueron 3.85 cm y 3.11°.
Son diferencias entre dos estimaciones con las mismas ruedas. El salto
inicial debe reproducirse con una inicialización común antes de tratar esta
prueba como validación de un cambio operativo.
Ver [auditoría y resultados del replay](imu-campaign-2026-11-10/ekf-drive-replay-summary.json).

## Replay con arranque común — 2026-11-11

Se reprodujo la vuelta completa (179 s) con 300 ms de ruedas antes de admitir
las dos IMU. Ambos EKF publicaron inicialmente la misma marca de tiempo,
posición y rumbo que la primera muestra de ruedas. El salto de 34.87 m
desapareció. En los primeros 3 s la diferencia máxima fue 0 m y 0.30°.
En los 2982 pares de toda la vuelta, el p95 fue 1.10 cm y 1.22°. Los máximos
fueron 6.92 cm y 3.71°. Se conservaron las marcas de tiempo originales y se
usó una transformación de montaje identidad provisional para la PCB.

El primer intento quedó truncado por un bloqueo de SQLite durante una
lectura concurrente. La repetición cerró el bag antes de leerlo y pasó
`quick_check`. Sus artefactos están en `common-verified.gDp76N/` dentro
del directorio de la segunda vuelta en la Jetson. El bag de entrada y la
configuración del EKF también tienen copia local en
`calibrations/campaign-20261110/ekf-capture.bK9An4/`.
Ver [resumen](imu-campaign-2026-11-10/common-start-replay-summary.json),
[preparación del bag](imu-campaign-2026-11-10/prepare-common-start.py) y
[análisis](imu-campaign-2026-11-10/analyze-common-start.py).

## Prueba estacionaria con el EKF operativo — 2026-11-11

El operador autorizó la prueba y confirmó el montaje. El primer intento se
interrumpió al detectar movimiento manual, posteriormente confirmado por el
operador. La repetición completó 120 s con las ruedas en cero y la PCB como
fuente de `/salus/imu/data`, consumida por el EKF local operativo. Se pausó el
selector original durante la ventana y se restauró al terminar. La verificación
final encontró un solo publicador, frame base_link y selector original activo.

Se recibieron 9770 mensajes seleccionados de la PCB, sin retrocesos temporales.
El mayor hueco fue 129 ms. El EKF mantuvo posición constante y su rumbo varió
como máximo 0.0137°. Sus diagnósticos indicaron estado correcto y salida de
30 Hz. El observador recuperó cuatro timeouts durante la sesión completa,
sin reconexiones ni errores de adquisición.

Tres mensajes seleccionados llegaron al monitor con antigüedad superior a
200 ms, máximo 251 ms. El peor había llegado directamente desde la candidata
con 32 ms de antigüedad. La demora adicional está en el trayecto ROS de
selección/recepción y requiere revisión. La captura mide recepción en el
monitor y no permite afirmar el instante exacto de recepción por el EKF.

Se usó una rotación identidad conforme a los ejes declarados y a la comparación
previa de giro, con traslación cero para esta prueba de velocidad angular.
El checkout desplegado era ef05621. El campo del observador
`operational_source_changed=false` describe ese nodo de observación y no el
cambio temporal realizado por el selector de la prueba.
Evidencia en [resumen estacionario](imu-campaign-2026-11-11/stationary-live-summary.json).
Muestras completas en la Jetson, `results/stationary-live-20261111.PFGVbv/`, y
copia local en `calibrations/campaign-20261111/stationary-live.jsonl.gz`.

## Vuelta manual con la PCB en el EKF operativo — 2026-11-11

La prueba completó 120 s con la PCB seleccionada. Se registraron 9982
mensajes de giro, de ambos signos, sin retrocesos de timestamp. El mayor
hueco fue 159 ms y la mayor antigüedad observada fue 176 ms. El EKF publicó
3501 estimaciones. El mayor cambio entre salidas consecutivas fue 16.6 cm
en posición y 4.62° en rumbo. El observador recuperó tres timeouts en la
sesión, con un solo arranque y sin errores de adquisición. Se restauró y
verificó el selector Pixhawk al finalizar.

Ver [resumen de la vuelta](imu-campaign-2026-11-11/manual-live-summary.json).
Datos completos en `results/manual-live-20261111.9SPRKC/` en Jetson y
`calibrations/campaign-20261111/manual-live.jsonl.gz` localmente.

## Patrulla autónoma con la PCB — 2026-11-11

En PatrullaSencillaPolo, el ejecutor llegó a cinco checkpoints antes de la
cancelación por el operador. La odometría de ruedas acumuló 279 m durante
la ventana de captura. El EKF local usó la PCB durante 363 s, incluidas las
pausas antes y después del recorrido. Se registraron 29 642 mensajes de giro
seleccionados, con un hueco máximo de 172 ms y un mensaje recibido por el
monitor con más de 200 ms de antigüedad (208 ms). El observador recuperó
12 timeouts durante la sesión y registró cero errores de adquisición.

Tras verificar misión cancelada y ruedas detenidas, se restauró el selector
Pixhawk. El GNSS/RTK siguió a cargo del Pixhawk durante el ensayo.
Ver [resumen de la patrulla](imu-campaign-2026-11-11/mission-live-summary.json).

## Etapas siguientes

1. Quietud simultánea: sesgo, ruido, temperatura, norma de aceleración, tasa,
   huecos y reinicios. Separar adquisición MCU, USB y publicación ROS. Investigar
   anomalías repetidas antes de atribuirlas al sensor.
2. Fijar la placa y registrar orientación/posición. Con intervención explícita
   del operador y E-stop accesible, observar rectas y giros de ambos signos;
   el observador nunca ordena movimiento. Comparar signos, escala, retardo y
   giro integrado sobre la misma ventana temporal.
3. Comparar temperatura y vibración reales. Las tasas y filtros son distintos:
   el ruido observado no es una comparación de ruido intrínseco equivalente.
   Documentar filtros y evaluar también una banda común.
4. Evaluación offline: rotar al mismo frame y emparejar por timestamp con
   tolerancia explícita. Informar cobertura, error medio/RMS, percentiles y
   latencia; no ocultar huecos ni convertir datos viejos en mediciones nuevas.
5. Replay o EKF paralelo sin autoridad TF: evaluar efecto sobre odometría y
   estacionariedad. Definir tolerancias prácticas antes del cambio operativo.
6. Cambio de fuente posterior explícito, con rollback al Pixhawk.

## Condiciones para retirar físicamente Pixhawk

Reemplazar su giro Z para el EKF es distinto de retirarlo completo. BMI088 no
aporta rumbo absoluto. Auditar también orientación, GNSS/RTK, RTCM, estado y
tiempos suministrados por Pixhawk. GNSS directo debe resolverse por separado.
Control e IMU sobre el mismo USB necesitan un gateway único, nunca dos lectores.
