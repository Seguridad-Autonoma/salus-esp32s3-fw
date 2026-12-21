# Calibrar la IMU con la aplicación guiada

Esta es la herramienta de calibración de la PCB SALUS v3 con BMI088.
**Calibra cada placa antes de utilizar sus mediciones para la localización del
robot.** Realiza las seis posiciones del acelerómetro antes de instalarla en
el vehículo, cuando todavía puedas orientar la placa con facilidad.

La aplicación funciona en el ordenador conectado por USB al ESP32-S3. Te guía
por siete capturas, comprueba su calidad y genera un perfil JSON. No hace falta
recompilar ni flashear; no envía comandos de actuación.

## 1. Preparación

- Alimenta la PCB por **5V_IN**: el USB nativo no alimenta la lógica con D9 DNP.
- Conecta el USB nativo y mantén los actuadores desconectados durante el banco.
- Cierra el monitor serie de ESP-IDF, diagnósticos y cualquier proceso ROS que
  esté usando ese puerto. Solo puede haber un consumidor USB.
- Busca una superficie firme y apoyos que permitan dejar la placa quieta en
  cada posición. Evita que los cables tiren de ella. No la sujetes con la mano
  durante las capturas ni apoyes los componentes de manera que puedan dañarse.
- Asigna una etiqueta permanente a esta unidad, por ejemplo `SALUS-V3-001`,
  y consérvala junto a sus archivos. La etiqueta la declara el operador;
  la herramienta no verifica automáticamente la identidad física del sensor.

Requisitos del ordenador: Python 3, `pyserial` y un navegador. No necesita
ESP-IDF, Node.js, acceso a Internet ni dependencias del frontend.

Desde la raíz de `salus-esp32s3-fw`, comprueba Python y abre la aplicación:

```bash
python3 -c 'import serial; print(serial.__version__)'
python3 tools/imu_calibration_app.py
```

Si el primer comando indica `No module named serial`, instala `pyserial` en
el entorno Python que utilizarás. Una opción aislada es:

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install pyserial
python3 tools/imu_calibration_app.py
```

El entorno virtual se prepara una vez; en usos posteriores basta con activarlo.

El navegador debería abrirse en **[http://127.0.0.1:8765](http://127.0.0.1:8765)**.
Si no lo hace, visita esa dirección manualmente. Mantén la terminal abierta;
para cerrar el servidor, pulsa **Ctrl+C** en ella. No abras el archivo HTML
manualmente: la interfaz necesita el servidor Python para acceder al USB.

## 2. Comprueba la conexión y la posición

En **Prepara la placa**, confirma:

- **Puerto USB persistente:** usa la identidad del ESP32-S3, no un puerto GNSS
  o BMS. Ingresá la ruta de tu unidad. Ejemplo de formato:

  ```text
  /dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_SERIAL_DE_LA_PLACA-if00
  ```

- **Etiqueta permanente de la placa:** usa la etiqueta que asignaste a esta unidad.

Pulsa **Comprobar lectura y posición**. Debes ver aceleración X/Y/Z y temperatura,
y el mensaje «Lectura recibida». Se obtiene una muestra puntual, no un flujo
continuo: vuelve a pulsar el botón después de cambiar la orientación.

La aceleración está en **m/s²**, sin corrección y en los ejes físicos del BMI088.
Los ejes no representan todavía adelante/lateral/arriba del vehículo. Con la
placa quieta, la gravedad debe aparecer principalmente en el eje que apunta
verticalmente, con valor próximo a +9,8 o −9,8.

## 3. Captura el giróscopo

Apoya la placa completamente quieta, en cualquier orientación. Mantén activada
la espera inicial de **60 segundos** salvo que ya esté caliente y estabilizada.
Esa espera ayuda, pero no garantiza equilibrio térmico.

Pulsa **Capturar giróscopo**. La aplicación muestra el calentamiento y luego
registra **10 segundos**. No muevas la placa durante la captura. Un movimiento
lento y constante puede confundirse con sesgo; la inmovilidad depende también
del operador, no solo de las comprobaciones estadísticas.

Si termina correctamente, aparece **✓ Captura válida** y se habilitan las seis
posiciones. Se ha aceptado la captura; el perfil completo se calcula al final.

## 4. Captura las seis posiciones del acelerómetro

Puedes hacerlas en cualquier orden. Para cada posición:

1. Orienta y apoya la placa.
2. Pulsa **Comprobar lectura y posición** y compara X/Y/Z con la tabla.
3. Ajusta la orientación si hace falta; deja que la placa quede quieta.
4. Pulsa **Capturar** en la tarjeta correspondiente y no la muevas durante
   los **10 segundos** de captura.
5. Espera **✓ Captura válida** antes de pasar a otra posición.

| Tarjeta | X aproximado | Y aproximado | Z aproximado |
| --- | ---: | ---: | ---: |
| X+ | +9,8 | 0 | 0 |
| X− | −9,8 | 0 | 0 |
| Y+ | 0 | +9,8 | 0 |
| Y− | 0 | −9,8 | 0 |
| Z+ | 0 | 0 | +9,8 |
| Z− | 0 | 0 | −9,8 |

Para ajustar la inclinación, no mires solo el eje principal: puede marcar 9,8
mientras otro todavía mide 1 m/s², y esa posición fallará al ajustar el conjunto.
Como guía de colocación busca los otros dos ejes dentro de **±0,15 m/s²**.
Es una ayuda de orientación, no un nuevo umbral de aceptación ni una garantía
de precisión. Comprueba la lectura después de apoyar la placa, sin sujetarla.

Las tarjetas muestran el promedio guardado X/Y/Z. Antes de generar el perfil,
avisan si los ejes secundarios se alejan de cero. Si falla el ajuste, la tarjeta
indicada se resalta y el mensaje explica qué ejes corregir y qué botón repetir;
las demás capturas se conservan.

Las cifras no tienen que ser exactas: el objetivo es corregir pequeñas
diferencias. Una inclinación excesiva, signo incorrecto, vibración o datos
inválidos hacen que la captura se rechace. Una captura aceptada individualmente
todavía puede requerir repetición si el ajuste final no encaja.

## 5. Valida y guarda el perfil completo

Con **7 de 7 capturas válidas**, pulsa **Validar y guardar perfil**.
La aplicación comprueba conjuntamente las seis posiciones y sus temperaturas,
calcula la corrección del acelerómetro e incorpora la del giróscopo.

El resultado correcto muestra **Perfil generado correctamente** y la ruta de
un archivo `full-<identificador>.json`. La calibración ha terminado cuando
aparece ese resultado, no solo cuando las capturas están marcadas como válidas.

Si falla, lee el consejo y despliega **Detalle técnico**. Repite las posiciones
indicadas y vuelve a pulsar **Validar y guardar perfil**.

## Si necesitas repetir o cancelar

| Mensaje o situación | Qué hacer |
| --- | --- |
| Movimiento o vibración | Apoya mejor la placa, evita tensión en los cables y repite ese paso. |
| Posición incorrecta o inclinación excesiva | Comprueba el signo y eje con una lectura puntual; ajusta y repite esa posición. |
| Temperatura cambiante | Deja estabilizar y repite la captura. Si difieren las temperaturas entre poses, repite las seis después de estabilizar. |
| Interrupción de datos o placa sin respuesta | Comprueba 5V_IN, USB y otros consumidores del puerto; repite el paso. |
| El ajuste final indica una posición | Revisa esa posición en el detalle, vuelve a capturarla y valida de nuevo. |
| Puerto ocupado o acceso denegado | Cierra otros lectores o revisa los permisos del dispositivo antes de reintentar. |
| `Address already in use` al iniciar | Puede haber otra instancia abierta; usa su pestaña o ciérrala antes de iniciar otra. |

**Repetir** guarda una captura nueva si pasa las comprobaciones y conserva los
archivos anteriores. Un intento fallido no sustituye una captura válida previa:
esta sigue marcada como válida y se utilizará al generar el perfil. Lee el
mensaje de la operación para distinguir ese caso.

Una nueva captura válida deja pendiente recalcular el perfil final, aunque
los perfiles ya escritos permanecen en disco. No hay botón para forzar la
aceptación de una captura que no pasó las comprobaciones.

**Cancelar operación** interrumpe la espera o captura en el siguiente punto de
control; una consulta USB puede tardar hasta 3 segundos. Cancelar no borra las
capturas válidas anteriores.

## Archivos, respaldo y aplicación posterior

La ruta de la sesión aparece al pie de la aplicación. Por defecto:

```text
calibrations/<fecha-UTC>-<identificador>/
  stationary-<identificador>.json
  x+-<identificador>.json
  ...
  full-<identificador>.json
```

Conserva **la carpeta completa**, asociada a la etiqueta física de la placa.
`calibrations/` está ignorada por Git: hacer commit o push del código **no
respalda estos archivos**. Cópialos por separado a tu respaldo y después a la
Jetson cuando se integre la IMU.

**El perfil se guarda en el ordenador, no en la PCB.** La aplicación no escribe
NVS ni cambia las mediciones originales. Para ver los datos corregidos, cierra
cualquier operación de la aplicación y ejecuta:

```bash
python3 tools/usb_diagnostics.py PUERTO --imu \
  --device-id SALUS-V3-001 \
  --calibration RUTA_AL_PERFIL_COMPLETO.json
```

Sustituye puerto, etiqueta y ruta por los de tu sesión. El adaptador ROS también
debe configurarse explícitamente con el perfil de esa placa: generarlo no hace
que los consumidores lo carguen automáticamente.

Refrescar el navegador conserva el progreso mientras el servidor siga abierto.
Cerrar y volver a ejecutar el proceso inicia una sesión nueva; no reanuda
capturas anteriores automáticamente. Los archivos existentes siguen disponibles
para las [herramientas CLI](migration/IMU_CALIBRATION.md).

El puerto y la etiqueta quedan fijados tras la primera captura válida. No
intercambies placas dentro de una sesión; reinicia el proceso para otra unidad.

## Cómo funciona y qué corrige

El navegador envía las acciones al servidor Python local. Una tarea de fondo
consulta snapshots IMU por USB y reutiliza los mismos validadores que la CLI.
La aplicación impide dos operaciones simultáneas; otros programas externos
al asistente también deben mantener libre ese puerto.

- **Giróscopo:** estima el sesgo de cada eje con el promedio de una captura
  estacionaria; al aplicar el perfil se resta ese sesgo.
- **Acelerómetro:** usa los pares positivo/negativo para estimar offset y escala
  por eje. Al aplicar el perfil corrige ambas cosas y **conserva la gravedad**.
- **Calidad:** comprueba muestras válidas, tiempos y secuencias, continuidad,
  saturación, dispersión, temperatura, orientación y ajuste final. Los límites
  y las fórmulas están en la [referencia técnica](migration/IMU_CALIBRATION.md).

No calcula rumbo absoluto, no sincroniza físicamente los sensores y no corrige
la orientación de montaje en el vehículo. Tampoco demuestra por sí sola que la
IMU pueda sustituir al Pixhawk: eso requiere integración y comparación física.

La calibración no se repite automáticamente en cada encendido. Las seis
posiciones se hacen antes de montar; el sesgo del giróscopo puede reajustarse
más adelante con el vehículo inmóvil, conservando el acelerómetro, mediante
el [procedimiento de reajuste](migration/IMU_CALIBRATION.md#reajustar-el-giróscopo-ya-instalado).
No hay compensación térmica automática ni garantía de que el perfil siga
siendo adecuado tras cambiar el sensor o sus condiciones de uso.

## Explorar ambos sensores en vivo

La sección **Explorar la IMU en vivo** permite mover y girar la placa mientras
observas aceleración y velocidad angular. Pulsa **Iniciar visor**; para liberar
el USB pulsa **Detener visor** (o Cancelar operación). No calibres mientras mueves
la placa: las capturas se habilitan cuando el visor se detiene.

Muestra aceleración XYZ en m/s², giro XYZ en rad/s, magnitudes, temperatura,
antigüedad de la muestra al generar el snapshot y cuentas crudas enteras.
Las gráficas separan ejes por color (X rojo, Y verde, Z azul), usan escala
vertical automática e historial acotado a 300 puntos, aproximadamente 15 s.
El servidor consulta nominalmente a 20 Hz; la interfaz se refresca cada 500 ms.
Esto es observación, no registro a la frecuencia interna de 400 Hz. Los tiempos
de acelerómetro y giróscopo siguen siendo independientes.

Al detenerse o fallar el enlace, las cifras quedan visibles pero se indica que
no son datos actuales. No se guardan capturas de calibración desde el visor ni
se escribe nada en la placa. Un fallo interrumpe el visor y permite reintentar.

Si acabas de generar un perfil, el visor puede usarlo directamente. En otra
sesión, cárgalo explícitamente al iniciar la aplicación:

```bash
python3 tools/imu_calibration_app.py --profile RUTA_AL_PERFIL_COMPLETO.json
```

Confirma en pantalla la misma etiqueta de placa que figura en ese perfil.
**Mostrar datos corregidos en gráficas** permite alternar las curvas y cifras
entre originales y calibradas; las cuentas crudas siempre permanecen originales.
La corrección solo se aplica en el ordenador. El ID de perfil aparece en el visor;
sin perfil el selector de correcciones está deshabilitado. Cargar un perfil no
recupera las siete capturas en la interfaz ni obliga a repetirlas: el perfil
existente ya puede usarse para observar. Las capturas originales siguen en disco.

Quieto, la magnitud de aceleración debe estar cerca de 9,8 m/s² (incluye gravedad)
y el giro cerca de cero. Girar la placa cambia los ejes de gravedad; no se
muestra orientación absoluta ni se elimina gravedad mediante una estimación
ficticia de actitud. La IMU **no mide directamente velocidad de desplazamiento**:
integrar aceleración acumula errores si no se estiman orientación, gravedad y
sesgos. El visor no presenta velocidad lineal, posición ni rumbo inventados.

## Opciones de arranque

```bash
# Sin abrir el navegador automáticamente
python3 tools/imu_calibration_app.py --no-browser

# Otro puerto HTTP local (no cambia el puerto USB de la placa)
python3 tools/imu_calibration_app.py --port 8766

# Guardar las sesiones bajo otra carpeta
python3 tools/imu_calibration_app.py --output /ruta/de/respaldo
```

El servidor solo escucha en `127.0.0.1`: úsalo desde el mismo ordenador y no
lo expongas a la red. No requiere Wi-Fi en el ESP32-S3. El firmware USB binario
no se interpreta con un monitor de texto; los símbolos extraños en ese monitor
no son una indicación de fallo de calibración.
