# Lab 2 MYOKI · Kalman con IMU (BMI160) y magnetómetro (MLX90393)

Código de las actividades de las **secciones 7 y 8** del enunciado: la ESP32
lee la BMI160 (y el MLX90393 si está conectado) por I2C, corre el filtro de
Kalman a 1 kHz y envía los datos por UART. Un puente en Python los publica en
ZeroMQ, donde se suscriben las gráficas, la grabación CSV y cualquier otro PC
de la red.

```
BMI160 ┐
       ├─I2C 400 kHz─► ESP32 (Kalman 1 kHz) ──UART 921600, binario 200 Hz──►
MLX90393┘
        puente.py ──ZeroMQ PUB tcp://*:5556──► ver_angulos.py, ver_PK.py, ver_avion.py
            ▲                              ├─► grabar.py → datos/AAAAMMDD_HHMMSS/
            └── comandos Q/R (tcp 5557) ◄──┴── sintonizar.py
```

## Archivos

| Archivo | Qué hace |
|---|---|
| `firmware/myoki_imu_kf/myoki_imu_kf.ino` | Programa de la ESP32: I2C, calibración, bucle a 1 kHz, tramas UART |
| `firmware/myoki_imu_kf/kalman_myoki.h` | El filtro: F, G, H, Q, R, predicción y corrección |
| `firmware/escaner_i2c/escaner_i2c.ino` | Escáner I2C (actividad de la sección 6) |

Scripts de `python/` (todos se corren sin argumentos; `-h` muestra las opciones):

| Para qué | Script | Qué hace |
|---|---|---|
| Arrancar | `iniciar.py` | Puente + ventanas con un solo comando (simulador si no hay placa) |
| | `puente.py` | UART → ZeroMQ. Encuentra solo el puerto de la ESP32 |
| | `simulador.py` | Reemplaza a la placa para probar sin hardware |
| Ver en vivo | `ver_angulos.py` | φ, θ, ψ de las mismas cinco estimaciones, en el tiempo |
| | `ver_PK.py` | Evolución de la diagonal de **P** y de **K** |
| | `ver_avion.py` | Un avión de papel 3D por estimación: sólo acc, sólo gyro, sólo mag, Kalman acc + gyro y Kalman completo |
| | `sintonizar.py` | Sliders para cambiar **Q** y **R** en vivo |
| Grabar | `grabar.py` | Guarda todos los tópicos en CSV |
| Analizar | `reposo.py` | Graba con la IMU quieta y calcula **R**, Allan e histograma (ofrece escribir R en el firmware) |
| | `calibrar_mag.py` | Calibración de hierro duro y suave (ofrece escribirla en el firmware) |
| Común | `myoki/` | Protocolo, red, puerto serie, rutas, lectura/escritura del firmware, modelo del avión |

Los valores de Q, R y la calibración viven **sólo en el firmware**: el
sintonizador y el simulador los leen de ahí, y `reposo.py` y
`calibrar_mag.py` los pueden escribir (preguntan antes). Después de escribir
hay que volver a cargar el firmware.

Los análisis usan solos la **última grabación** de `datos/`; para otra, se pasa
su nombre: `python reposo.py 20261208_180733`.

---

## Paso 1. Conexiones

| BMI160 | ESP32 DevKit V1 |
|---|---|
| VIN / 3V3 | 3V3 |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |
| SAO (SDO) | GND → dirección 0x68 |

Casi todos los módulos BMI160 ya traen las resistencias de pull-up en SDA/SCL.

## Paso 2. Escáner I2C

Cargue `escaner_i2c.ino` y abra el monitor serie a 115200. Debe aparecer
`dispositivo en 0x68` (y `0x0C` si está el magnetómetro). Si sale 0x69,
cambie `BMI160_ADDR` en el firmware.

## Paso 3. Cargar el firmware

1. En Arduino IDE, instale el soporte de placas **esp32 de Espressif** (Gestor de placas).
2. Abra `firmware/myoki_imu_kf/myoki_imu_kf.ino` (el `.h` tiene que estar en la misma carpeta).
3. Placa: *ESP32 Dev Module*. Cargue. (Cierre antes el puente: ocupa el puerto.)

No hace falta ninguna librería externa: se habla con los sensores registro por
registro, con los valores de las hojas de datos (están comentados en el código).

> **Sin Python:** ponga `#define MODO_TEXTO 1` y abra el **Serial Plotter** a
> 115200. Para el uso normal, vuelva a ponerlo en 0.

## Paso 4. Instalar lo de Python

```bash
cd python
pip install -r requirements.txt
```

Sin la placa: `python iniciar.py sim` (simulador + gráfica).

## Paso 5. Ejecutar

```bash
python iniciar.py              # puente + ver_angulos
python iniciar.py pk qr        # además ver_PK y sintonizar
python iniciar.py avion        # además los aviones 3D
python iniciar.py todo         # todas las ventanas
```

O cada programa en su terminal: `python puente.py`, `python ver_angulos.py`,
etc. El puente encuentra solo la ESP32 (conversor CP210x, CH340, ...); si hay
dos placas conectadas, se le da el puerto: `python puente.py COM7`. Si se
desconecta el cable, el puente espera y se vuelve a conectar solo.

Al abrir el puerto, la ESP32 se reinicia. **Deje la IMU quieta los primeros
2 s**, porque en ese tiempo mide el sesgo del giróscopo y los ángulos
iniciales. El puente imprime esos mensajes (`[esp32] # ...`) y luego, cada 2 s,
algo como:

```
[puente] 200.0 tramas/s | malas 0 | perdidas 0 | lazo 420 us | overruns 0 | err I2C 0 | mag  50/s | φ= 0.52° θ=-1.10° ψ= 23.03°
```

* `lazo` es lo que tarda una iteración (lectura I2C + Kalman). Tiene que ser bastante menor que 1000 µs.
* `overruns` tiene que quedarse en 0. Si sube, se está incumpliendo el Δt constante.

**Desde otro PC de la red:** `python ver_angulos.py --host <IP del PC del puente>`
(si no conecta, permita los puertos 5556 y 5557 en el firewall).

## Paso 6. Verificar el montaje de los ejes (¡importante!)

El firmware supone que la placa va **boca arriba con la flecha x hacia la
derecha y la flecha y hacia adelante** (nuestro montaje). Eso da el marco NED
del enunciado con `x_b = y_s`, `y_b = x_s`, `z_b = −z_s` (matriz `C_BS`).
Compruébelo así, con `ver_angulos.py`:

1. Sobre la mesa: φ ≈ 0, θ ≈ 0, y `imu/raw` muestra `az ≈ −1 g`. En {b} z apunta hacia abajo y el acelerómetro mide la fuerza específica, que en reposo apunta hacia arriba.
2. Levante la **nariz** (+x): θ tiene que **aumentar** en las tres curvas (Kalman, giróscopo y acelerómetro).
3. Baje el **lado derecho** (+y): φ tiene que **aumentar** en las tres curvas.
4. Gire en sentido horario visto desde arriba: ψ tiene que **aumentar**.

Si una curva va al revés que las demás, el montaje no es el supuesto: cambie
los signos de `C_BS`. Lo importante es que giróscopo y acelerómetro coincidan.

## Paso 7. Medir R (actividad de la sección 5.1)

```bash
python reposo.py               # IMU quieta sobre la mesa: graba 60 s y analiza
python reposo.py ultima        # vuelve a analizar la última grabación
```

Imprime la varianza de φ_acc, θ_acc y ψ_mag, la compara con la del firmware y
pregunta si la escribe ahí. También guarda la desviación de Allan
(`fig_allan`) y el histograma (`fig_histograma_acc`) en la carpeta de la grabación. Al final de cada `#define` queda anotada la
grabación de donde salió. Si cambia `C_BS`, vuelva a medir: al intercambiar
ejes también se intercambian r_φ y r_θ.

La memoria usa la grabación `20261208_001422` (118 s): r_φ = 1,987e-5 y
r_θ = 1,785e-5 rad². Sus figuras de Allan e histograma se rehacen en `lab_docs/images` con
`python reposo.py 20261208_001422`.

## Paso 7b. Sintonizar Q y R en vivo

```bash
python iniciar.py qr           # o: python sintonizar.py con el puente corriendo
```

Los sliders arrancan en los valores del firmware y van en escala logarítmica.
Al moverlo, el puente envía a la ESP32 `Q <q_eta> <q_b> <q_psi>` o
`R <r_phi> <r_theta> <r_psi>` por el UART, y la ESP32 responde con los valores
que quedó usando (línea `# CFG ...`, tópico `cfg/kf`; `grabar.py` lo guarda en
`cfg_kf.csv` con el instante del cambio). Sólo cambia Q o R: x̂ y P siguen
desde donde estaban.

* Subir q_η o bajar r: el Kalman sigue más a la medición (más rápido, más ruidoso).
* Bajar q_η o subir r: confía más en el giróscopo (más suave, tarda más en corregir).
* Lo que cuenta es la relación q_η / r.
* q_ψ (Q[2][2]) va aparte de q_η: el error del modelo T ≈ I al girar con la
  placa inclinada se nota sobre todo en ψ, que sólo corrige el magnetómetro.

Los cambios se pierden al reiniciar la ESP32: cuando encuentre buenos valores,
escríbalos en los `#define` del firmware.

## Paso 8. Los tres experimentos

Grabe con `grabar.py` mientras ve `ver_angulos.py`:

1. **Reposo varios minutos:** la curva de sólo giróscopo deriva, la de sólo acelerómetro es ruidosa sin deriva y la del Kalman queda quieta y limpia en φ y θ. Sin magnetómetro, ψ deriva en el Kalman **y** en el giróscopo (ψ y b_ψ no son observables).
2. **Rotaciones lentas:** las tres estimaciones coinciden en φ y θ.
3. **Movimientos bruscos / agitar sin rotar:** el acelerómetro se dispara porque ve la aceleración lineal. El Kalman lo sigue más o menos según la relación entre Q y R.

En `ver_PK.py` se ve que P_φφ, P_θθ y K convergen en pocos segundos.

---

## Parte 2: magnetómetro MLX90393 (sección 8)

El mismo firmware lee el MLX90393 si lo encuentra en el bus I2C. Si no está,
sigue funcionando sólo con la IMU.

### Paso 9. Conexión

| MLX90393 | ESP32 DevKit V1 |
|---|---|
| VIN / 3V3 | 3V3 |
| GND | GND |
| SDA | GPIO21 (mismo bus que la BMI160) |
| SCL | GPIO22 |
| A0, A1 | GND → dirección 0x0C |

Al arrancar, el puente imprime `# MLX90393 OK` y `# psi0 = ...`. Aleje el
magnetómetro de cables con corriente, del USB y de piezas metálicas.

### Paso 10. Ejes del magnetómetro

El MLX90393 va montado con los ejes orientados igual que la BMI160, pero sus
ejes no coinciden con los que marca el módulo. `C_MS` es `x_b = −y_m`,
`y_b = −x_m`, `z_b = +z_m`:

* x e y: con `C_MS = C_BS` el norte quedaba a 180° del de la brújula.
* z: con `z_b = −z_m` el campo en reposo salía unos 30° hacia **arriba**; en
  Colombia apunta unos 30° hacia **abajo**. `reposo.py` revisa esto solo
  (imprime la inclinación del campo). Un z al revés no se nota con la placa
  plana, pero con 20° de inclinación ψ_mag se equivoca hasta 21°.

Para comprobarlo, con la IMU plana y ya calibrado:

1. Gire despacio en sentido horario visto desde arriba: ψ_mag (curva "Sólo
   magnetómetro" en `ver_angulos.py`) tiene que **aumentar**, igual que ψ del
   giróscopo.
2. Apunte el frente de la placa hacia el norte (brújula del celular): ψ_mag ≈ 0.
3. Incline la placa unos 30° sin girarla: ψ_mag casi no debe cambiar.

Sin calibrar, la prueba no sirve: el hierro duro desplaza la lectura más que
el propio campo terrestre y ψ_mag sólo oscila.

### Paso 11. Calibrar (hierro duro y suave)

```bash
python calibrar_mag.py         # graba 60 s; "calibrar_mag.py 90" para 90 s
```

Mientras graba, gire el sensor despacio en **todas** las direcciones (boca
arriba, de lado, boca abajo). Muestra la nube antes/después (también la guarda
en `lab_docs/images/fig_mag_calibracion.pdf`) y pregunta si escribe
`MAG_OFFSET` y `MAG_ESCALA` en el firmware.

La nube se guarda en `datos/mag_calib_*.csv` junto con el `C_MS` con que se
grabó: si después cambia `C_MS`, el script avisa que hay que volver a calibrar.

Sin la placa: `python simulador.py calibracion` y luego `python calibrar_mag.py`.

### Paso 12. Medir r_ψ y la declinación

* Con todo quieto, `python reposo.py`: también da r_ψ.
* Busque la declinación magnética de su ciudad en el calculador de la NOAA y
  póngala en `DECLINACION_DEG` (0 = rumbo respecto al norte magnético).
* r_ψ también se puede ajustar en vivo con `sintonizar.py`.

### Paso 13. Experimentos con el magnetómetro

1. **Reposo varios minutos:** ahora ψ del Kalman ya no deriva; la del giróscopo sí.
   En `ver_PK.py`, P_ψψ deja de crecer y K[ψ, ψ_mag] es distinta de 0.
2. **Compensación de inclinación:** compare ψ_mag con el sensor plano y
   inclinado 30°.
3. **Perturbación:** acerque un objeto metálico o un imán: ψ_mag se desvía y el
   Kalman completo lo sigue según r_ψ (más r_ψ, menos lo sigue).

### Cómo entra el magnetómetro en el filtro

* Se lee a 50 Hz (1 de cada 20 pasos): en un paso se inicia la medición y 19 ms
  después se lee el resultado, para no bloquear el bucle de 1 kHz.
* ψ_mag se calcula con (23)–(25), usando φ y θ ya estimados por el Kalman.
* En los pasos con dato del magnetómetro, z_k = [φ_acc θ_acc ψ_mag]ᵀ y H tiene
  3 filas; en los demás, z_k = [φ_acc θ_acc]ᵀ y H tiene 2 filas (como en la
  parte 1). R se toma del mismo tamaño: diag(r_φ, r_θ) o diag(r_φ, r_θ, r_ψ).
* La innovación de ψ se envuelve a (−π, π].
* Para comparar, la ESP32 corre en paralelo un segundo Kalman igual pero sin
  magnetómetro (siempre H de 2 filas), con la misma Q y R. Sale en el tópico
  `est/imu` ("Kalman acc + gyro"): su ψ deriva y la del Kalman completo no.

---

## Cómo está hecho el filtro (resumen con la notación del enunciado)

* Estado (17): **x** = [φ θ ψ b_φ b_θ b_ψ]ᵀ. Entrada: **u**_k = **ω**_b (giróscopo, ya en {b}).
* Modelo (15)–(16), con T(φ,θ) ≈ I:
  **x**_{k+1} = F **x**_k + G **u**_k + **w**_p,k, con **w**_p = [**w**_η ; **w**_b]

  ```
  F = [ I  −Δt·I ]      G = [ Δt·I ]      Δt = 1 ms
      [ 0    I   ]          [  0   ]
  ```
* Observación (21)–(22): **z**_k = [φ_acc θ_acc]ᵀ con (19)–(20) aplicadas a
  **g**_b = −**f**_b, y H = [[1 0 0 0 0 0],[0 1 0 0 0 0]]; con dato del
  magnetómetro se agrega ψ_mag y la fila [0 0 1 0 0 0].
* **Q** = diag(2.7e-9, 2.7e-9, 2e-7, 5e-12, 5e-12, 5e-12) (varianzas por paso: rad² y (rad/s)²).
* **R** = diag(r_φ, r_θ, r_ψ), medida con `reposo.py` (valores en el firmware).
* Condición inicial: φ₀, θ₀ del acelerómetro promediado 2 s; ψ₀ del
  magnetómetro (0 si no hay); **b**₀ = promedio del giróscopo en esos 2 s.

Cada línea de `kalman_myoki.h` corresponde a una ecuación del recuadro
"Ecuaciones del filtro de Kalman discreto". Hay dos detalles numéricos que no
cambian la teoría: las innovaciones de ángulo se envuelven a (−π, π], y P se
re-simetriza después de la corrección porque en float de 32 bits pierde
simetría poco a poco.

## Decisiones que conviene justificar en la memoria

* **UART:** el filtro corre a 1 kHz y se envía 1 de cada 5 muestras, en binario (212 B por trama, 200 Hz, unos 424 kbit/s a 921 600 baudios). A 1 kHz serían 2,1 Mbit/s y no caben. `DECIMACION` se cambia en el firmware.
* **ODR de 1600 Hz:** la BMI160 no tiene un ODR de 1000 Hz. Con 1600 Hz cada lectura a 1 kHz encuentra un dato nuevo.
* **Rangos ±4 g y ±1000 °/s:** son holgados para los movimientos bruscos. Con un rango menor hay más resolución pero el sensor se satura antes.
* **Δt constante:** se usa una espera activa sobre `micros()` y se cuentan los `overruns`. Si una iteración se pasa de 1 ms, el reloj se re-sincroniza en vez de hacer una ráfaga de iteraciones para recuperar el tiempo.
