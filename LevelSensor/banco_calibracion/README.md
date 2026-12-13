# Banco de calibración del sensor de nivel con paso a paso (modo manual)

Adaptado del banco del MLX90393 (`StrideSensor/banco_calibracion`). El motor mueve el sensor
(o el recipiente) y la posición del carro se guarda como **nivel en cm**. Por ahora es
**manual**: cada movimiento y cada ráfaga los pides tú. No hay barridos automáticos.

- `firmware/LevelSensor_Stepper/LevelSensor_Stepper.ino`: ADC (GPIO34) y motor en un mismo sketch.
- `python/calibracion_banco.py`: consola interactiva. Guarda el CSV **en el mismo formato que
  `calibracion.py`** y abre `../plot_calibracion.py` para verlo en vivo. El CSV también sirve
  para `analisis_datasheet.py`.

> El firmware compila (esp32 core) y la consola se probó contra un ESP32 simulado; falta probarlo en hardware.

## Conexión

| Elemento | ESP32 |
|---|---|
| Salida del sensor | GPIO34 (máx. 3.3 V) |
| DRV8825 STEP / DIR | GPIO19 / GPIO18 |
| DRV8825 EN | GND (o un GPIO en `PIN_EN`) |

RESET+SLEEP a 5 V, 100 µF en VMOT, Vref = 0.35 V, GND común. **No conectar/desconectar el motor con VMOT encendido.**

Tornillo de 8 mm/vuelta → 250 pasos/cm a paso completo (0.004 cm/paso).

## Por defecto

| Parámetro | Valor | Comando |
|---|---|---|
| Ráfaga | 100 muestras cada 10 ms (1 s) | `n`, `dt` |
| Asentamiento tras mover | 5000 ms (que se calme el agua) | `w` |
| Holgura | 0 cm (off). Con `b>0` la llegada a cada punto es siempre subiendo | `b` |
| Límites blandos | 0 … 16 cm | `lim` |

## Uso

```
cd banco_calibracion/python
python calibracion_banco.py --port COM5                       # datos/calib_<fecha>.csv
python calibracion_banco.py --port COM5 --csv ../../calibracion_Up.csv
```

1. `m 1` debe **subir** el nivel. Si lo baja, cambia `DIR_POSITIVE` a `LOW` en el sketch.
2. Lleva el carro al nivel de referencia y fija el cero con `z` (o `z 3` si estás en 3 cm).
3. Mide punto a punto: `s` (aquí), `m 1` (sube 1 cm y mide), `g 7.5` (va a 7.5 cm y mide).
   Para la bajada, guarda en otro CSV (`--csv ..._Down.csv`) y usa `m -1`.
4. `list`, `undo` y `fit [grado]` funcionan igual que en `calibracion.py`. Con `live 10` ves el
   voltaje en vivo y con `raw <texto>` mandas un comando tal cual al ESP32.

Para mirar CSV ya guardados: `python ../../plot_calibracion.py datos/calib_X.csv`.

## Protocolo (115200 baudios)

`m,<dx_cm>` `g,<x_cm>` `s` `z[,cm]` `p` `i` `n,<N>` `dt,<ms>` `w,<ms>` `b,<cm>`
`lim,<min>,<max>|on|off` `e,<0|1>` `c[,0|1]` `h`. Las respuestas están en la cabecera del `.ino`.
