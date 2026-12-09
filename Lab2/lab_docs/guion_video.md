# Guion del video — Lab 2 MYOKI, parte 1 (solo IMU)

Duración objetivo: 3 min. Basado en la sección 7 del enunciado.

## 1. Antes de grabar (sin cámara)

```
Cargar firmware ──► Lanzar puente ──► Comprobar consola ──► Abrir ventanas ──► Ensayar 1 vez
```

1. Cargar el firmware en la ESP32 (R medida, montaje corregido, comandos Q/R).
2. `python iniciar.py todo` (puente + todas las ventanas; el puerto se detecta solo) y dejar la IMU quieta los primeros 2 s (calibración).
3. En la consola del puente: unas 200 tramas/s, `malas 0`, `overruns 0` y la línea `# CFG` con Q y R.
4. Acomodar en una sola pantalla:
   - `ver_angulos.py` (grande)
   - `ver_PK.py`
   - `sintonizar.py`
   - opcional: `ver_avion.py`, los cinco aviones de papel (`python iniciar.py avion`)
5. Opcional: otro PC listo con `python ver_angulos.py --host <IP>`.
6. Dejar corriendo `python grabar.py` en otra terminal para tener los datos.
7. Ensayar una vez con cronómetro.

## 2. Guion (≈ 3 min)

```
 0:00 ─┬─ Hardware y arquitectura
 0:20 ─┼─ Arranque y calibración
 0:35 ─┼─ Exp. 1: reposo (deriva)
 1:05 ─┼─ Exp. 2: rotaciones lentas
 1:35 ─┼─ Exp. 3: movimientos bruscos
 2:05 ─┼─ P y K convergen
 2:25 ─┼─ Cambiar Q y R en vivo
 2:50 ─┴─ Otro PC suscrito + cierre
```

| Tramo | Qué mostrar | Qué decir |
|---|---|---|
| Hardware | ESP32 + BMI160 por I2C, cable USB | La ESP32 corre el Kalman a 1 kHz y envía 1 de cada 5 muestras por UART; un puente en Python lo publica en ZeroMQ. |
| Arranque | Consola del puente: calibración, `# CFG`, 200 tramas/s | En los primeros 2 s con la IMU quieta se mide el sesgo del giróscopo y los ángulos iniciales. |
| Reposo | IMU quieta ~30 s en el graficador | El giróscopo deriva, el acelerómetro es ruidoso y el Kalman queda quieto y limpio. ψ deriva porque sin magnetómetro no es observable. |
| Rotaciones lentas | Inclinar en roll y luego en pitch, despacio | Las tres estimaciones coinciden en φ y θ. |
| Movimientos bruscos | Agitar sin rotar (deslizar la placa sobre la mesa) | El acelerómetro se dispara por la aceleración lineal; el Kalman casi no se mueve porque confía en el giróscopo a corto plazo. |
| P y K | `ver_PK.py` | P y K de φ y θ convergen en pocos segundos; P de ψ crece sin parar y su ganancia es 0. |
| Q y R en vivo | Subir r con el slider y agitar; bajar r y agitar | Con R grande el filtro ignora el acelerómetro; con R pequeña lo sigue y se vuelve ruidoso. Lo que importa es la relación Q/R. |
| Otro PC + cierre | Laptop con las mismas curvas | Cualquier PC de la red puede suscribirse. |

## 3. Consejos

- Antes del tramo de Q y R, pulsar "Valores del firmware" para partir de un punto conocido.
- Movimientos lentos y claros en el experimento 2; en el 3, agitar sin girar.
- Si el video pasa de 3 min, recortar primero el tramo del otro PC. Los tres experimentos y P/K son lo que pide el enunciado.
- Cuando se haga la sección 8 (magnetómetro), agregar un tramo mostrando que ψ ya no deriva.
