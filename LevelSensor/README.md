# Sensor de nivel

| Carpeta | Contenido |
|---|---|
| `firmware/` | Sketches de Arduino para el ESP32 (cada `.ino` va en una carpeta con su mismo nombre) |
| `scripts/` | Scripts de Python: adquisición, gráfica en vivo y análisis |
| `data/final/` | Datos de calibración usados en el datasheet (subida `Up` / bajada `Down`) |
| `data/pepe/` | Otra corrida de calibración |
| `data/pruebas/` | Corridas de prueba; aquí escriben por defecto los scripts de calibración |
| `resultados/` | `resultados.md` y `figuras/` (PDF + PNG) generados por `analisis_datasheet.py` |
| `docs/` | Indicaciones de la entrega |

## Uso

```
pip install pyserial numpy matplotlib

python scripts/stepper_calib.py          # calibración con motor paso a paso
python scripts/calibracion.py            # calibración moviendo el sensor a mano
python scripts/plot_calibracion.py       # gráfica en vivo (en otra terminal)
python scripts/analisis_datasheet.py     # especificaciones estáticas + figuras
```

Los scripts de calibración guardan cada corrida en
`data/pruebas/calibracion_<fecha>.csv` (+ `_crudo.csv`). Usa `--csv` para elegir
otro archivo. Las rutas por defecto dependen de la ubicación del script, no de la
carpeta desde donde se ejecuta.
