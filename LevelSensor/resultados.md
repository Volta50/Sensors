# Características estáticas — análisis inicial

Datos: `calibracion_Up.csv` (16 niveles), `calibracion_Down.csv` (15 niveles), 100 lecturas/nivel en 1 s.

| Especificación | Valor | Cómo se calculó |
|---|---|---|
| FSI | 0 – 15 cm (15 cm) | Rango de nivel medido |
| FSO | 238 mV (recta) · 228 mV medido (1244–1472 mV) | \|m\|·FSI sobre la recta; medido = máx − mín |
| Sensibilidad | -15.89 mV/cm (R² = 0.9641) | Pendiente del ajuste lineal con subida + bajada |
| No linealidad | ±35.8 mV = 15.0 % FSO | Máx. desviación respecto a la recta |
| Histéresis | 15.2 mV = 6.4 % FSO (≈ 0.95 cm) en h = 0 cm | máx \|V_sub − V_baj\| al mismo nivel |
| Precisión | σ = 14.7 mV (máx 20.2) → ±0.93 cm (1σ), ±1.86 cm (2σ) | Desv. estándar de las 100 lecturas por nivel (RMS) |
| Exactitud | error máx 2.25 cm = 15.0 % FSI | máx \|h_estimado − h_real\| usando la recta |
| Exactitud (curva cúbica) | error máx 2.12 cm = 14.2 % FSI | Igual, pero con V = p₃(h) invertida |
| Repetibilidad (estimada) | ±29.5 mV = ±1.86 cm (12.4 % FSO, 2σ) | Dispersión en el mismo punto; falta repetir ciclos |
| Resolución | ADC: 0.048 cm · 1 lectura: 1.86 cm · media de 100: 0.19 cm | LSB/S; 2σ/S; 2σ/(√100·S) |

Tramos no monótonos (la salida no baja al subir el nivel): bajada 0→1 cm
Sensibilidad local entre niveles consecutivos: mín -5.3 mV/cm, máx 35.2 mV/cm
