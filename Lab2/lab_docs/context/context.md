Contexto: Lab 2 "MYOKI", Sensores y Actuadores 2026-II, UNAL. Usuario: Tiago (escribe en español; explicar paso a paso y despacio). Usar SIEMPRE la notación exacta del enunciado lab2-myoki.pdf (w_p, w_η, w_b, Q, F, G, H, R); no inventar símbolos.

Objetivo: filtro de Kalman para orientación con IMU BMI160 (giróscopo + acelerómetro, I2C 0x68) en ESP32 DevKit V1 (SDA=21, SCL=22). Parte 1 solo IMU; luego magnetómetro GY-271 para ψ (sección 8). El Kalman corre a 1 kHz (Δt = 1 ms) en la ESP32 y manda datos por UART a un puente Python que publica en ZeroMQ (tcp://*:5556; tópicos imu/raw, est/kf, est/gyro, est/acc, diag/kf).

Entregables: video de 3 min, sustentación oral y memoria de diseño (F, G, H, justificación de Q y R). Las actividades en verde no se califican.

Lo que ya está resuelto:
- Cinemática: η̇ = T(φ,θ)·ω_b, con E = [1,0,−sθ; 0,cφ,sφcθ; 0,−sφ,cφcθ] y T = E⁻¹ (det = cosθ, gimbal lock en θ = ±90°). T no depende de ψ.
- Error de usar T ≈ I con ω = [1,1,1]: 17,6 % a 10° y 48,3 % a 30° (peor caso 24,6 % y 72 %). Las figuras están en error-T-identidad/ (PNG 300 dpi y PDF).
- Estado x = [φ θ ψ b_φ b_θ b_ψ], entrada u_k = ω medida por el giróscopo.
  F = [I₃, −Δt·I₃; 0₃, I₃], G = [Δt·I₃; 0₃].
- Q = diag(2e-8 rad² ×3, 5e-12 (rad/s)² ×3). En los ángulos domina el error de modelo de T ≈ I (se supuso ±15° y 30°/s); el ARW del giróscopo (0,007 °/s/√Hz → ~1,5e-11) es despreciable. q_b sale del TCO de 0,05 °/s/K, suponiendo 2 K en 10 min (la hoja de datos no trae Allan). ODR del giróscopo: 1600 Hz (no hay opción de 1 kHz). Referencias de la hoja de datos: Tabla 3, pp. 9–10; tabla de BW del giróscopo, p. 21.
- Medición con el acelerómetro: φ = atan2(a_y, a_z), θ = atan2(−a_x, √(a_y²+a_z²)) (ecs. 18–20). ψ no es observable con solo la IMU. La BMI160 lee +1g en Z boca arriba (g_b = −f_b). Falta verificar el montaje de los ejes.
- R provisional: 2,7e-5 rad² (5,2 mg RMS, Tabla 13). Reemplazar por la que dé analizar_R.py con 60 s de IMU quieta.
- Código: codigo-parte1-imu.zip (firmware .ino + kalman_myoki.h, puente UART→ZMQ, graficadores, visualizador 3D del águila en pyqtgraph, simulador). Todavía no se ha compilado en la placa.

Archivos fuente: lab2-myoki.pdf (enunciado) y bst-bmi160-ds000.pdf (hoja de datos).