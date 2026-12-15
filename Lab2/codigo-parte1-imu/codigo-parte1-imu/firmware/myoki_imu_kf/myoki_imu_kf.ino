// =============================================================================
//  Lab 2 MYOKI — Filtro de Kalman con IMU (BMI160) y magnetómetro (MLX90393)
//  Placa: ESP32 DevKit V1   ·   I2C: SDA = GPIO21, SCL = GPIO22, 400 kHz
//  BMI160 en 0x68 (pin SAO a GND; si está a VCC es 0x69). CHIP_ID = 0xD1.
//  MLX90393 en 0x0C (A0 = A1 = 0), en el MISMO bus I2C. Si no se encuentra,
//  el programa sigue funcionando sólo con la IMU (como en la parte 1).
// -----------------------------------------------------------------------------
//  Qué hace, en orden (coincide con el diagrama de flujo del laboratorio):
//    1. Inicializa I2C y la BMI160 (reset, modo normal, ODR, rangos).
//    2. Calibra 2 s con la IMU QUIETA: sesgo inicial del giróscopo y φ, θ
//       iniciales desde el acelerómetro → condición inicial x̂_0.
//    3. Bucle a periodo constante Δt = 1 ms (f_s = 1 kHz):
//         a) lee los 12 bytes de giróscopo + acelerómetro por I2C,
//         b) pasa las lecturas al marco del cuerpo (NED),
//         c) PREDICCIÓN con u_k = ω_b,
//         d) cada 20 ms lee el magnetómetro y calcula ψ_mag con (23)–(25),
//         e) construye z_k = [φ_acc θ_acc] (o [φ_acc θ_acc ψ_mag] si hay dato
//            nuevo del magnetómetro) y hace la CORRECCIÓN con la H que toca,
//         f) calcula también las estimaciones de un solo sensor y el
//            Kalman sin magnetómetro (sólo acc + gyro), para comparar,
//         g) cada DECIMACION muestras envía una trama binaria por UART.
//
//  UART: el filtro corre a 1 kHz pero se envía 1 de cada 5 muestras (200 Hz)
//  en binario: 212 B × 200 Hz × 10 bit/B ≈ 424 kbit/s, cómodo a 921 600 baudios.
//  (A 1 kHz serían 2,1 Mbit/s: no cabe. Ver recuadro "Ojo con el ancho de
//  banda del UART" del enunciado.)
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include "kalman_myoki.h"

// ------------------------------ Configuración --------------------------------
#define PIN_SDA          21
#define PIN_SCL          22
#define I2C_HZ           400000
#define BMI160_ADDR      0x68
#define BAUDIOS          921600

#define FS_HZ            1000                 // f_s del filtro
#define PERIODO_US       (1000000 / FS_HZ)    // Δt en microsegundos
#define DT               (1.0f / FS_HZ)       // Δt en segundos
#define DECIMACION       5                    // enviar 1 de cada 5 → 200 Hz
#define N_CALIB          2000                 // muestras de calibración (2 s)

// 0 = tramas binarias para el puente Python (uso normal)
// 1 = texto para el Serial Plotter de Arduino (depurar sin Python, 115200 bd)
#define MODO_TEXTO       0

// Restar a la estimación "sólo giróscopo" el sesgo medido al arrancar.
// Ponga 0 para ver la deriva con el giróscopo totalmente crudo.
#define GYRO_SOLO_RESTA_SESGO 1

// Modelo de predicción del Kalman:
// 0 = el del enunciado, η_{k+1} = η_k + Δt (ω − b)  (T ≈ I; sólo vale casi plano)
// 1 = cinemática completa η̇ = T(φ, θ)(ω − b) (EKF, kf_predecir_T): no deriva
//     al girar con la placa inclinada. Ver kalman_myoki.h.
#define MODELO_T_COMPLETA 0

// ------------------- Matrices de covarianza Q y R ---------------------------
// Q = diag(q_η, q_η, q_ψ, q_b, q_b, q_b): varianzas POR PASO (Δt = 1 ms) de
// w_η (error del modelo T ≈ I e integración) y de w_b (caminata del sesgo).
// Valores propuestos en la memoria de diseño (±15°, 30 °/s; TCO del sesgo).
// Ruido del giróscopo medido en reposo (118 s): σ ≈ 0,16–0,21 °/s por eje →
// (σ·Δt)² ≈ 1e-11 rad² por paso, despreciable frente a Q_ETA (lo confirma).
// Son los valores de arranque: se pueden cambiar en vivo con sintonizar.py.
// q_η: 2e-8 es el peor caso (15° y 30 °/s sostenidos). En operación el
// error de T ≈ I es menor y con 2e-8 se colaba el ruido del acelerómetro; se
// bajó a 2,7e-9 al sintonizar (σ_η = 5,2e-5 rad/paso ≈ e·|ω|·Δt con
// e·|ω| ≈ 3 °/s; τ del filtro ≈ 86 ms en vez de 32 ms).
#define Q_ETA            2.7e-9f    // [rad²]  (φ y θ)
// q_ψ > q_η: el error del modelo T ≈ I es mucho mayor en ψ que en φ, θ al
// girar con la placa inclinada (ψ̇ = (q sφ + r cφ)/cθ ≠ r), y φ, θ los corrige
// el acelerómetro a 1 kHz mientras ψ sólo el magnetómetro a 50 Hz. Con 2e-7 (antes 2e-8)
// el error ψ_kf − ψ_mag bajó de 10,9° a 5,1° rms en datos/20261209_013527
// (filtro reproducido sobre la grabación), a cambio de algo más de ruido.
#define Q_PSI            2e-7f      // [rad²]  (ψ)
#define Q_B             5e-12f     // [(rad/s)²]
// R = diag(r_φ, r_θ, r_ψ): varianza de φ_acc, θ_acc y ψ_mag medida con la IMU
// quieta (python reposo.py, que graba, analiza y puede escribirlas
// aquí; al final de cada línea queda la grabación de donde salieron).
// Correlación entre φ_acc y θ_acc baja → R diagonal. (Hoja de datos: 2,7e-5.)
#define R_PHI            1.984e-05f  // [rad²] datos/20261209_003407
#define R_THETA          1.810e-05f  // [rad²] datos/20261209_003407
#define R_PSI            7.475e-04f  // [rad²] datos/20261209_003407

// Validación del acelerómetro (R adaptativa). φ_acc, θ_acc sólo valen si el
// acelerómetro mide sólo la gravedad. Con movimiento (aceleración lineal,
// centrípeta) |f| se aleja de su valor en reposo y esas mediciones están
// sesgadas: si se usan con la R de reposo arrastran φ, θ y, peor, los SESGOS
// b, que luego tardan minutos en volver (en datos/20261209_014925 el Kalman
// tenía b ≈ −7…−10 °/s con un sesgo real de ≈ −1…0 °/s). En cada paso:
//     R_φ,θ ← R_φ,θ · (1 + ACC_GANANCIA · (e / ACC_TOL)²),   e = | |f|/|f0| − 1 |
// con |f0| la norma medida en la calibración del arranque (así no depende de
// la escala del acelerómetro, que aún no está calibrada: mide ≈ 0,88 g).
// Reproducido sobre esa grabación: b queda en su valor real y ψ_kf − ψ_mag
// baja de 12,3° a 5,3° rms. 0 = desactivada (R fija, como en el enunciado).
#define VALIDAR_ACEL     1
#define ACC_TOL          0.05f      // desviación relativa de |f| "de referencia"
#define ACC_GANANCIA     100.0f     // con e = ACC_TOL, R crece 101 veces

// --------------------- Montaje: marco sensor → cuerpo -----------------------
// La BMI160 entrega sus datos en su marco {s} (ejes impresos en la placa).
// El enunciado usa el marco del cuerpo {b} en convención NED: x_b adelante,
// y_b a la derecha, z_b hacia ABAJO. En nuestro montaje la placa va boca
// arriba con la flecha x hacia la DERECHA y la flecha y hacia ADELANTE
// (z_s hacia arriba). Entonces:
//     x_b (adelante) = y_s,   y_b (derecha) = x_s,   z_b (abajo) = −z_s.
// (Con la flecha x hacia adelante sería x_b = x_s, y_b = −y_s, z_b = −z_s.)
// La MISMA matriz C_bs se aplica al acelerómetro y al giróscopo.
// OJO: C_bs debe ser una ROTACIÓN (det = +1). Si se invierte un solo eje
// (det = −1) es una reflexión: el acelerómetro (vector) y el giróscopo
// (pseudovector, ω) quedan girando en sentidos OPUESTOS. Para cambiar el
// signo de un eje hay que cambiar también el de otro.
const float C_BS[3][3] = {
  {  0,  1,  0 },
  {  1,  0,  0 },
  {  0,  0, -1 },
};

// ------------------------- Magnetómetro MLX90393 ---------------------------
#define USAR_MAG         1          // 0 = ignorar el magnetómetro (parte 1)
#define MLX_ADDR         0x0C
#define MAG_DIV          20         // se lee 1 de cada 20 muestras → 50 Hz
#define FASE_MAG_SM      3          // iteración (k % MAG_DIV) en que se inicia la medición
#define FASE_MAG_RM      2          // iteración en que se lee (19 ms después de iniciarla)
static_assert(MAG_DIV % DECIMACION == 0 && FASE_MAG_RM % DECIMACION != 0 && FASE_MAG_SM % DECIMACION != 0,
              "las fases del MLX no deben coincidir con el envío de la trama (k % DECIMACION == 0)");
static_assert((FASE_MAG_SM + MAG_DIV - 1) % MAG_DIV == FASE_MAG_RM,
              "RM debe ir MAG_DIV − 1 iteraciones después de SM (tiempo para convertir)");
// Configuración (hoja de datos MLX90393, registros 0 y 2):
//   HALLCONF = 0xC, GAIN_SEL = 7, RES_XYZ = 0 → 0,150 µT/LSB en x, y y
//   0,242 µT/LSB en z (rango de sobra para el campo terrestre, ~30 µT).
//   OSR = 1, DIG_FILT = 5 → T_conv ≈ 67 + 64·2^OSR·(2 + 2^DIG_FILT) µs
//   ≈ 4,4 ms por eje, 13,3 ms para x, y, z: cabe en los 19 ms entre iniciar y
//   leer. Con 50 Hz hay tiempo para filtrar más que a 100 Hz (antes OSR = 0,
//   DIG_FILT = 4: ruido medido ≈ 1,6 µT por eje, σ_ψ ≈ 3,8°).
#define MLX_HALLCONF     0x0C
#define MLX_GAIN_SEL     7
#define MLX_RES          0
#define MLX_OSR          1
#define MLX_DIG_FILT     5
#define MLX_UT_XY        0.150f     // µT/LSB
#define MLX_UT_Z         0.242f     // µT/LSB

// Montaje del magnetómetro: marco del sensor {m} → cuerpo {b} (NED).
//   Horizontal (probado girando): con x_b = y_m, y_b = x_m el norte quedaba a
//   180° del de la brújula del teléfono → x_b = −y_m, y_b = −x_m. (Con
//   y_b = −x_m ψ_mag giraba al revés que ψ.)
//   Vertical: z_b = −z_m. Verificado con datos/20261209_012258 (placa
//   inclinada en varias posturas, ya sin protoboard): el ángulo entre m y la
//   gravedad queda constante en +25,8° ± 3,6° (abajo, como debe ser en
//   Colombia) y ψ_mag − ψ_gyro baja de σ = 35,6° (con z_b = +z_m) a 5,2°.
//   (La prueba anterior, que daba z_b = +z_m, se hizo con la protoboard
//   magnetizando el sensor y con la calibración de z mal.) Un z al revés no se
//   nota con la placa plana, pero daña la compensación de inclinación
//   (23)–(24): ψ_mag se mueve al inclinar y el Kalman lo sigue ("deriva").
//   det(C_MS) = +1, como debe ser una rotación entre dos marcos derechos.
const float C_MS[3][3] = {
  {  0, -1,  0 },
  { -1,  0,  0 },
  {  0,  0, -1 },
};

// Calibración de hierro duro (offset) y suave (escala por eje), en {b}.
// m_cal = (m_b − MAG_OFFSET) · MAG_ESCALA. Los calcula (y puede escribir) calibrar_mag.py.
// Si se cambia C_MS hay que volver a calibrar (o transformar estos valores).
// Calibración del debugger (hecha con z_b = +z_m); aquí con el signo de z
// cambiado para z_b = −z_m (escala igual).
//const float MAG_OFFSET[3] = { -6.9f, 55.575f, 46.827f };    // [µT] calibración 2026-12-08 19:42
//const float MAG_ESCALA[3] = { 0.95765f, 1.1524f, 0.9191f };  // calibración 2026-12-08 19:42
const float MAG_OFFSET[3] = { 11.325f, 26.625f, -39.083f };  // [µT] calibración 2026-12-14 16:37
const float MAG_ESCALA[3] = { 1.0443f, 0.99698f, 0.96208f };  // calibración 2026-12-14 16:37
// Declinación magnética local δ (NOAA). 0 = rumbo respecto al norte magnético.
// Bogotá (4°36'24" N, 74°4'18" W), WMMHR-2025, 2026-12-09: 8°51' W ± 0°19'.
// Este = positivo, oeste = negativo: −(8 + 51/60) = −8,85°.
#define DECLINACION_DEG  -8.85f

// Escalas: rango ±4 g (8192 LSB/g) y ±1000 °/s (32,8 LSB/(°/s)), hoja de datos
// §2.11.12 y §2.11.14. Rangos holgados para "movimientos bruscos".
#define ACC_RANGE_REG    0x05       // ±4 g
#define ACC_LSB_POR_G    8192.0f
#define GYR_RANGE_REG    0x01       // ±1000 °/s
#define GYR_LSB_POR_DPS  32.8f

// ------------------------- Registros de la BMI160 ---------------------------
#define REG_CHIP_ID      0x00   // debe leer 0xD1
#define REG_ERR          0x02
#define REG_PMU_STATUS   0x03
#define REG_DATA_GYR     0x0C   // 0x0C..0x11 giro X,Y,Z ; 0x12..0x17 acel X,Y,Z
#define REG_ACC_CONF     0x40
#define REG_ACC_RANGE    0x41
#define REG_GYR_CONF     0x42
#define REG_GYR_RANGE    0x43
#define REG_CMD          0x7E
#define CMD_SOFTRESET    0xB6
#define CMD_ACC_NORMAL   0x11   // acc_set_pmu_mode = normal
#define CMD_GYR_NORMAL   0x15   // gyr_set_pmu_mode = normal
// ACC_CONF = 0x2C: acc_us=0, acc_bwp=0b010 (normal), acc_odr=0b1100 (1600 Hz)
// GYR_CONF = 0x2C: gyr_bwp=0b10 (normal), gyr_odr=0b1100 (1600 Hz)
// (La BMI160 no tiene ODR de 1000 Hz; 1600 Hz es el inmediato superior,
//  así cada lectura a 1 kHz encuentra un dato nuevo.)
#define VAL_ACC_CONF     0x2C
#define VAL_GYR_CONF     0x2C

// ------------------------------ Trama UART ----------------------------------
// Little-endian (como el ESP32). El puente Python la decodifica con struct.
struct __attribute__((packed)) Payload {
  uint32_t k;            // número de muestra del filtro (cuenta a 1 kHz)
  uint32_t t_us;         // micros() al inicio de la muestra
  uint16_t loop_us;      // máx. tiempo de cómputo (lectura + KF) desde la trama anterior
  uint16_t overruns;     // veces que una iteración se pasó de 1 ms
  uint16_t err_i2c;      // lecturas I2C fallidas
  float    f_b[3];       // acelerómetro en {b} [g]  (fuerza específica)
  float    w_b[3];       // giróscopo en {b} [rad/s] (u_k = ω_b)
  float    x[6];         // x̂ = [φ θ ψ b_φ b_θ b_ψ] del Kalman [rad, rad/s]
  float    eta_gyro[3];  // [φ θ ψ] sólo giróscopo (integración) [rad]
  float    z_acc[2];     // [φ_acc θ_acc] sólo acelerómetro [rad]
  float    P_diag[6];    // diagonal de P
  float    K[18];        // K (6×3) por filas: K[0][0],K[0][1],K[0][2],K[1][0],...
  float    m_b[3];       // magnetómetro en {b} SIN calibrar [µT]
  float    psi_mag;      // ψ_mag con compensación de inclinación [rad]
  uint8_t  mag_estado;   // bit0: hay magnetómetro; bit1: dato nuevo desde la
                         // trama anterior
  float    x_imu[3];     // [φ θ ψ] del Kalman SIN magnetómetro (sólo acc + gyro)
};
struct __attribute__((packed)) Trama {
  uint8_t  sync[2];      // 0xAA 0x55
  uint8_t  len;          // sizeof(Payload)
  Payload  p;
  uint16_t chk;          // Fletcher-16 del payload
};
static_assert(sizeof(Payload) == 207, "cambie FORMATO en python/myoki/protocolo.py si cambia Payload");

// ------------------------------ Variables -----------------------------------
KalmanMyoki kf;                   // Kalman completo: acelerómetro + giróscopo + magnetómetro
KalmanMyoki kf_imu;               // mismo filtro sin magnetómetro (sólo acc + gyro), para comparar
float eta_gyro[3] = {0, 0, 0};    // estimación sólo giróscopo
float b0[3]       = {0, 0, 0};    // sesgo del giróscopo medido al arrancar
float norma_f0    = 1.0f;         // |f| en reposo medida al arrancar [g]
float f_b[3], w_b[3];             // última lectura válida en {b}
uint32_t k_muestra = 0, t_siguiente = 0;
uint16_t overruns = 0, err_i2c = 0, loop_us = 0;
uint16_t loop_us_max = 0;         // máximo de loop_us desde la última trama
bool  mag_presente = false, mag_pendiente = false;
bool  mag_nuevo_trama = false;
float m_b[3] = {0, 0, 0};          // último dato del magnetómetro en {b} [µT]
float psi_mag = 0.0f;              // último ψ_mag [rad]

// ------------------------------- I2C ----------------------------------------
bool escribir_reg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(BMI160_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool leer_regs(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(BMI160_ADDR);
  Wire.write(reg);                                  // 1) puntero de registro
  if (Wire.endTransmission(false) != 0) return false; //   inicio repetido (Sr)
  if (Wire.requestFrom((uint8_t)BMI160_ADDR, n) != n) return false; // 2) n bytes
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// --------------------------- BMI160: arranque -------------------------------
bool bmi160_iniciar() {
  uint8_t id = 0;
  if (!leer_regs(REG_CHIP_ID, &id, 1) || id != 0xD1) {
    Serial.printf("# ERROR: CHIP_ID = 0x%02X (se esperaba 0xD1). Revise cables/direccion.\n", id);
    return false;
  }
  escribir_reg(REG_CMD, CMD_SOFTRESET);  delay(100);
  // Tras el reset la BMI160 a veces necesita una lectura "dummy" para fijar I2C
  leer_regs(REG_CHIP_ID, &id, 1);
  escribir_reg(REG_CMD, CMD_ACC_NORMAL); delay(10);   // t_su acel ≈ 3,8 ms
  escribir_reg(REG_CMD, CMD_GYR_NORMAL); delay(100);  // t_su giro ≈ 80 ms
  escribir_reg(REG_ACC_CONF,  VAL_ACC_CONF);
  escribir_reg(REG_ACC_RANGE, ACC_RANGE_REG);
  escribir_reg(REG_GYR_CONF,  VAL_GYR_CONF);
  escribir_reg(REG_GYR_RANGE, GYR_RANGE_REG);
  delay(50);
  uint8_t err = 0, pmu = 0;
  leer_regs(REG_ERR, &err, 1);
  leer_regs(REG_PMU_STATUS, &pmu, 1);
  // PMU_STATUS esperado 0x14: acc_pmu_status=01 (normal), gyr_pmu_status=01
  Serial.printf("# BMI160 OK. ERR_REG=0x%02X PMU_STATUS=0x%02X (esperado 0x00 y 0x14)\n", err, pmu);
  return true;
}

// Lee giróscopo+acelerómetro (12 bytes en una sola transacción) y los
// devuelve YA en el marco del cuerpo {b}: f_b en g, ω_b en rad/s.
bool bmi160_leer(float fb[3], float wb[3]) {
  uint8_t b[12];
  if (!leer_regs(REG_DATA_GYR, b, 12)) return false;
  int16_t gs[3], as[3];
  for (int i = 0; i < 3; i++) {
    gs[i] = (int16_t)(b[2 * i]     | (b[2 * i + 1] << 8));   // 0x0C..0x11
    as[i] = (int16_t)(b[6 + 2 * i] | (b[6 + 2 * i + 1] << 8)); // 0x12..0x17
  }
  const float k_w = (float)M_PI / 180.0f / GYR_LSB_POR_DPS;  // LSB → rad/s
  float f_s[3], w_s[3];
  for (int i = 0; i < 3; i++) { f_s[i] = as[i] / ACC_LSB_POR_G; w_s[i] = gs[i] * k_w; }
  for (int i = 0; i < 3; i++) {                              // {s} → {b}
    fb[i] = C_BS[i][0] * f_s[0] + C_BS[i][1] * f_s[1] + C_BS[i][2] * f_s[2];
    wb[i] = C_BS[i][0] * w_s[0] + C_BS[i][1] * w_s[1] + C_BS[i][2] * w_s[2];
  }
  return true;
}

// --------------------------- MLX90393 ---------------------------------------
// Cada comando del MLX90393 es: escribir 1–4 bytes y leer la respuesta, que
// empieza con un byte de estado (bit 4 = ERROR).
bool mlx_cmd(const uint8_t* tx, uint8_t ntx, uint8_t* rx, uint8_t nrx) {
  Wire.beginTransmission(MLX_ADDR);
  Wire.write(tx, ntx);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MLX_ADDR, nrx) != nrx) return false;
  for (uint8_t i = 0; i < nrx; i++) rx[i] = Wire.read();
  return (rx[0] & 0x10) == 0;
}

bool mlx_escribir_reg(uint8_t reg, uint16_t val) {      // comando WR (0x60)
  uint8_t tx[4] = { 0x60, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF), (uint8_t)(reg << 2) };
  uint8_t st;
  return mlx_cmd(tx, 4, &st, 1);
}

bool mlx_leer_reg(uint8_t reg, uint16_t& val) {         // comando RR (0x50)
  uint8_t tx[2] = { 0x50, (uint8_t)(reg << 2) }, rx[3];
  if (!mlx_cmd(tx, 2, rx, 3)) return false;
  val = ((uint16_t)rx[1] << 8) | rx[2];
  return true;
}

bool mlx_iniciar() {
  uint8_t st, cmd;
  cmd = 0x80; mlx_cmd(&cmd, 1, &st, 1); delay(2);       // EX: salir de cualquier modo
  cmd = 0xF0; mlx_cmd(&cmd, 1, &st, 1); delay(5);       // RT: reset
  uint16_t r0, r2;
  if (!mlx_leer_reg(0, r0) || !mlx_leer_reg(2, r2)) {
    Serial.println("# MLX90393 no encontrado en 0x0C: se sigue solo con la IMU.");
    return false;
  }
  // Registro 0: GAIN_SEL [6:4], HALLCONF [3:0] (se conserva el resto)
  r0 = (r0 & ~0x007F) | (MLX_GAIN_SEL << 4) | MLX_HALLCONF;
  // Registro 2: RES_Z [10:9], RES_Y [8:7], RES_X [6:5], DIG_FILT [4:2], OSR [1:0]
  r2 = (r2 & ~0x07FF) | (MLX_RES << 9) | (MLX_RES << 7) | (MLX_RES << 5)
       | (MLX_DIG_FILT << 2) | MLX_OSR;
  bool ok = mlx_escribir_reg(0, r0) && mlx_escribir_reg(2, r2);
  uint16_t v0 = 0, v2 = 0;
  ok = ok && mlx_leer_reg(0, v0) && mlx_leer_reg(2, v2) && v0 == r0 && v2 == r2;
  Serial.printf("# MLX90393 %s. REG0=0x%04X REG2=0x%04X\n", ok ? "OK" : "ERROR al configurar", v0, v2);
  return ok;
}

bool mlx_iniciar_medicion() {                           // SM con z, y, x (0x3E)
  uint8_t cmd = 0x3E, st;
  return mlx_cmd(&cmd, 1, &st, 1);
}

// RM con z, y, x (0x4E): estado + X, Y, Z (int16, primero el byte alto).
// Devuelve el campo YA en el marco del cuerpo {b}, sin calibrar, en µT.
bool mlx_leer_medicion(float mb[3]) {
  uint8_t cmd = 0x4E, rx[7];
  if (!mlx_cmd(&cmd, 1, rx, 7)) return false;
  float ms[3];
  ms[0] = (int16_t)((rx[1] << 8) | rx[2]) * MLX_UT_XY;
  ms[1] = (int16_t)((rx[3] << 8) | rx[4]) * MLX_UT_XY;
  ms[2] = (int16_t)((rx[5] << 8) | rx[6]) * MLX_UT_Z;
  for (int i = 0; i < 3; i++)                            // {m} → {b}
    mb[i] = C_MS[i][0] * ms[0] + C_MS[i][1] * ms[1] + C_MS[i][2] * ms[2];
  return true;
}

// Aplica la calibración y calcula ψ_mag con la inclinación (φ, θ) dada.
float psi_desde_mag(const float mb[3], float phi, float theta) {
  float mc[3];
  for (int i = 0; i < 3; i++) mc[i] = (mb[i] - MAG_OFFSET[i]) * MAG_ESCALA[i];
  return yaw_magnetometro(mc, phi, theta, DECLINACION_DEG * (float)M_PI / 180.0f);
}

// El acelerómetro mide fuerza específica f_b = R^T(a_n − g_n). En reposo
// f_b = −g_b; por eso para (19)–(20) se usa g_b = −f_b.
void z_desde_acel(const float fb[3], float z[2]) {
  float g_b[3] = { -fb[0], -fb[1], -fb[2] };
  angulos_acelerometro(g_b, z);
}

// ------------------ Sintonización en vivo de Q y R (UART RX) -----------------
// Comandos de texto terminados en '\n' (los envía sintonizar.py a través
// del puente):
//    Q <q_eta> <q_b> [q_psi]  ej. "Q 2e-8 5e-12 2e-7" (sin q_psi no lo cambia)
//    R <r_phi> <r_theta> [r_psi]   ej. "R 1.987e-5 1.785e-5 3e-4"
//    ?                        sólo reporta los valores actuales
// Responde con una línea "# CFG ..." que el puente reenvía en ZeroMQ.
// Sólo cambia la diagonal de Q o R: x̂ y P siguen como estaban.
void reportar_cfg() {
  Serial.printf("# CFG q_eta=%.4e q_psi=%.4e q_b=%.4e r_phi=%.4e r_theta=%.4e r_psi=%.4e\n",
                kf.Q[0][0], kf.Q[2][2], kf.Q[3][3], kf.R[0][0], kf.R[1][1], kf.R[2][2]);
}

bool valor_valido(float v) { return isfinite(v) && v > 0.0f; }

void procesar_comando(char* linea) {
  char c = linea[0];
  if (c == '?') { reportar_cfg(); return; }
  if (c != 'Q' && c != 'R') return;
  char* fin;
  float a = strtof(linea + 1, &fin);
  float b = strtof(fin, &fin);
  char* fin3;
  float c3 = strtof(fin, &fin3);                         // q_psi o r_psi (opcional)
  bool hay_c3 = (fin3 != fin);
  if (!valor_valido(a) || !valor_valido(b) || (hay_c3 && !valor_valido(c3))) {
    Serial.printf("# CFG error: comando no valido '%s'\n", linea);
    return;
  }
  if (c == 'Q') {
    for (int i = 0; i < 2; i++) kf.Q[i][i] = kf_imu.Q[i][i] = a;
    for (int i = 3; i < 6; i++) kf.Q[i][i] = kf_imu.Q[i][i] = b;
    if (hay_c3) kf.Q[2][2] = kf_imu.Q[2][2] = c3;
  } else {
    kf.R[0][0] = kf_imu.R[0][0] = a;
    kf.R[1][1] = kf_imu.R[1][1] = b;
    if (hay_c3) kf.R[2][2] = c3;
  }
  reportar_cfg();
}

// Lee como mucho unos pocos bytes por iteración para no romper el Δt de 1 ms.
void revisar_comandos() {
  static char buf[64];
  static uint8_t n = 0;
  for (int i = 0; i < 16 && Serial.available(); i++) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (n > 0) { buf[n] = '\0'; procesar_comando(buf); n = 0; }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = ch;
    } else {
      n = 0;   // línea demasiado larga: se descarta
    }
  }
}

uint16_t fletcher16(const uint8_t* d, size_t n) {
  uint16_t s1 = 0, s2 = 0;
  for (size_t i = 0; i < n; i++) { s1 = (s1 + d[i]) % 255; s2 = (s2 + s1) % 255; }
  return (s2 << 8) | s1;
}

// ------------------------------- setup --------------------------------------
void setup() {
#if MODO_TEXTO
  Serial.begin(115200);
#else
  Serial.setTxBufferSize(2048);    // buffer grande: Serial.write no bloquea
  Serial.begin(BAUDIOS);
#endif
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(2);              // ms: un bus colgado no congela el bucle

  while (!bmi160_iniciar()) delay(1000);
#if USAR_MAG
  mag_presente = mlx_iniciar();
#endif

  // ---- Calibración: IMU QUIETA durante N_CALIB muestras --------------------
  Serial.println("# Calibrando: deje la IMU quieta 2 s...");
  double sw[3] = {0, 0, 0}, sf[3] = {0, 0, 0};
  int n_ok = 0;
  uint32_t t = micros();
  for (int i = 0; i < N_CALIB; i++) {
    while ((int32_t)(micros() - t) < 0) {}
    t += PERIODO_US;
    float fb[3], wb[3];
    if (!bmi160_leer(fb, wb)) continue;
    for (int j = 0; j < 3; j++) { sw[j] += wb[j]; sf[j] += fb[j]; }
    n_ok++;
  }
  if (n_ok == 0) n_ok = 1;
  float f0[3];
  for (int j = 0; j < 3; j++) { b0[j] = sw[j] / n_ok; f0[j] = sf[j] / n_ok; }
  norma_f0 = sqrtf(f0[0] * f0[0] + f0[1] * f0[1] + f0[2] * f0[2]);
  if (norma_f0 < 0.5f || norma_f0 > 1.5f) norma_f0 = 1.0f;   // lectura absurda: usar 1 g
  float z0[2];
  z_desde_acel(f0, z0);
  Serial.printf("# Sesgo giro b0 = [%.5f %.5f %.5f] rad/s ; phi0=%.2f theta0=%.2f deg ; |f|=%.3f g\n",
                b0[0], b0[1], b0[2], z0[0] * 180 / M_PI, z0[1] * 180 / M_PI,
                sqrtf(f0[0] * f0[0] + f0[1] * f0[1] + f0[2] * f0[2]));

  // ---- ψ inicial ------------------------------------------------------------
  // Con magnetómetro: promedio de 20 lecturas de ψ_mag (se promedian seno y
  // coseno para no tener problemas en ±180°). Sin magnetómetro: ψ_0 = 0, es
  // decir, el rumbo que tenga la IMU al encender (no es observable).
  float psi0 = 0.0f, p0_psi = 1e-8f;
  if (mag_presente) {
    float ss = 0, cc = 0;
    int n_m = 0;
    for (int i = 0; i < 20; i++) {
      if (!mlx_iniciar_medicion()) continue;
      delay(MAG_DIV);
      float mb[3], ps;
      if (!mlx_leer_medicion(mb)) continue;
      ps = psi_desde_mag(mb, z0[0], z0[1]);
      ss += sinf(ps); cc += cosf(ps); n_m++;
      for (int j = 0; j < 3; j++) m_b[j] = mb[j];
    }
    if (n_m > 0) { psi0 = atan2f(ss, cc); p0_psi = R_PSI; psi_mag = psi0; }
    else mag_presente = false;
    Serial.printf("# psi0 = %.2f deg (%d lecturas del magnetometro)\n", psi0 * 180 / M_PI, n_m);
  }

  // ---- Kalman: matrices y condición inicial x̂_0, P_0 -----------------------
  kf_init(kf, DT, Q_ETA, Q_PSI, Q_B, R_PHI, R_THETA, R_PSI);
  float x0[6]  = { z0[0], z0[1], psi0, b0[0], b0[1], b0[2] };
  // P_0: σ_φ,θ ≈ 2° (1,2e-3 rad²), ψ: r_ψ con magnetómetro o ≈0 sin él,
  //      σ_b ≈ 0,1 °/s (3e-6 (rad/s)²) tras la calibración.
  float p0[6]  = { 1.2e-3f, 1.2e-3f, p0_psi, 3e-6f, 3e-6f, 3e-6f };
  kf_set_x0(kf, x0, p0);
  // El Kalman sin magnetómetro arranca igual (mismo ψ_0) para poder compararlos;
  // su ψ no es observable, así que P_ψψ arranca en ≈ 0 y crece.
  float p0_imu[6] = { 1.2e-3f, 1.2e-3f, 1e-8f, 3e-6f, 3e-6f, 3e-6f };
  kf_init(kf_imu, DT, Q_ETA, Q_PSI, Q_B, R_PHI, R_THETA, R_PSI);
  kf_set_x0(kf_imu, x0, p0_imu);
  eta_gyro[0] = z0[0]; eta_gyro[1] = z0[1]; eta_gyro[2] = psi0;
  f_b[0] = f0[0]; f_b[1] = f0[1]; f_b[2] = f0[2];
  for (int j = 0; j < 3; j++) w_b[j] = b0[j];

  reportar_cfg();
  Serial.println("# Iniciando bucle a 1 kHz");
  Serial.flush();
  t_siguiente = micros() + PERIODO_US;
}

// ------------------------------- loop ---------------------------------------
void loop() {
  // ---- Control del periodo de muestreo: espera activa hasta t_siguiente ----
  while ((int32_t)(micros() - t_siguiente) < 0) {}
  const uint32_t t0 = micros();
  t_siguiente += PERIODO_US;

  // ---- a) + b) Lectura de la IMU en {b} ------------------------------------
  // Si la lectura falla se reutiliza la última válida (y se cuenta el error).
  if (!bmi160_leer(f_b, w_b)) err_i2c++;

  // ---- c) PREDICCIÓN: x̂⁻ = F x̂ + G u,  P⁻ = F P F^T + Q,  con u_k = ω_b ---
#if MODELO_T_COMPLETA
  kf_predecir_T(kf, w_b, DT);
  kf_predecir_T(kf_imu, w_b, DT);
#else
  kf_predecir(kf, w_b);
  kf_predecir(kf_imu, w_b);
#endif

  // ---- d) Magnetómetro a 50 Hz, repartido en dos iteraciones ---------------
  //   fase 3: SM (iniciar medición)   fase 2: RM (leer la medición de hace 19 ms)
  //   Las fases 2 y 3 no son múltiplos de DECIMACION (5): así la lectura del MLX
  //   y la corrección con m = 3 no caen en la misma iteración que el envío de
  //   la trama UART (con las fases 0/1 coincidían y el lazo pasaba de 1 ms una
  //   vez por ciclo del magnetómetro: ~47 overruns por segundo).
  bool mag_nuevo = false;
  if (mag_presente) {
    uint32_t fase = k_muestra % MAG_DIV;
    if (fase == FASE_MAG_RM && mag_pendiente) {
      if (mlx_leer_medicion(m_b)) mag_nuevo = true; else err_i2c++;
      mag_pendiente = false;
    } else if (fase == FASE_MAG_SM) {
      mag_pendiente = mlx_iniciar_medicion();
      if (!mag_pendiente) err_i2c++;
    }
  }

  // ---- e) CORRECCIÓN: z_k = [φ_acc θ_acc] o [φ_acc θ_acc ψ_mag] ------------
  // Se usa la H (primeras m filas) según las mediciones disponibles.
  float z[3];
  z_desde_acel(f_b, z);
  int m = 2;
  if (mag_nuevo) {
    // (23)–(25) con la inclinación ya estimada (predicción de este paso)
    psi_mag = psi_desde_mag(m_b, kf.x[0], kf.x[1]);
    mag_nuevo_trama = true;
    z[2] = psi_mag;
    m = 3;
  }
#if VALIDAR_ACEL
  // R adaptativa para φ_acc, θ_acc (ver VALIDAR_ACEL): se escala sólo en este
  // paso y se restaura, para no perder lo que haya puesto sintonizar.py.
  float e_f = fabsf(sqrtf(f_b[0] * f_b[0] + f_b[1] * f_b[1] + f_b[2] * f_b[2]) / norma_f0 - 1.0f) / ACC_TOL;
  float escala_r = 1.0f + ACC_GANANCIA * e_f * e_f;
  float r_kf[2] = { kf.R[0][0], kf.R[1][1] }, r_imu[2] = { kf_imu.R[0][0], kf_imu.R[1][1] };
  kf.R[0][0] *= escala_r;     kf.R[1][1] *= escala_r;
  kf_imu.R[0][0] *= escala_r; kf_imu.R[1][1] *= escala_r;
#endif
  kf_corregir(kf, z, m);
  kf_corregir(kf_imu, z, 2);           // siempre sólo con el acelerómetro
#if VALIDAR_ACEL
  kf.R[0][0] = r_kf[0];      kf.R[1][1] = r_kf[1];
  kf_imu.R[0][0] = r_imu[0]; kf_imu.R[1][1] = r_imu[1];
#endif

  // ---- f) Estimaciones de comparación ---------------------------------------
  // Sólo giróscopo: η_{k+1} = η_k + Δt (ω_k − b0)  (misma aproximación T ≈ I)
  for (int j = 0; j < 3; j++) {
#if GYRO_SOLO_RESTA_SESGO
    eta_gyro[j] += DT * (w_b[j] - b0[j]);
#else
    eta_gyro[j] += DT * w_b[j];
#endif
  }
  eta_gyro[0] = envolver_pi(eta_gyro[0]);
  eta_gyro[2] = envolver_pi(eta_gyro[2]);
  // Sólo acelerómetro: z[0], z[1]. Sólo magnetómetro: psi_mag.

  loop_us = (uint16_t)(micros() - t0);
  if (loop_us > loop_us_max) loop_us_max = loop_us;

  // ---- g) Envío decimado por UART ------------------------------------------
  if (k_muestra % DECIMACION == 0) {
#if MODO_TEXTO
    const float d = 180.0f / M_PI;
    Serial.printf("phi_kf:%.2f,phi_gyro:%.2f,phi_acc:%.2f,theta_kf:%.2f,theta_gyro:%.2f,theta_acc:%.2f,psi_kf:%.2f,psi_gyro:%.2f,psi_mag:%.2f\n",
                  kf.x[0] * d, eta_gyro[0] * d, z[0] * d,
                  kf.x[1] * d, eta_gyro[1] * d, z[1] * d,
                  kf.x[2] * d, eta_gyro[2] * d, psi_mag * d);
#else
    static Trama tr;
    tr.sync[0] = 0xAA; tr.sync[1] = 0x55; tr.len = sizeof(Payload);
    Payload& p = tr.p;
    p.k = k_muestra; p.t_us = t0;
    // máximo desde la trama anterior: así se ven también las iteraciones del
    // magnetómetro (fases 2 y 3), que nunca coinciden con el envío
    p.loop_us = loop_us_max; loop_us_max = 0;
    p.overruns = overruns; p.err_i2c = err_i2c;
    for (int j = 0; j < 3; j++) { p.f_b[j] = f_b[j]; p.w_b[j] = w_b[j]; p.eta_gyro[j] = eta_gyro[j]; }
    for (int j = 0; j < 6; j++) { p.x[j] = kf.x[j]; p.P_diag[j] = kf.P[j][j]; }
    p.z_acc[0] = z[0]; p.z_acc[1] = z[1];
    for (int i = 0; i < 6; i++)
      for (int j = 0; j < 3; j++) p.K[3 * i + j] = kf.K[i][j];
    for (int j = 0; j < 3; j++) p.m_b[j] = m_b[j];
    p.psi_mag = psi_mag;
    p.mag_estado = (mag_presente ? 1 : 0) | (mag_nuevo_trama ? 2 : 0);
    for (int j = 0; j < 3; j++) p.x_imu[j] = kf_imu.x[j];
    mag_nuevo_trama = false;
    tr.chk = fletcher16((const uint8_t*)&p, sizeof(Payload));
    if (Serial.availableForWrite() >= (int)sizeof(Trama))   // nunca bloquear
      Serial.write((const uint8_t*)&tr, sizeof(Trama));
#endif
  }
  k_muestra++;

  // ---- h) Comandos de sintonización (Q, R) desde el PC ---------------------
  revisar_comandos();

  // ---- ¿Nos pasamos del periodo?-------------------------------------------
  if ((int32_t)(micros() - t_siguiente) >= 0) {
    overruns++;
    t_siguiente = micros() + PERIODO_US;  // re-sincroniza en vez de "ráfaga"
  }
}
