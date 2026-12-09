// =============================================================================
//  debug_mlx90393 — Depuración y calibración del magnetómetro MLX90393 SOLO
//  Placa: ESP32 DevKit V1   ·   I2C: SDA = GPIO21, SCL = GPIO22, 400 kHz
//  MLX90393 en 0x0C (A0 = A1 = 0). No usa la BMI160.
// -----------------------------------------------------------------------------
//  Usa el MISMO driver, la MISMA configuración y la MISMA C_MS que
//  myoki_imu_kf.ino: si cambia algo aquí, cámbielo también allá.
//
//  Monitor serie a 115200 baudios, "Nueva línea". Comandos (letra + Enter):
//    r        lectura en texto (por defecto): cuentas, µT en {m} y {b}, |B|,
//             temperatura y byte de estado
//    p        formato Serial Plotter: mx, my, mz (en {b}) y |B|
//    c [s]    calibración de hierro duro/suave: gire la placa en TODAS las
//             direcciones durante s segundos (60 por defecto). Al final imprime
//             MAG_OFFSET y MAG_ESCALA listos para pegar en myoki_imu_kf.ino
//    n [N]    ruido con la placa QUIETA: media y σ de N muestras (200)
//    h        rumbo con la placa PLANA (usa la calibración): compare con la
//             brújula del teléfono
//    g <0-7>  GAIN_SEL     o <0-3>  OSR     f <0-7>  DIG_FILT
//    x        reset del MLX y reconfiguración (muestra los registros)
//    ?        ayuda y guía de verificación de ejes
//
//  Qué buscar:
//    · |B| sin calibrar debería estar cerca de ~30–35 µT (campo terrestre en
//      Colombia). Si es mucho mayor y casi no cambia al girar la placa, hay
//      un imán/hierro cerca (tornillos, cables con corriente, motor, protoboard
//      con resortes de acero…): el offset tapa la variación del campo.
//    · Al girar la placa 360° plana, mx y my deben describir un círculo de
//      radio ≈ componente horizontal (~27 µT). Si el radio es de pocos µT,
//      algo está saturando o apantallando.
//    · ERROR / RS en el byte de estado: comando fallido o el chip se reinició
//      (alimentación). Se cuentan y se avisa.
// =============================================================================
#include <Wire.h>
#include <math.h>

#define SDA_PIN      21
#define SCL_PIN      22
#define MLX_ADDR     0x0C

// --------- Configuración (igual que en myoki_imu_kf.ino) ---------------------
#define MLX_HALLCONF 0x0C
uint8_t gain_sel = 7, osr = 1, dig_filt = 5;   // modificables por comando
#define MLX_RES      0                         // RES = 0: salida con signo

// Sensibilidad (hoja de datos, tabla de HALLCONF = 0xC, RES = 0) [µT/LSB]
const float SENS_XY[8] = { 0.751f, 0.601f, 0.451f, 0.376f, 0.300f, 0.250f, 0.200f, 0.150f };
const float SENS_Z[8]  = { 1.210f, 0.968f, 0.726f, 0.605f, 0.484f, 0.403f, 0.322f, 0.242f };

// Montaje {m} → {b} (NED): COPIA de C_MS de myoki_imu_kf.ino
const float C_MS[3][3] = {
  {  0, -1,  0 },
  { -1,  0,  0 },
  {  0,  0, -1 },
};

// Calibración actual (COPIA de myoki_imu_kf.ino); el comando c la reemplaza
// en RAM para que h la use enseguida.
float MAG_OFFSET[3] = { -11.25f, 24.75f, -30.13f };
float MAG_ESCALA[3] = { 1.0241f, 0.99848f, 0.97848f };

// --------------------------- Estado ------------------------------------------
enum Modo { LECTURA, PLOTTER, RUMBO };
Modo modo = LECTURA;
uint32_t n_err = 0, n_rs = 0, n_ok = 0;

struct Medida {
  uint8_t st;          // byte de estado de la respuesta RM
  int16_t raw[3];      // cuentas x, y, z en {m}
  float   ms[3];       // µT en {m}
  float   mb[3];       // µT en {b}
  float   temp;        // °C (aprox., con TREF típico)
};

// --------------------------- Driver MLX90393 ---------------------------------
// Cada comando: escribir 1–4 bytes y leer la respuesta (empieza con el estado).
// Devuelve false si falla el I2C. El estado queda en rx[0].
bool mlx_cmd(const uint8_t* tx, uint8_t ntx, uint8_t* rx, uint8_t nrx) {
  Wire.beginTransmission(MLX_ADDR);
  Wire.write(tx, ntx);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MLX_ADDR, nrx) != nrx) return false;
  for (uint8_t i = 0; i < nrx; i++) rx[i] = Wire.read();
  return true;
}

bool mlx_escribir_reg(uint8_t reg, uint16_t val) {
  uint8_t tx[4] = { 0x60, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF), (uint8_t)(reg << 2) };
  uint8_t st;
  return mlx_cmd(tx, 4, &st, 1) && !(st & 0x10);
}

bool mlx_leer_reg(uint8_t reg, uint16_t& val) {
  uint8_t tx[2] = { 0x50, (uint8_t)(reg << 2) }, rx[3];
  if (!mlx_cmd(tx, 2, rx, 3) || (rx[0] & 0x10)) return false;
  val = ((uint16_t)rx[1] << 8) | rx[2];
  return true;
}

void imprimir_estado(uint8_t st) {
  Serial.printf("0x%02X [%s%s%s%s%s D=%u]", st,
                (st & 0x80) ? "BURST " : "", (st & 0x40) ? "WOC " : "",
                (st & 0x20) ? "SM " : "", (st & 0x10) ? "ERROR " : "",
                (st & 0x04) ? "RS " : "", st & 0x03);
}

bool mlx_configurar() {
  uint8_t st, cmd;
  cmd = 0x80; mlx_cmd(&cmd, 1, &st, 1); delay(2);    // EX
  cmd = 0xF0; mlx_cmd(&cmd, 1, &st, 1); delay(5);    // RT (reset)
  uint16_t r0, r2;
  if (!mlx_leer_reg(0, r0) || !mlx_leer_reg(2, r2)) {
    Serial.println("# MLX90393 NO responde en 0x0C. Revise cables, A0/A1 y alimentación.");
    return false;
  }
  r0 = (r0 & ~0x007F) | (gain_sel << 4) | MLX_HALLCONF;
  r2 = (r2 & ~0x07FF) | (MLX_RES << 9) | (MLX_RES << 7) | (MLX_RES << 5)
       | (dig_filt << 2) | osr;
  bool ok = mlx_escribir_reg(0, r0) && mlx_escribir_reg(2, r2);
  uint16_t v0 = 0, v1 = 0, v2 = 0;
  ok = ok && mlx_leer_reg(0, v0) && mlx_leer_reg(1, v1) && mlx_leer_reg(2, v2)
       && v0 == r0 && v2 == r2;
  Serial.printf("# MLX90393 %s  REG0=0x%04X REG1=0x%04X REG2=0x%04X\n",
                ok ? "OK" : "ERROR al configurar", v0, v1, v2);
  Serial.printf("#   GAIN_SEL=%u OSR=%u DIG_FILT=%u → %.3f µT/LSB (xy), %.3f µT/LSB (z), "
                "T_conv ≈ %.1f ms\n", gain_sel, osr, dig_filt,
                SENS_XY[gain_sel], SENS_Z[gain_sel], t_conv_us() / 1000.0f);
  return ok;
}

// Tiempo de conversión de x, y, z y T (hoja de datos):
//   por eje: 67 + 64·2^OSR·(2 + 2^DIG_FILT) µs;  T: 67 + 192·2^OSR2 µs (OSR2 = 0)
uint32_t t_conv_us() {
  uint32_t eje = 67 + 64UL * (1UL << osr) * (2 + (1UL << dig_filt));
  return 3 * eje + 259;
}

// SM (0x3F: z, y, x, T) → espera T_conv → RM (0x4F): estado, T, X, Y, Z
bool mlx_medir(Medida& m) {
  uint8_t cmd = 0x3F, st;
  if (!mlx_cmd(&cmd, 1, &st, 1)) { n_err++; return false; }
  if (st & 0x04) n_rs++;
  if (st & 0x10) {                         // p. ej. el chip seguía en otro modo
    n_err++;
    cmd = 0x80; mlx_cmd(&cmd, 1, &st, 1);  // EX y reintentar la próxima vez
    return false;
  }
  delayMicroseconds(t_conv_us() * 12 / 10 + 500);   // 20 % de margen
  uint8_t rx[9];
  cmd = 0x4F;
  if (!mlx_cmd(&cmd, 1, rx, 9)) { n_err++; return false; }
  m.st = rx[0];
  if (m.st & 0x04) n_rs++;
  if (m.st & 0x10) { n_err++; return false; }
  uint16_t traw = ((uint16_t)rx[1] << 8) | rx[2];
  m.temp = 25.0f + ((float)traw - 46244.0f) / 45.2f;
  for (int i = 0; i < 3; i++) m.raw[i] = (int16_t)((rx[3 + 2 * i] << 8) | rx[4 + 2 * i]);
  m.ms[0] = m.raw[0] * SENS_XY[gain_sel];
  m.ms[1] = m.raw[1] * SENS_XY[gain_sel];
  m.ms[2] = m.raw[2] * SENS_Z[gain_sel];
  for (int i = 0; i < 3; i++)
    m.mb[i] = C_MS[i][0] * m.ms[0] + C_MS[i][1] * m.ms[1] + C_MS[i][2] * m.ms[2];
  n_ok++;
  return true;
}

float norma3(const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

void calibrar_valor(const float mb[3], float mc[3]) {
  for (int i = 0; i < 3; i++) mc[i] = (mb[i] - MAG_OFFSET[i]) * MAG_ESCALA[i];
}

// Rumbo con la placa plana (φ = θ = 0 en (23)–(25)): ψ = atan2(−m_y, m_x)
float rumbo_plano_deg(const float mc[3]) {
  float psi = atan2f(-mc[1], mc[0]) * 180.0f / (float)M_PI;
  return psi < 0 ? psi + 360.0f : psi;
}

// --------------------------- Comandos ----------------------------------------
void ayuda() {
  Serial.println(F(
    "# Comandos: r lectura | p plotter | c [s] calibrar | n [N] ruido | h rumbo plano\n"
    "#           g <0-7> gain | o <0-3> osr | f <0-7> dig_filt | x reset | ? ayuda\n"
    "# Verificación de ejes en {b} (NED: x nariz, y ala derecha, z abajo), con\n"
    "# el modo r y SIN calibrar basta mirar hacia dónde crece cada eje:\n"
    "#   · nariz (x_b) apuntando al norte magnético, plana → mx máximo (+)\n"
    "#   · ala derecha (y_b) apuntando al norte, plana     → my máximo (+)\n"
    "#   · en Colombia el campo apunta ~30° hacia ABAJO     → mz > 0 con la placa plana\n"
    "#     (tras restar el offset); boca abajo mz debe cambiar de signo.\n"
    "#   Si un eje sale al revés, cambie su signo en C_MS (aquí y en myoki_imu_kf.ino)."));
}

void calibrar(float segundos) {
  float mn[3] = { 1e9f, 1e9f, 1e9f }, mx[3] = { -1e9f, -1e9f, -1e9f };
  uint32_t n = 0, t0 = millis(), ultimo = 0;
  Serial.printf("# CALIBRACIÓN: gire la placa despacio en TODAS las direcciones "
                "durante %.0f s (plana, de lado, boca abajo, nariz arriba/abajo...)\n", segundos);
  while (millis() - t0 < segundos * 1000) {
    Medida m;
    if (!mlx_medir(m)) continue;
    for (int i = 0; i < 3; i++) { mn[i] = fminf(mn[i], m.mb[i]); mx[i] = fmaxf(mx[i], m.mb[i]); }
    n++;
    if (millis() - ultimo > 2000) {
      ultimo = millis();
      Serial.printf("# %3lu s  rango x [%7.1f %7.1f]  y [%7.1f %7.1f]  z [%7.1f %7.1f] µT\n",
                    (unsigned long)((millis() - t0) / 1000), mn[0], mx[0], mn[1], mx[1], mn[2], mx[2]);
    }
  }
  if (n < 50) { Serial.println("# Muy pocos datos: ¿responde el MLX?"); return; }
  float off[3], r[3], esc[3], rm = 0;
  for (int i = 0; i < 3; i++) { off[i] = (mx[i] + mn[i]) / 2; r[i] = (mx[i] - mn[i]) / 2; rm += r[i] / 3; }
  for (int i = 0; i < 3; i++) esc[i] = rm / r[i];
  Serial.printf("# %lu muestras\n", (unsigned long)n);
  for (int i = 0; i < 3; i++)
    Serial.printf("#   %c: offset %7.2f µT  radio %6.2f µT  escala %.4f\n", "xyz"[i], off[i], r[i], esc[i]);
  Serial.printf("# radio medio %.2f µT (esperado ≈ 30–35 µT)\n", rm);
  float rmax = fmaxf(r[0], fmaxf(r[1], r[2])), rmin = fminf(r[0], fminf(r[1], r[2]));
  if (rmax / rmin > 1.5f) Serial.println("# ⚠ Un eje tiene un radio muy distinto: no se giró en todas las direcciones, o hay hierro suave fuerte.");
  if (rm < 15.0f) Serial.println("# ⚠ Radio muy pequeño: el campo casi no cambia al girar → algo apantalla/satura, o la placa no se giró.");
  if (rm > 60.0f) Serial.println("# ⚠ Radio muy grande para el campo terrestre: revise GAIN_SEL / sensibilidad o un imán que se mueve con la placa.");
  Serial.println("# Pegue esto en myoki_imu_kf.ino (y en este sketch):");
  Serial.printf("const float MAG_OFFSET[3] = { %.4gf, %.4gf, %.4gf };    // [µT] debug_mlx90393\n", off[0], off[1], off[2]);
  Serial.printf("const float MAG_ESCALA[3] = { %.5gf, %.5gf, %.5gf };  // debug_mlx90393\n", esc[0], esc[1], esc[2]);
  for (int i = 0; i < 3; i++) { MAG_OFFSET[i] = off[i]; MAG_ESCALA[i] = esc[i]; }
  Serial.println("# (ya aplicada en RAM: use h para revisar el rumbo)");
}

void ruido(int N) {
  double s[3] = { 0 }, s2[3] = { 0 }, ss = 0, cc = 0;
  float psis[400];
  int n = 0;
  if (N > 400) N = 400;
  Serial.printf("# RUIDO: deje la placa QUIETA (%d muestras)...\n", N);
  while (n < N) {
    Medida m;
    if (!mlx_medir(m)) continue;
    float mc[3];
    calibrar_valor(m.mb, mc);
    for (int i = 0; i < 3; i++) { s[i] += m.mb[i]; s2[i] += (double)m.mb[i] * m.mb[i]; }
    psis[n] = atan2f(-mc[1], mc[0]);
    ss += sin(psis[n]); cc += cos(psis[n]);
    n++;
  }
  float psi_m = atan2(ss, cc), var_psi = 0;
  for (int k = 0; k < n; k++) {
    float d = psis[k] - psi_m;
    d = atan2f(sinf(d), cosf(d));
    var_psi += d * d / (n - 1);
  }
  for (int i = 0; i < 3; i++) {
    double mu = s[i] / n, var = (s2[i] - n * mu * mu) / (n - 1);
    Serial.printf("#   m%c: media %8.2f µT  σ %.3f µT\n", "xyz"[i], mu, sqrt(var > 0 ? var : 0));
  }
  Serial.printf("#   ψ plano: media %.1f°  σ %.2f°  (σ² = %.3e rad², compare con R_PSI)\n",
                psi_m * 180 / M_PI, sqrtf(var_psi) * 180 / M_PI, var_psi);
}

void procesar_comando(String s) {
  s.trim();
  if (s.length() == 0) return;
  char c = s.charAt(0);
  String arg = s.substring(1); arg.trim();
  int v = arg.length() ? arg.toInt() : -1;
  switch (c) {
    case 'r': modo = LECTURA; break;
    case 'p': modo = PLOTTER; break;
    case 'h': modo = RUMBO; Serial.println("# RUMBO con la placa PLANA (calibrado). 0° = nariz al norte magnético, 90° = este."); break;
    case 'c': calibrar(v > 0 ? v : 60); break;
    case 'n': ruido(v > 0 ? v : 200); break;
    case 'g': if (v >= 0 && v <= 7) { gain_sel = v; mlx_configurar(); } break;
    case 'o': if (v >= 0 && v <= 3) { osr = v; mlx_configurar(); } break;
    case 'f': if (v >= 0 && v <= 7) { dig_filt = v; mlx_configurar(); } break;
    case 'x': mlx_configurar(); break;
    case '?': ayuda(); break;
    default: Serial.println("# Comando desconocido (? para ayuda)");
  }
}

// --------------------------- setup / loop ------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Serial.println("\n# debug_mlx90393");
  Serial.print("# Dispositivos I2C:");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf(" 0x%02X", a);
  }
  Serial.println();
  while (!mlx_configurar()) delay(1000);
  ayuda();
}

void loop() {
  static String linea;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { procesar_comando(linea); linea = ""; }
    else linea += ch;
  }

  Medida m;
  if (!mlx_medir(m)) {
    static uint32_t t_aviso = 0;
    if (millis() - t_aviso > 1000) {
      t_aviso = millis();
      Serial.printf("# lectura fallida (ok=%lu err=%lu rs=%lu)\n",
                    (unsigned long)n_ok, (unsigned long)n_err, (unsigned long)n_rs);
    }
    return;
  }
  if (m.st & 0x04) {
    Serial.println("# ⚠ RS=1: el MLX se reinició (¿alimentación?). Reconfigurando.");
    mlx_configurar();
    return;
  }
  bool saturado = abs(m.raw[0]) > 30000 || abs(m.raw[1]) > 30000 || abs(m.raw[2]) > 30000;

  static uint32_t t_imp = 0;
  uint32_t periodo = (modo == PLOTTER) ? 20 : 200;
  if (millis() - t_imp < periodo) return;
  t_imp = millis();

  float mc[3];
  calibrar_valor(m.mb, mc);
  switch (modo) {
    case LECTURA:
      Serial.printf("raw %6d %6d %6d | {m} %7.2f %7.2f %7.2f | {b} %7.2f %7.2f %7.2f | |B| %6.2f "
                    "| cal %6.2f %6.2f %6.2f |Bc| %6.2f | T %5.1f C | st ",
                    m.raw[0], m.raw[1], m.raw[2], m.ms[0], m.ms[1], m.ms[2],
                    m.mb[0], m.mb[1], m.mb[2], norma3(m.mb), mc[0], mc[1], mc[2], norma3(mc), m.temp);
      imprimir_estado(m.st);
      Serial.printf(" err=%lu%s\n", (unsigned long)n_err, saturado ? "  ⚠ SATURADO" : "");
      break;
    case PLOTTER:
      Serial.printf("mx:%.2f,my:%.2f,mz:%.2f,norma:%.2f,norma_cal:%.2f\n",
                    m.mb[0], m.mb[1], m.mb[2], norma3(m.mb), norma3(mc));
      break;
    case RUMBO:
      Serial.printf("psi_plano %6.1f deg | m_cal %6.2f %6.2f %6.2f | |Bc| %6.2f µT\n",
                    rumbo_plano_deg(mc), mc[0], mc[1], mc[2], norma3(mc));
      break;
  }
}
