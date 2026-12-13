/*
  LevelSensor_Stepper.ino  —  Banco de calibración: ESP32 + DRV8825/NEMA17 + sensor de nivel
  -----------------------------------------------------------------------------------------
  Adaptado del banco del MLX90393 (StrideSensor/banco_calibracion). Modo MANUAL: cada
  movimiento/ráfaga lo pide el usuario; no hay barridos automáticos.

  El paso a paso mueve el sensor (o el recipiente) y la posición se usa como nivel
  equivalente en cm. Convención: posición POSITIVA = sube el nivel. El 0 lo fija el
  usuario con 'z' (p.ej. sensor tocando la superficie del agua); no hay homing.

  Conexiones (ESP32 DevKit):
      Sensor (salida analógica) -> GPIO34 (ADC1_CH6, solo entrada). ¡Nunca más de 3.3 V!
      DRV8825 STEP -> GPIO19   DIR -> GPIO18   (EN -> GND, o a PIN_EN si se define)
      DRV8825 RESET+SLEEP -> 5V, 100 µF en VMOT, Vref = 0.35 V (0.7 A), GND común

  Protocolo serie (115200 baud, comandos terminados en '\n', separados por comas):
    PC -> ESP32
      m,<dx_cm>        mueve dx cm relativo, espera asentamiento y toma ráfaga
      g,<x_cm>         va a la posición absoluta x cm y toma ráfaga
      s                ráfaga en la posición actual, sin mover
      t,<dx_cm>        PRUEBA: mueve dx cm SIN límites y sin ráfaga (para ver si gira)
      v,<us>           medio periodo de STEP en µs (def. 800; más alto = más lento y más par)
      z | z,<cm>       fija la posición actual como 0 o como <cm>
      p                posición
      i                parámetros (línea INFO)
      n,<N>            muestras por ráfaga (1..MAX_SAMPLES)
      dt,<ms>          intervalo entre muestras (ms, admite decimales)
      w,<ms>           tiempo de asentamiento tras mover (def. 5000: el agua se calma)
      b,<cm>           compensación de holgura (0 = off). Con b>0 la aproximación final
                       a cada punto es SIEMPRE subiendo (sentido positivo).
      lim,<min>,<max>  límites blandos en cm  |  lim,off  |  lim,on
      e,<0|1>          1 = desactivar el driver durante asentamiento+ráfaga
                       (necesita PIN_EN >= 0; el eje queda libre)
      c | c,<0|1>      lectura continua: alterna, o fija off/on (líneas D)
      h                ayuda
    ESP32 -> PC
      MOVE,<dx_cm>,<pasos>,<duracion_estimada_ms>
      POS,<pos_cm>
      WAIT,<ms>                      asentamiento + duración de la ráfaga
      BEGIN,<pos_cm>,<n>
      S,<i>,<mV>
      END,<n>,<duracion_ms>
      D,<t_ms>,<mV>                  (modo continuo, ~10 Hz)
      INFO,<pos_cm>,<n>,<dt_ms>,<settle_ms>,<backlash_cm>,<lim_on>,<lim_min>,<lim_max>,<motor_off>,<pasos_por_cm>,<step_half_us>
      ERR,<mensaje>
      #<texto informativo>
*/

// ============================ Hardware ========================================
#define PIN_ADC     34
#define PIN_STEP    33
#define PIN_DIR     32
#define PIN_EN      -1        // -1: EN cableado a GND. Poner un GPIO (no 34-39) para controlarlo.
#define SERIAL_BAUD 115200

// ============================ Mecánica ========================================
const int      MICROSTEP           = 1;      // cambiar si se cambian M0/M1/M2
const int      FULL_STEPS_PER_REV  = 200;    // 1.8°
const float    LEAD_CM_PER_REV     = 0.8f;   // tornillo 8 mm/vuelta
const float    STEPS_PER_CM        = FULL_STEPS_PER_REV * MICROSTEP / LEAD_CM_PER_REV;  // 250 a paso completo
uint32_t       stepHalfUs          = 800 / MICROSTEP;   // cambiar en vivo con v,<us>
#define DIR_POSITIVE LOW                    // poner LOW si 'm,1' baja el nivel en vez de subirlo
const float    MAX_MOVE_CM         = 20.0f;  // rechaza movimientos mayores
const int      MAX_SAMPLES         = 500;

// ============================ Estado del banco ================================
long     positionSteps    = 0;
uint32_t settleMs         = 5000;
int      nSamples         = 100;
uint32_t sampleIntervalUs = 10000;   // 100 muestras en 1 s (igual que esp32_MuestreoCSV)
float    backlashCm       = 0.0f;
bool     limitsOn         = true;
float    limMinCm         = 0.0f;
float    limMaxCm         = 16.0f;
bool     motorOffSampling = false;
bool     continuous       = false;
uint32_t lastContMs       = 0;
const uint32_t CONT_PERIOD_MS = 100;
String   rxLine;

uint32_t samplesMv[MAX_SAMPLES];

// =============================================================================
//                              Motor
// =============================================================================
float posCm() { return positionSteps / STEPS_PER_CM; }

void driverEnable(bool on) {
#if PIN_EN >= 0
  digitalWrite(PIN_EN, on ? LOW : HIGH);   // EN activo en bajo
  if (on) delay(2);
#endif
}

void stepMotor(long steps) {
  if (steps == 0) return;
  digitalWrite(PIN_DIR, steps > 0 ? DIR_POSITIVE : !DIR_POSITIVE);
  delayMicroseconds(5);                    // tSU DIR del DRV8825 (650 ns) con margen
  long n = labs(steps);
  for (long i = 0; i < n; i++) {
    digitalWrite(PIN_STEP, HIGH); delayMicroseconds(stepHalfUs);
    digitalWrite(PIN_STEP, LOW);  delayMicroseconds(stepHalfUs);
  }
  positionSteps += steps;
}

void printPos() { Serial.printf("POS,%.4f\n", posCm()); }

// Lleva el carro a targetCm. Devuelve false (y ERR) si se rechaza.
bool goToCm(float targetCm) {
  if (limitsOn && (targetCm < limMinCm - 1e-4f || targetCm > limMaxCm + 1e-4f)) {
    Serial.printf("ERR,fuera de limites [%.3f, %.3f] cm (usar z o lim)\n", limMinCm, limMaxCm);
    return false;
  }
  float dCm = targetCm - posCm();
  if (fabsf(dCm) > MAX_MOVE_CM) {
    Serial.printf("ERR,movimiento de %.3f cm > MAX_MOVE_CM (%.1f)\n", dCm, MAX_MOVE_CM);
    return false;
  }
  long tgt   = lroundf(targetCm * STEPS_PER_CM);
  long delta = tgt - positionSteps;
  long bl    = lroundf(backlashCm * STEPS_PER_CM);
  bool overshoot = (bl > 0 && delta < 0);  // si baja, sobrepasa hacia abajo y vuelve subiendo
  long total = overshoot ? labs(delta) + 2 * bl : labs(delta);
  uint32_t estMs = (uint32_t)((uint64_t)total * 2 * stepHalfUs / 1000);

  Serial.printf("MOVE,%.4f,%ld,%lu\n", dCm, delta, (unsigned long)estMs);
  driverEnable(true);
  if (overshoot) { stepMotor(delta - bl); delay(50); stepMotor(bl); }
  else           { stepMotor(delta); }
  printPos();
  return true;
}

// =============================================================================
//                              Ráfaga
// =============================================================================
void takeBurst(uint32_t settle) {
  uint32_t estMs = settle + (uint32_t)((uint64_t)nSamples * sampleIntervalUs / 1000);
  Serial.printf("WAIT,%lu\n", (unsigned long)estMs);
  Serial.flush();
  if (motorOffSampling) driverEnable(false);
  delay(settle);

  // 1) muestrear (sin imprimir, para que el Serial no afecte al ritmo)
  uint32_t t0 = micros();
  for (int i = 0; i < nSamples; i++) {
    uint32_t target = t0 + (uint32_t)i * sampleIntervalUs;
    while ((int32_t)(micros() - target) < 0) { }
    samplesMv[i] = analogReadMilliVolts(PIN_ADC);
  }
  uint32_t durMs = (micros() - t0) / 1000;
  if (motorOffSampling) driverEnable(true);

  // descartar lo recibido durante la espera
  while (Serial.available()) Serial.read();

  // 2) imprimir
  Serial.printf("BEGIN,%.4f,%d\n", posCm(), nSamples);
  for (int i = 0; i < nSamples; i++) {
    Serial.printf("S,%d,%lu\n", i, (unsigned long)samplesMv[i]);
  }
  Serial.printf("END,%d,%lu\n", nSamples, (unsigned long)durMs);
}

// =============================================================================
//                              Comandos
// =============================================================================
void printInfo() {
  Serial.printf("INFO,%.4f,%d,%.3f,%lu,%.4f,%d,%.3f,%.3f,%d,%.3f,%lu\n",
                posCm(), nSamples, sampleIntervalUs / 1000.0f, (unsigned long)settleMs,
                backlashCm, limitsOn ? 1 : 0, limMinCm, limMaxCm,
                motorOffSampling ? 1 : 0, STEPS_PER_CM, (unsigned long)stepHalfUs);
}

void printHelp() {
  Serial.println("#m,<dx_cm>  g,<x_cm>  s  t,<dx_cm>  v,<us>  z[,cm]  p  i  n,<N>  dt,<ms>  w,<ms>  b,<cm>");
  Serial.println("#lim,<min>,<max>|on|off  e,<0|1>  c[,0|1]  h");
  Serial.println("#posicion positiva = sube el nivel");
}

void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  if (line.length() == 0) return;

  // separar por comas (máx. 4 campos)
  String f[4];
  int nf = 0, start = 0;
  while (nf < 4) {
    int c = line.indexOf(',', start);
    f[nf++] = (c < 0) ? line.substring(start) : line.substring(start, c);
    if (c < 0) break;
    start = c + 1;
  }
  for (int i = 0; i < nf; i++) f[i].trim();
  String k = f[0];

  if (k == "m" && nf == 2) {
    if (goToCm(posCm() + f[1].toFloat())) takeBurst(settleMs);
  }
  else if (k == "g" && nf == 2) {
    if (goToCm(f[1].toFloat())) takeBurst(settleMs);
  }
  else if (k == "s") { takeBurst(motorOffSampling ? 50 : 0); }
  else if (k == "t" && nf == 2) {
    long st = lroundf(f[1].toFloat() * STEPS_PER_CM);
    Serial.printf("MOVE,%.4f,%ld,%lu\n", st / STEPS_PER_CM, st,
                  (unsigned long)((uint64_t)labs(st) * 2 * stepHalfUs / 1000));
    driverEnable(true);
    stepMotor(st);
    printPos();
  }
  else if (k == "v" && nf == 2) {
    long v = f[1].toInt();
    if (v < 100 || v > 20000) { Serial.println("ERR,v fuera de rango (100..20000 us)"); return; }
    stepHalfUs = v; printInfo();
  }
  else if (k == "z") {
    float v = (nf == 2) ? f[1].toFloat() : 0.0f;
    positionSteps = lroundf(v * STEPS_PER_CM);
    printPos();
  }
  else if (k == "p") { printPos(); }
  else if (k == "i") { printInfo(); }
  else if (k == "n" && nf == 2) {
    int v = f[1].toInt();
    if (v < 1 || v > MAX_SAMPLES) { Serial.printf("ERR,n fuera de rango (1..%d)\n", MAX_SAMPLES); return; }
    nSamples = v; printInfo();
  }
  else if (k == "dt" && nf == 2) {
    float v = f[1].toFloat();
    if (v < 0.1f || v > 1000) { Serial.println("ERR,dt fuera de rango (0.1..1000 ms)"); return; }
    sampleIntervalUs = (uint32_t)(v * 1000.0f);
    printInfo();
  }
  else if (k == "w" && nf == 2) {
    long v = f[1].toInt();
    if (v < 0 || v > 60000) { Serial.println("ERR,w fuera de rango (0..60000 ms)"); return; }
    settleMs = v; printInfo();
  }
  else if (k == "b" && nf == 2) {
    float v = f[1].toFloat();
    if (v < 0 || v > 1) { Serial.println("ERR,b fuera de rango (0..1 cm)"); return; }
    backlashCm = v; printInfo();
  }
  else if (k == "lim") {
    if (nf == 2 && f[1] == "off") limitsOn = false;
    else if (nf == 2 && f[1] == "on") limitsOn = true;
    else if (nf == 3) {
      float a = f[1].toFloat(), b = f[2].toFloat();
      if (a >= b) { Serial.println("ERR,lim: min debe ser < max"); return; }
      limMinCm = a; limMaxCm = b; limitsOn = true;
    } else { Serial.println("ERR,uso: lim,<min>,<max> | lim,on | lim,off"); return; }
    printInfo();
  }
  else if (k == "e" && nf == 2) {
#if PIN_EN >= 0
    motorOffSampling = f[1].toInt() != 0;
    printInfo();
#else
    Serial.println("ERR,PIN_EN no definido en el firmware (EN cableado a GND)");
#endif
  }
  else if (k == "c") {
    continuous = (nf == 2) ? (f[1].toInt() != 0) : !continuous;   // c,1 | c,0 | c (alterna)
    Serial.printf("#continuo %s\n", continuous ? "on" : "off");
  }
  else if (k == "h") { printHelp(); }
  else { Serial.printf("ERR,comando desconocido: '%s'\n", line.c_str()); }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLine.length()) handleCommand(rxLine);
      rxLine = "";
    } else if (rxLine.length() < 64) {
      rxLine += c;
    }
  }
}

// =============================================================================
//                              Setup / Loop
// =============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  digitalWrite(PIN_STEP, LOW);
#if PIN_EN >= 0
  pinMode(PIN_EN, OUTPUT);
  driverEnable(true);
#endif
  analogReadResolution(12);                        // 0-4095
  analogSetPinAttenuation(PIN_ADC, ADC_11db);      // rango ~0.1-3.1 V
  delay(300);

  Serial.println("#Banco sensor de nivel + paso a paso (modo manual)");
  printInfo();
  printHelp();
}

void loop() {
  pollSerial();
  if (continuous && millis() - lastContMs >= CONT_PERIOD_MS) {
    lastContMs = millis();
    Serial.printf("D,%lu,%lu\n", (unsigned long)lastContMs,
                  (unsigned long)analogReadMilliVolts(PIN_ADC));
  }
}
