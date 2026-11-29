/*
  ESP32 - Banco de calibración voltaje -> nivel (cm)
  Muestreo con ADC + posicionamiento del sensor con motor paso a paso (DRV8825)

  Pin ADC: GPIO34 (ADC1_CH6). Usa pines ADC1 (32-39) para evitar
  conflictos con WiFi. GPIO34-39 son solo entrada (no usarlos como salida).

  Rango de entrada con atenuación 11 dB: ~0.1 V a ~3.1 V
  ¡NUNCA apliques más de 3.3 V al pin!

  Motor: NEMA17 1.8° (200 pasos/rev) + DRV8825, tornillo de 8 mm por vuelta.
    STEP = GPIO33, DIR = GPIO32. RESET/SLEEP a 5 V, EN a GND.
    Paso completo -> 200 pasos/vuelta / 0.8 cm por vuelta = 250 pasos/cm.
    Si cambias los jumpers M0/M1/M2 del DRV8825, cambia MICROSTEP abajo.

  Comandos (Monitor Serie / script Python a 115200, terminados en \n):
    m,<dx_cm>  -> MODO MANUAL: mueve el sensor dx cm (puede ser negativo o
                  decimal), espera 5 s y toma 100 muestras en 1 s. Ej: m,1  m,-0.5
    s          -> toma las 100 muestras en la posición actual, sin mover
    z[,<cm>]   -> define la posición actual como <cm> (0 si se omite). Ej: z  z,10
    p          -> muestra la posición actual
    c          -> activa/desactiva la impresión continua del voltaje
    h          -> muestra la ayuda

  Formato de respuesta a m,<dx>  (lo interpreta calibracion.py):
    MOVE,<dx_cm>,<pasos>,<duracion_estimada_ms>
    POS,<posicion_cm>
    WAIT,<ms>
    BEGIN,<posicion_cm>
    S,<indice>,<mV>      (x100)
    END,<n_muestras>,<duracion_ms>
  A 's' responde solo con el bloque BEGIN/S/END. A 'z' y 'p' con POS,<cm>.

  Las estadísticas (media, desviación estándar, etc.) las calcula el script Python.
*/

const int ADC_PIN = 34;

// --- Motor paso a paso (DRV8825) ---
const int   STEP_PIN            = 33;
const int   DIR_PIN             = 32;
const int   MOTOR_STEPS_PER_REV = 200;    // NEMA17 de 1.8°
const int   MICROSTEP           = 1;      // 1 = paso completo; 2, 4, 8, 16, 32 según M0/M1/M2
const float LEAD_MM_PER_REV     = 8.0;    // avance del tornillo por vuelta
const float STEPS_PER_CM        = MOTOR_STEPS_PER_REV * MICROSTEP * 10.0 / LEAD_MM_PER_REV; // 250 a paso completo
const unsigned int STEP_HALF_PERIOD_US = 800;  // medio periodo del pulso STEP (con microstep se puede bajar)
const int   DIR_POSITIVE        = HIGH;   // nivel de DIR para dx > 0. Si el sensor va al revés, pon LOW
const float MAX_MOVE_CM         = 50.0;   // rechaza movimientos mayores (protección ante errores de tipeo)
const unsigned long SETTLE_MS   = 5000;   // espera tras mover, antes de medir

long positionSteps = 0;                   // posición actual en pasos, relativa al último 'z'

// --- Configuración del muestreo ---
const int           N_SAMPLES          = 100;                                   // muestras por ráfaga
const unsigned long SAMPLE_WINDOW_MS   = 1000;                                  // duración total (1 s)
const unsigned long SAMPLE_INTERVAL_US = SAMPLE_WINDOW_MS * 1000UL / N_SAMPLES; // 10 ms entre muestras

// --- Impresión continua (desactivada por defecto para no ensuciar el protocolo) ---
const unsigned long PRINT_INTERVAL_MS = 500;
bool continuous = false;
unsigned long lastPrint = 0;

uint32_t samplesMv[N_SAMPLES];

// --- Buffer de línea para comandos ---
char rxBuf[32];
uint8_t rxLen = 0;

// Lee el voltaje en mV (usa la calibración de fábrica del ESP32)
uint32_t readMilliVolts() {
  return analogReadMilliVolts(ADC_PIN);
}

float positionCm() {
  return positionSteps / STEPS_PER_CM;
}

void printPosition() {
  Serial.printf("POS,%.3f\n", positionCm());
}

void printHelp() {
  Serial.println(F("\n=== Comandos ==="));
  Serial.println(F("m,<dx_cm> : mover dx cm, esperar 5 s y tomar 100 muestras (ej: m,1  m,-0.5)"));
  Serial.println(F("s         : tomar 100 muestras aqui, sin mover"));
  Serial.println(F("z[,<cm>]  : definir la posicion actual (0 por defecto)"));
  Serial.println(F("p         : mostrar la posicion actual"));
  Serial.println(F("c         : activar/desactivar lectura continua"));
  Serial.println(F("h         : ayuda\n"));
}

// Mueve 'steps' pasos (el signo da el sentido) y actualiza la posición
void moveSteps(long steps) {
  if (steps == 0) return;
  digitalWrite(DIR_PIN, steps > 0 ? DIR_POSITIVE : !DIR_POSITIVE);
  delayMicroseconds(5);                         // setup de DIR del DRV8825 (>650 ns)
  long n = labs(steps);
  for (long i = 0; i < n; i++) {
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(STEP_HALF_PERIOD_US);
    digitalWrite(STEP_PIN, LOW);
    delayMicroseconds(STEP_HALF_PERIOD_US);
  }
  positionSteps += steps;
}

void takeSamples(const char* levelStr) {
  unsigned long t0 = micros();
  unsigned long nextTime = t0;

  // Se muestrea primero y se imprime después, para que el Serial no afecte el timing
  for (int i = 0; i < N_SAMPLES; i++) {
    // Espera activa hasta el instante exacto de la siguiente muestra
    while ((long)(micros() - nextTime) < 0) { }
    samplesMv[i] = readMilliVolts();
    nextTime += SAMPLE_INTERVAL_US;
  }

  unsigned long elapsedMs = (micros() - t0) / 1000UL;

  Serial.printf("BEGIN,%s\n", levelStr);
  for (int i = 0; i < N_SAMPLES; i++) {
    Serial.printf("S,%d,%lu\n", i, (unsigned long)samplesMv[i]);
  }
  Serial.printf("END,%d,%lu\n", N_SAMPLES, elapsedMs);
}

// Muestrea en la posición actual, etiquetando el bloque con esa posición
void sampleHere() {
  char label[16];
  snprintf(label, sizeof(label), "%.3f", positionCm());
  takeSamples(label);
}

// Modo manual: mover dx cm -> esperar SETTLE_MS -> muestrear
void manualMove(float dxCm) {
  long steps = lroundf(dxCm * STEPS_PER_CM);
  unsigned long moveMs = (unsigned long)(labs(steps) * 2UL * STEP_HALF_PERIOD_US / 1000UL);

  Serial.printf("MOVE,%.3f,%ld,%lu\n", dxCm, steps, moveMs);
  moveSteps(steps);
  printPosition();

  Serial.printf("WAIT,%lu\n", SETTLE_MS);
  delay(SETTLE_MS);

  // Descarta lo que haya llegado por serial durante el movimiento/espera,
  // para que un comando tecleado a destiempo no se ejecute después
  while (Serial.available()) Serial.read();
  rxLen = 0;

  sampleHere();
}

// Devuelve true si el texto contiene exactamente un número (y lo deja en *out)
bool parseNumber(char* p, float* out) {
  while (*p == ',' || *p == ' ') p++;           // acepta "m,1" y "m 1"
  char* endp;
  float v = strtof(p, &endp);
  if (endp == p) return false;
  while (*endp == ' ') endp++;
  if (*endp != '\0') return false;              // basura después del número
  *out = v;
  return true;
}

void handleCommand(char* line) {
  // Quitar espacios finales
  int len = strlen(line);
  while (len > 0 && line[len - 1] == ' ') line[--len] = '\0';
  if (len == 0) return;

  switch (line[0]) {
    case 'm': case 'M': {
      float dx;
      if (!parseNumber(line + 1, &dx)) {
        Serial.println(F("ERR,uso: m,<dx_cm>  (ej: m,1  m,-0.5)"));
      } else if (fabsf(dx) > MAX_MOVE_CM) {
        Serial.printf("ERR,movimiento mayor que %.1f cm\n", MAX_MOVE_CM);
      } else {
        manualMove(dx);
        lastPrint = millis();
      }
      break;
    }
    case 's': case 'S':
      sampleHere();
      lastPrint = millis();
      break;
    case 'z': case 'Z': {
      float cm = 0.0;
      if (line[1] != '\0' && !parseNumber(line + 1, &cm)) {
        Serial.println(F("ERR,uso: z  o  z,<cm>"));
        break;
      }
      positionSteps = lroundf(cm * STEPS_PER_CM);
      printPosition();
      break;
    }
    case 'p': case 'P':
      printPosition();
      break;
    case 'c': case 'C':
      continuous = !continuous;
      Serial.println(continuous ? F("Lectura continua: ON") : F("Lectura continua: OFF"));
      break;
    case 'h': case 'H':
      printHelp();
      break;
    default:
      Serial.print(F("ERR,comando desconocido: "));
      Serial.println(line);
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, DIR_POSITIVE);

  analogReadResolution(12);                        // 0-4095
  analogSetPinAttenuation(ADC_PIN, ADC_11db);      // rango ~0-3.1 V

  Serial.printf("ESP32 ADC + motor listo. %.1f pasos/cm (microstep %d)\n", STEPS_PER_CM, MICROSTEP);
  printHelp();
}

void loop() {
  // --- Comandos por serial (se acumulan hasta fin de línea) ---
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';
        rxLen = 0;
        handleCommand(rxBuf);
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = ch;
    }
  }

  // --- Lectura continua del voltaje ---
  if (continuous && millis() - lastPrint >= PRINT_INTERVAL_MS) {
    lastPrint = millis();
    uint32_t mv = readMilliVolts();
    Serial.printf("Voltaje: %.3f V  (%lu mV)\n", mv / 1000.0, (unsigned long)mv);
  }
}
