// Escáner I2C (actividad de la sección 6): lista las direcciones que responden.
// Esperado con la BMI160: 0x68 (SAO a GND) o 0x69 (SAO a VCC).
// Con el GY-271 (parte 2): 0x0D = QMC5883L, 0x1E = HMC5883L.
#include <Wire.h>
void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(21, 22);          // SDA, SCL del ESP32 DevKit V1
  Wire.setClock(400000);
}
void loop() {
  Serial.println("Escaneando bus I2C...");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {   // el esclavo respondió con ACK
      Serial.printf("  dispositivo en 0x%02X\n", a);
      n++;
    }
  }
  Serial.printf("%d dispositivo(s)\n\n", n);
  delay(3000);
}
