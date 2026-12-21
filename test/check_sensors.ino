// ============================================================
//  Frogot - prueba de sensores (ESP32-S, Arduino IDE)
//  NO mueve los servos: solo lee sensores y enciende los LEDs.
//
//  Monitor serie a 115200 baudios.
//  Librería necesaria: "VL53L0X" de Pololu (Gestor de librerías).
//
//  Pines (según tu esquema del 14/12):
//    I2C SDA = GPIO14, SCL = GPIO13 (MPU6050 0x68 + VL53L0X 0x29)
//    KW11 izq = GPIO32, KW11 der = GPIO19 (INPUT_PULLUP, pulsado = LOW)
//    Pulsador tapa = GPIO27 (INPUT_PULLUP, pulsado = LOW)
//    LED1 = GPIO33, LED2 = GPIO25, LED3 = GPIO26
//    Batería = GPIO34 (divisor 10k / (10k||10k) -> bat / 3)
//
//  Feedback con los LEDs mientras pruebas:
//    LED1 se enciende al pulsar el KW11 izq.
//    LED2 se enciende al pulsar el KW11 der.
//    LED3 se enciende al pulsar el pulsador de la tapa.
// ============================================================

#include <Wire.h>
#include <VL53L0X.h>

const int PIN_SDA = 14;
const int PIN_SCL = 13;
const int PIN_KW_IZQ = 32;
const int PIN_KW_DER = 19;
const int PIN_PULSADOR = 27;
const int PIN_LED1 = 33;
const int PIN_LED2 = 25;
const int PIN_LED3 = 26;
const int PIN_BATERIA = 34;

const uint8_t MPU_ADDR = 0x68;
const float FACTOR_DIVISOR = 3.0;
const unsigned long PERIODO_INFORME = 500;  // ms

VL53L0X laser;
bool mpuOk = false;
bool laserOk = false;

int estadoKwIzq = HIGH;
int estadoKwDer = HIGH;
int estadoPulsador = HIGH;
unsigned long ultimoInforme = 0;


// ---------------- LEDs ----------------

void probarLeds() {
  Serial.println("\n[LEDs] Encendiendo LED1, LED2 y LED3 uno a uno...");
  int leds[3] = {PIN_LED1, PIN_LED2, PIN_LED3};
  for (int vuelta = 0; vuelta < 2; vuelta++) {
    for (int i = 0; i < 3; i++) {
      digitalWrite(leds[i], HIGH);
      delay(300);
      digitalWrite(leds[i], LOW);
    }
  }
  Serial.println("[LEDs] Si no se ha encendido alguno, revisa ese LED, su resistencia de 220 y su cable.");
}


// ---------------- I2C ----------------

void escanearI2C() {
  Serial.println("\n[I2C] Escaneando bus (SDA=14, SCL=13)...");
  int encontrados = 0;
  for (uint8_t dir = 1; dir < 127; dir++) {
    Wire.beginTransmission(dir);
    if (Wire.endTransmission() == 0) {
      Serial.print("  Dispositivo en 0x");
      if (dir < 16) Serial.print("0");
      Serial.print(dir, HEX);
      if (dir == 0x68 || dir == 0x69) Serial.print("  -> MPU6050");
      if (dir == 0x29) Serial.print("  -> VL53L0X");
      Serial.println();
      encontrados++;
    }
  }
  if (encontrados == 0) {
    Serial.println("  Nada. Revisa 3,3 V, GND y que SDA/SCL no estén cruzados.");
  }
}

void escribirRegistro(uint8_t dir, uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(dir);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission();
}

uint8_t leerRegistro(uint8_t dir, uint8_t reg) {
  Wire.beginTransmission(dir);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(dir, (uint8_t)1);
  if (Wire.available()) return Wire.read();
  return 0xFF;
}


// ---------------- MPU6050 ----------------

void iniciarMPU() {
  Serial.println("\n[MPU6050] Iniciando...");
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println("  NO responde en 0x68.");
    mpuOk = false;
    return;
  }
  escribirRegistro(MPU_ADDR, 0x6B, 0x00);  // despertar (sale de sleep)
  delay(100);
  uint8_t quien = leerRegistro(MPU_ADDR, 0x75);  // WHO_AM_I
  Serial.print("  WHO_AM_I = 0x");
  Serial.println(quien, HEX);
  if (quien != 0x68) {
    Serial.println("  (Un clon puede dar 0x70, 0x72 o 0x98; si los datos salen bien, vale.)");
  }
  mpuOk = true;
}

void leerMPU() {
  if (!mpuOk) {
    Serial.println("MPU6050: no iniciado");
    return;
  }
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)14);
  if (Wire.available() < 14) {
    Serial.println("MPU6050: ERROR de lectura");
    return;
  }
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();

  int16_t ax = (b[0] << 8) | b[1];
  int16_t ay = (b[2] << 8) | b[3];
  int16_t az = (b[4] << 8) | b[5];
  int16_t t = (b[6] << 8) | b[7];
  int16_t gx = (b[8] << 8) | b[9];
  int16_t gy = (b[10] << 8) | b[11];
  int16_t gz = (b[12] << 8) | b[13];

  // Rangos por defecto: +-2 g y +-250 grados/s
  Serial.printf("MPU6050: acc[g] x=%5.2f y=%5.2f z=%5.2f | gyro[deg/s] x=%7.1f y=%7.1f z=%7.1f | T=%.1f C\n",
                ax / 16384.0, ay / 16384.0, az / 16384.0,
                gx / 131.0, gy / 131.0, gz / 131.0,
                t / 340.0 + 36.53);
}


// ---------------- VL53L0X ----------------

void iniciarLaser() {
  Serial.println("\n[VL53L0X] Iniciando...");
  laser.setTimeout(500);
  if (!laser.init()) {
    Serial.println("  NO responde en 0x29.");
    laserOk = false;
    return;
  }
  laser.startContinuous();
  laserOk = true;
  Serial.println("  OK");
}

void leerLaser() {
  if (!laserOk) {
    Serial.println("VL53L0X: no iniciado");
    return;
  }
  uint16_t mm = laser.readRangeContinuousMillimeters();
  if (laser.timeoutOccurred()) {
    Serial.println("VL53L0X: TIMEOUT");
  } else if (mm >= 8190) {
    Serial.println("VL53L0X: fuera de rango (nada delante a menos de ~1,2 m)");
  } else {
    Serial.printf("VL53L0X: %u mm\n", mm);
  }
}


// ---------------- Batería ----------------

void leerBateria() {
  long suma = 0;
  for (int i = 0; i < 16; i++) {
    suma += analogReadMilliVolts(PIN_BATERIA);
    delay(1);
  }
  float mvPin = suma / 16.0;
  float vBat = mvPin * FACTOR_DIVISOR / 1000.0;
  Serial.printf("Bateria: pin=%.0f mV -> %.2f V", mvPin, vBat);
  if (vBat < 1.0) {
    Serial.println("  (sin tension: KCD1 apagado o divisor mal)");
  } else if (vBat < 6.6) {
    Serial.println("  (BAJA, carga la LiPo)");
  } else {
    Serial.println();
  }
}


// ---------------- Entradas digitales ----------------

void avisarCambio(const char* nombre, int estado) {
  Serial.print(">>> ");
  Serial.print(nombre);
  Serial.println(estado == LOW ? ": PULSADO" : ": suelto");
}

void leerEntradas() {
  int kwIzq = digitalRead(PIN_KW_IZQ);
  int kwDer = digitalRead(PIN_KW_DER);
  int puls = digitalRead(PIN_PULSADOR);

  if (kwIzq != estadoKwIzq) {
    estadoKwIzq = kwIzq;
    avisarCambio("KW11 izq (GPIO32)", kwIzq);
  }
  if (kwDer != estadoKwDer) {
    estadoKwDer = kwDer;
    avisarCambio("KW11 der (GPIO19)", kwDer);
  }
  if (puls != estadoPulsador) {
    estadoPulsador = puls;
    avisarCambio("Pulsador tapa (GPIO27)", puls);
  }

  digitalWrite(PIN_LED1, kwIzq == LOW ? HIGH : LOW);
  digitalWrite(PIN_LED2, kwDer == LOW ? HIGH : LOW);
  digitalWrite(PIN_LED3, puls == LOW ? HIGH : LOW);
}


// ---------------- Setup y loop ----------------

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n===== Frogot: prueba de sensores =====");

  pinMode(PIN_LED1, OUTPUT);
  pinMode(PIN_LED2, OUTPUT);
  pinMode(PIN_LED3, OUTPUT);
  pinMode(PIN_KW_IZQ, INPUT_PULLUP);
  pinMode(PIN_KW_DER, INPUT_PULLUP);
  pinMode(PIN_PULSADOR, INPUT_PULLUP);
  analogSetPinAttenuation(PIN_BATERIA, ADC_11db);

  probarLeds();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  escanearI2C();
  iniciarMPU();
  iniciarLaser();

  estadoKwIzq = digitalRead(PIN_KW_IZQ);
  estadoKwDer = digitalRead(PIN_KW_DER);
  estadoPulsador = digitalRead(PIN_PULSADOR);
  avisarCambio("KW11 izq (GPIO32)", estadoKwIzq);
  avisarCambio("KW11 der (GPIO19)", estadoKwDer);
  avisarCambio("Pulsador tapa (GPIO27)", estadoPulsador);

  Serial.println("\nPulsa los finales de carrera y el pulsador: se encienden L1, L2 y L3.\n");
}

void loop() {
  leerEntradas();

  if (millis() - ultimoInforme >= PERIODO_INFORME) {
    ultimoInforme = millis();
    Serial.println("----------------------------------------");
    leerMPU();
    leerLaser();
    leerBateria();
  }
  delay(10);
}
