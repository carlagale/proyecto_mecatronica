
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <VL53L0X.h>        // libreria «VL53L0X» de Pololu (Gestor de librerias)
#include <math.h>
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3 && CONFIG_IDF_TARGET_ESP32
#include "soc/ledc_struct.h"
#define FAST_PWM_WRITE 1
#endif
#include "plan_subida.h"
#include <WiFi.h>
#include <ArduinoOTA.h>
#include "web_ui.h"               // interfaz web con botones: http://192.168.4.1

// ----------------------------------- WiFi (19/12) -----------------------------------------------------
// El ESP32 crea su propia red WiFi. Conectate a ella y abre un terminal: «nc 192.168.4.1 23» (Linux/Mac) o una app
// de telnet en el movil (192.168.4.1, puerto 23). Los comandos son los mismos que en el Monitor Serie y todo lo que
// escribe el robot sale por los dos sitios. Tambien se puede grabar el programa por WiFi (OTA): en el Arduino IDE,
// Herramientas > Puerto > «frogot at 192.168.4.1» (contrasena OTA = la de la red).
const char* const WIFI_NAME = "Frogot";
const char* const WIFI_PASS = "frogot2026";                   // minimo 8 caracteres
WiFiServer telnetServer(23);
WiFiClient telnetClient;

// Imprime a la vez por el USB y por el terminal WiFi (si hay alguien conectado)
class SerialYWifi : public Print {
 public:
  size_t write(uint8_t c) override {
    webCapture(c);
    Serial.write(c);
    if (telnetClient && telnetClient.connected()) {
      telnetClient.write(c);
    }
    return 1;
  }
  size_t write(const uint8_t* buffer, size_t size) override {
    webCapture(buffer, size);
    Serial.write(buffer, size);
    if (telnetClient && telnetClient.connected()) {
      telnetClient.write(buffer, size);
    }
    return size;
  }
};
SerialYWifi Out;

// ----------------------------------- Pines (placa perforada del 9/12) --------------------------------
enum ServoIndex { HI = 0, HD, CA, RO, CI, CD, NUM_SERVOS };
const int PIN_SERVO[NUM_SERVOS] = {16, 4, 17, 21, 23, 22};   // hombro izq, hombro der, cadera, rodilla, codo izq, codo der
const char* const SERVO_ID[NUM_SERVOS] = {"hi", "hd", "ca", "ro", "ci", "cd"};
const char* const SERVO_NAME[NUM_SERVOS] = {"hombro izq", "hombro der", "cadera", "rodilla", "codo izq", "codo der"};
const int NUM_JOINTS = 4;                                     // los 4 MG996R (indices 0..3)
const int NUM_ELBOWS = 2;                                     // codo 0 = izquierdo (CI), codo 1 = derecho (CD)
// GPIO 32 y 19 quedan libres (12/12: sin KW11 en los codos)
const int PIN_SDA = 14;                                       // VL53L0X (a 3,3 V) y MPU6050
const int PIN_SCL = 13;
const int PIN_LED_RED = 33;                                   // L1 rojo: obstaculo cerca (parpadeando: bateria)
const int PIN_LED_BLUE = 25;                                  // L2 azul (antes amarillo): fijo = anda, parpadea = sube
const int PIN_LED_GREEN = 26;                                 // L3 verde: escalon subido
const int PIN_BUTTON = 27;                                    // pulsador de la tapa a GND
const bool HAS_BUTTON = false;                                // 19/12: Elias ha quitado el pulsador. Con false no se lee
                                                              // (un cable suelto en el GPIO 27 no puede parar el robot)
const int PIN_BATTERY = 34;                                   // bateria / 3 (R1 10k arriba, R2||R3 abajo)

// ----------------------------------- Constantes ------------------------------------------------------
const int TICK_MS = 20;                                       // 50 Hz, el periodo de los servos
const int PWM_FREQ = 50;
const int PWM_BITS = 14;
const float PULSE_MIN = 500.0f;
const float PULSE_MAX = 2500.0f;

// Rango de cada articulacion (CAD paso a paso): no se manda nada fuera aunque lo pida el plan
const float JOINT_MIN[NUM_JOINTS] = {-78.0f, -78.0f, 47.0f, 10.0f};
const float JOINT_MAX[NUM_JOINTS] = {93.0f, 93.0f, 250.0f, 172.0f};

// Postura de reposo = la de la foto de Elias (14/12): brazos hacia delante con los antebrazos alineados y apoyados en
// el suelo, y la pata trasera recogida hacia delante por encima del lomo. Se coloca a mano antes de encender: asi al
// encender los servos casi no saltan. Desde aqui, al andar, los brazos suben y la pata baja detras (en 1,5 s).
// Si al encender algun servo da un salto, ajusta estos tres numeros a como lo colocas (comando «angle»).
// 16/12 (MuJoCo, codos fijos): postura de reposo = brazos ARRIBA y manos (antebrazos) APOYADAS en el suelo por delante
// del morro. Se coloca a mano antes de encender: asi el codo queda en un angulo conocido (el de salida del plan) sin
// medir nada, y al andar casi no se mueve (solo sube las manos walkRaiseDeg grados).
const float REST_SHOULDER = PLAN[0].shoulder;
const float REST_HIP = 65.0f;                            // la cadera no baja de 65 (montada a 155)
const float REST_KNEE = 50.0f;                           // 16/12: con 40 la tibia sube y mide 251 mm de alto

const float ELBOW_KP = 3.0f;                                  // grados/s de correccion por grado de error
const float ELBOW_TOL_DEG = 5.0f;                             // parado: no corrige errores menores
// 19/12 (video de la prueba real): con un pulso entre la parada y 100 us el MG90S 360 NO va despacio: gira casi tan
// deprisa como con 100 us, y el firmware creia que iba a 2-20 grados/s. En la subida los codos se embalaban, daban
// media vuelta por arriba, se clavaban en el suelo por detras y ponian el robot de pie. Ahora el pulso minimo es el
// de 100 us (velocidad medida) y lo lento se hace a rafagas: BURST_TICKS ciclos de 20 ms girando y luego parado.
const float LENTO_RATE = 15.0f;                               // grados/s de la prueba «slow» (como la fase 2 de la subida)
// 19/12 (MuJoCo con codos realistas): en las fases 2, 3 y 4 los antebrazos hacen de puntales con la mano plantada en
// el suelo, cerca del rincon con la tabica. Si el codo se queda corto (mas cerrado que el plan), el puntal se inclina
// hacia atras, la mano resbala y el cuerpo no llega a apoyar las bolas en la huella (se cae hacia atras en la fase 4).
// Por eso en esas fases el codo se manda ELBOW_LEAD grados MAS ABIERTO que el plan: la mano empuja hacia la tabica,
// que hace de tope, y el puntal queda bien plantado. Al acabar (fase 5) se da por bueno el angulo del plan.
// En la simulacion sube con cualquier valor entre 8 y 25; sin adelanto (0) solo sube la mitad de las veces.
const float ELBOW_LEAD = 15.0f;
const uint8_t PHASE_ELBOW_LEAD[] = {0, 0, 1, 1, 1, 0, 0, 0, 0, 0};   // indice = fase de plan_subida.h
const float ELBOW_LEAD_RATE = 10.0f;
// v8: desde la fase 5 los antebrazos van hacia atras, pegados al cuerpo. Si en el robot real quedan caidos (por debajo
// de la horizontal) o demasiado levantados, «back <grados>» suma ese giro a los codos en las fases 5 a 7
// (negativo = mas giro hacia atras y arriba). Se quita solo al pasar los antebrazos delante (fase 8).
const uint8_t PHASE_ELBOW_BACK[] = {0, 0, 0, 0, 0, 1, 1, 1, 0, 0};
float elbowBackDeg = 0.0f;                          // grados/s con los que entra el adelanto
// v9: cabeceo extra del cuerpo durante la subida. Con las manos y el pie plantados, sumar lo mismo al hombro y a la
// cadera gira el cuerpo alrededor del eje hombros-cadera (estan a la misma distancia del morro, 110 mm): cada grado
// sube o baja el morro 1,9 mm sin mover los apoyos.
//  - «tilt»: morro ARRIBA mientras cruza el canto (entra en los ultimos 4 s de la fase 2 y sale a mitad de la 3).
//  - «settle»: morro ABAJO al final del avance (fase 3) y mientras recoloca el pie (fase 4); se quita en la fase 5.
//    Si el escalon ya sujeta el morro, lo que hace es levantar un poco la cola: no fuerza nada.
float crossTiltDeg = 6.0f;
float settleTiltDeg = 5.0f;
const float CROSS_TILT_IN_S = 4.0f;
const int BURST_TICKS = 2;                                    // una rafaga dura como minimo 2 ciclos (40 ms)
const int ELBOW_MIN_K = 1;                                    // punto de la tabla que hace de pulso minimo (1 = 100 us)
// Sin KW11 el cero se pone a ojo. En MuJoCo sube si el antebrazo real queda entre 12 grados por debajo y 4 por
// encima de lo que cree el firmware: se desplaza el plan 4 grados para quedar en el centro (+-8 de margen).
const float ELBOW_PLAN_SHIFT = -4.0f;
const int MEASURE_TURNS = 5;                                  // vueltas que se cronometran con «measure»
const uint32_t MEASURE_TIMEOUT_MS = 30000;

const float BAT_PRESENT_V = 5.0f;                             // por debajo: no hay bateria (solo USB)
const float BAT_WARN_V = 7.2f;                                // 3,6 V por celda: LED rojo parpadea
const float BAT_CUTOFF_V = 6.9f;                              // 3,45 V por celda (filtrado): corte
const uint32_t BAT_CUTOFF_MS = 2000;                          // tiempo seguido por debajo del corte
// 14/12: GPIO34 no lee la tension (0,43 V con 7,4 V en la fuente). Mientras no se arregle el divisor, true = no
// mira la bateria y arranca solo al encender sin escribir nada. OJO: sin corte por bateria baja. Con el divisor
// arreglado, ponlo a false.
const bool IGNORE_BATTERY_AT_BOOT = true;

// Marcha en llano (14/12, probada en MuJoCo): el cuerpo se arrastra sobre las bolas de la barriga y la pata
// trasera rema. Pie trasero en coordenadas del cuerpo (mm): x desde el morro (hacia atras negativo), z desde el suelo.
const float HIP_X = -110.0f;                                  // eje de la cadera respecto al morro
const float HIP_Z = 14.8f;                                    // 12,9 + 1,9 que asoman las bolas
const float THIGH_L = 105.0f;
const float TIBIA_L = 137.2f;
const float FOOT_R = 8.0f;                                    // radio del pie en T
const float WALK_FRONT_X = -175.0f;                           // donde baja el pie
const float WALK_STROKE = 30.0f;                              // 16/12: remada maxima (con 50 se sale del cubo)
const float WALK_LOSS_MM = 15.0f;                             // 16/12 (MuJoCo, sin bolas): avance = 1,07 x (paso - 15)
const float HANDS_DOWN_GAP_MM = 90.0f;                        // v7: a menos de 10 cm del escalon las manos van por el suelo
float walkRaiseDeg = 12.0f;                                   // v7: «hands <grados>»: lo que se levantan para andar (0 = nada)
const float WALK_PRESS = 5.0f;                                // el pie se manda 5 mm por debajo del suelo
const float WALK_HOVER = 15.0f;                               // altura del pie al volver
const float WALK_STANCE_S = 1.0f;                             // segundos por remada de 50 mm
const float WALK_SWING_S = 0.6f;
const float WALK_SHOULDER = 85.0f;                            // brazos arriba
const float WALK_GAIN = 1.07f;                                // el cuerpo avanza ~1,07 veces la remada (MuJoCo)
const int WALK_MAX_STEPS = 60;
// Hueco morro-tabica con el que para de andar y empieza la subida. No puede ser menos de ~50 mm: al pasar a la
// postura de salida el antebrazo gira por delante (llega 36 mm por delante del morro, mas el pie) y chocaria con
// la tabica. En MuJoCo la subida sale igual empezando con el morro entre 17 y 60 mm de la tabica.
const float CLIMB_GAP_MM = 40.0f;                             // 19/12: 40 (con 26 las manos, por delante del morro, tocaban la tabica y lo echaban atras)
const float APPROACH_MM = 200.0f;                             // a menos de esto: pasos cortos hasta CLIMB_GAP_MM

const uint32_t LONG_PRESS_MS = 1500;
const uint32_t COUNTDOWN_MS = 3000;

// ----------------------------------- Calibracion (se guarda en la flash) -----------------------------
const uint32_t CONFIG_VERSION = 3;

struct Config {
  uint32_t version;
  float centerDeg[NUM_JOINTS];      // angulo de la articulacion con el servo a 1500 us (montaje)
  float usPerDeg[NUM_JOINTS];       // microsegundos por grado del MG996R
  float sign[NUM_SERVOS];           // +1 / -1: sentido de giro (los lados izquierdos van en espejo)
  float trimUs[NUM_SERVOS];         // ajuste fino en us (en los codos: pulso de parada respecto a 1500)
  float elbowSpinUs[NUM_ELBOWS];    // cuanto se aparta el pulso de la parada para girar (y para medir)
  float elbowDeadbandUs[NUM_ELBOWS];// zona muerta: por debajo de esto el MG90S 360 no gira
  float elbowSpeedNeg[NUM_ELBOWS];  // grados/s hacia codo negativo
  float elbowSpeedPos[NUM_ELBOWS];  // grados/s hacia codo positivo
  float batteryFactor;              // tension de bateria / tension en el pin
  float speedFactor;                // 1 = plan a su velocidad (40 s); 0,5 = la mitad de rapido
  float laserOffsetMm;              // lo que mide el laser con el morro pegado a la pared
  bool autoStart;                   // al encender: 3 s, anda hasta el escalon y sube
};

Config cfg;
Preferences prefs;

// Freno de los codos (idea de Elias, 14/12): un MG90S de 360 a 1500 us no aguanta la posicion, solo la friccion de
// sus engranajes. Con «brake <codo> <us>» el codo parado recibe un pulso que cambia de sentido cada 20 ms
// (1500+us, 1500-us, ...): un temblor rapido de ida y vuelta que no deberia moverlo en conjunto. 0 = sin freno.
// Se guarda con «save». POR PROBAR en el robot: empuja el antebrazo con la mano con 0, 60, 100 y 150 y quedate
// con el que mas cueste mover sin que el antebrazo se vaya girando solo hacia un lado.
float elbowHoldUs[2] = {0.0f, 0.0f};
// 15/12: correccion fina de la tabla de velocidad de cada codo, por sentido ([codo][0 = paso positivo, 1 = negativo]).
// Si «step ci 360» se pasa X grados: «scale ci» con (360 + X) / 360. Si le falta, menor que 1. Se guarda con «save».
float elbowScale[2][2] = {{1.0f, 1.0f}, {1.0f, 1.0f}};
bool elbowHoldFlip[2] = {false, false};
// 19/12: lo que gira de verdad el codo en una rafaga corta respecto a lo que dice la tabla (al arrancar tarda en coger
// velocidad). Se mide con «slow <codo> 180»: si gira X grados de verdad, «burst <codo>» con X / 180. Se guarda.
// 20/12 (ESP32 nuevo, sin nada guardado): lo que midio Elias el 19/12 va por defecto: ci 1,0 y cd 1,55.
const float BURST_DEFAULT[2] = {1.0f, 1.55f};
float burstScale[2] = {BURST_DEFAULT[0], BURST_DEFAULT[1]};

void setDefaults() {
  cfg.version = CONFIG_VERSION;
  // Montaje: hombro a 1500 us = +10 grados, cadera a 1500 us = 155 (un diente del cuerno por debajo de lo que
  // decia la guia: con 170 no llega a los 48 grados del arranque y en MuJoCo vuelca), rodilla centrada (90)
  cfg.centerDeg[HI] = 10.0f;
  cfg.centerDeg[HD] = 10.0f;
  cfg.centerDeg[CA] = 155.0f;                               // 10/12: 155 y no 170 (simulacion MuJoCo)
  cfg.centerDeg[RO] = 90.0f;
  for (int i = 0; i < NUM_JOINTS; i++) {
    cfg.usPerDeg[i] = 2000.0f / 180.0f;                       // 500..2500 us = 180 grados (medir)
  }
  const float defaultSign[NUM_SERVOS] = {-1.0f, 1.0f, 1.0f, 1.0f, -1.0f, 1.0f};
  for (int i = 0; i < NUM_SERVOS; i++) {
    cfg.sign[i] = defaultSign[i];
    cfg.trimUs[i] = 0.0f;
  }
  for (int e = 0; e < NUM_ELBOWS; e++) {
    cfg.elbowSpinUs[e] = 300.0f;
    cfg.elbowDeadbandUs[e] = 75.0f;                          // «zone ci 90» si no arranca
    cfg.elbowSpeedNeg[e] = 400.0f;                            // supuesto: usa «measure ci» / «measure cd»
    cfg.elbowSpeedPos[e] = 400.0f;
  }
  cfg.batteryFactor = 3.0f;
  cfg.speedFactor = 1.0f;
  cfg.laserOffsetMm = 34.0f;                                 // 20/12: lo que midio Elias en su robot (antes 6)
  cfg.autoStart = true;
}

void loadConfig() {
  setDefaults();
  prefs.begin("frogot", false);
  Config stored;
  size_t length = prefs.getBytes("cfg", &stored, sizeof(stored));
  if (length == sizeof(stored) && stored.version == CONFIG_VERSION) {
    cfg = stored;
    Out.println("Calibracion cargada de la flash.");
  } else {
    Out.println("Sin calibracion guardada: valores por defecto.");
  }
  elbowHoldUs[0] = prefs.getFloat("frenoci", 0.0f);
  elbowHoldUs[1] = prefs.getFloat("frenocd", 0.0f);
  elbowScale[0][0] = prefs.getFloat("escci+", 1.0f);
  elbowScale[0][1] = prefs.getFloat("escci-", 1.0f);
  elbowScale[1][0] = prefs.getFloat("esccd+", 1.0f);
  elbowScale[1][1] = prefs.getFloat("esccd-", 1.0f);
  burstScale[0] = prefs.getFloat("rafci", BURST_DEFAULT[0]);
  burstScale[1] = prefs.getFloat("rafcd", BURST_DEFAULT[1]);
  walkRaiseDeg = prefs.getFloat("manos", 12.0f);
  crossTiltDeg = prefs.getFloat("inclina", 6.0f);
  settleTiltDeg = prefs.getFloat("asienta", 5.0f);
  elbowBackDeg = prefs.getFloat("atras", 0.0f);
}

void saveConfig() {
  prefs.putBytes("cfg", &cfg, sizeof(cfg));
  prefs.putFloat("frenoci", elbowHoldUs[0]);
  prefs.putFloat("frenocd", elbowHoldUs[1]);
  prefs.putFloat("escci+", elbowScale[0][0]);
  prefs.putFloat("escci-", elbowScale[0][1]);
  prefs.putFloat("esccd+", elbowScale[1][0]);
  prefs.putFloat("esccd-", elbowScale[1][1]);
  prefs.putFloat("rafci", burstScale[0]);
  prefs.putFloat("rafcd", burstScale[1]);
  prefs.putFloat("manos", walkRaiseDeg);
  prefs.putFloat("inclina", crossTiltDeg);
  prefs.putFloat("asienta", settleTiltDeg);
  prefs.putFloat("atras", elbowBackDeg);
  Out.println("Calibracion guardada.");
}

// ----------------------------------- Estado ----------------------------------------------------------
enum Mode { MODE_NO_BATTERY, MODE_REST, MODE_READY, MODE_STOPPED, MODE_DONE, MODE_FAULT };
const char* const MODE_NAME[] = {"SIN BATERIA", "REPOSO", "PREPARADO", "PARADO", "PELDANO SUBIDO", "FALLO BATERIA"};

struct Elbow {
  float estimate;     // angulo estimado (grados, varias vueltas)
  float target;
  float rate;         // grados/s que se cree que gira con el pulso mandado
  float feedForward;  // grados/s que pide el plan en este tramo
  bool manual;        // pulso puesto a mano («us», «measure»): el control no lo toca
  int burstLeft;      // ciclos que le quedan a la rafaga en curso
  float burstDelta;   // pulso (respecto a la parada, con signo de codo) de la rafaga en curso
  float burstRate;    // grados/s de la rafaga en curso
};

Mode mode = MODE_NO_BATTERY;
float currentDeg[NUM_JOINTS] = {REST_SHOULDER, REST_SHOULDER, REST_HIP, REST_KNEE};
float lastPulse[NUM_SERVOS] = {0, 0, 0, 0, 0, 0};
bool clampWarned[NUM_JOINTS] = {false, false, false, false};
Elbow elbows[NUM_ELBOWS];
bool servosLive = false;      // hay pulsos en los MG996R
bool busy = false;            // dentro de un movimiento (el pulsador y «stop» abortan)
bool abortRequested = false;
bool batteryFault = false;
bool ignoreBattery = IGNORE_BATTERY_AT_BOOT;
bool countdown = false;
// v12: lo que esta haciendo el robot, para los LEDs. Lo ponen walkStep/walkToStep (andar) y followPlan (subir) y lo
// quita endMotion. obstacleNear: andando, el laser ha visto algo a menos de APPROACH_MM (se queda puesto hasta subir).
enum LedTask { LED_TASK_NONE, LED_TASK_WALK, LED_TASK_CLIMB };
LedTask ledTask = LED_TASK_NONE;
bool obstacleNear = false;
bool elbowsReferenced = false; // se ha puesto el cero de los codos (a mano) desde que se encendio

bool handsUp = false;          // manos levantadas para andar: los codos parados van SIN pulsos (v9)
float elbowTurns = 0.0f;       // vueltas enteras (x 360) que se suman al plan para no deshacer giros
bool markMode = false;         // «measure»: el boton o Enter marcan el paso de la marca
bool markFlag = false;
VL53L0X laser;
bool laserOk = false;
float batteryVolts = 0.0f;
uint32_t belowCutoffSince = 0;
uint32_t belowPresentSince = 0;

// Pulsador
bool buttonStable = false;
bool buttonLastRaw = false;
uint32_t buttonPressedAt = 0;
bool longFired = false;
bool pressDuringMotion = false;   // la pulsacion que para no cuenta luego como corta ni larga
enum ButtonEvent { EVENT_NONE, EVENT_SHORT, EVENT_LONG };
ButtonEvent buttonEvent = EVENT_NONE;

// Serie
String serialLine;
bool lineReady = false;

void servosOff();
void laserService();

// ----------------------------------- PWM de los servos -----------------------------------------------
void pwmAttach(int index) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(PIN_SERVO[index], PWM_FREQ, PWM_BITS, index);  // canal LEDC = indice del servo (0..5, alta velocidad)
#else
  ledcSetup(index, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_SERVO[index], index);
#endif
}

void pwmWriteUs(int index, float us) {
  uint32_t duty = 0;
  if (us > 0.0f) {
    duty = (uint32_t)(us * ((1 << PWM_BITS) - 1) / 20000.0f + 0.5f);
  }
#if defined(FAST_PWM_WRITE)
  // 15/12: ledcWrite (core 3.x / IDF 5.5) se queda esperando ~20 ms al siguiente periodo en cada llamada: con 2 codos
  // el ciclo de control duraba 40 ms (y en la subida, con 6 servos, ~120 ms). Se escribe el registro del canal
  // directamente (como hace el driver por dentro): el pulso nuevo sale en el siguiente periodo, sin esperar.
  LEDC.channel_group[0].channel[index].duty.duty = duty << 4;
  LEDC.channel_group[0].channel[index].conf1.val = (1u << 31) | (1u << 30) | (1u << 20) | (1u << 10);  // start, inc, num=1, cycle=1
#elif defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_SERVO[index], duty);
#else
  ledcWrite(index, duty);
#endif
  lastPulse[index] = us;
}

// ----------------------------------- Articulaciones MG996R -------------------------------------------
float jointToPulse(int joint, float degrees) {
  return 1500.0f + cfg.trimUs[joint] + cfg.sign[joint] * (degrees - cfg.centerDeg[joint]) * cfg.usPerDeg[joint];
}

float pulseToJoint(int joint, float us) {
  return cfg.centerDeg[joint] + (us - 1500.0f - cfg.trimUs[joint]) / (cfg.sign[joint] * cfg.usPerDeg[joint]);
}

void resetClampWarnings() {
  for (int i = 0; i < NUM_JOINTS; i++) {
    clampWarned[i] = false;
  }
}

// Manda la articulacion a un angulo, recortado al rango del CAD y a 500..2500 us
void writeJoint(int joint, float degrees) {
  float wanted = degrees;
  degrees = constrain(degrees, JOINT_MIN[joint], JOINT_MAX[joint]);
  float us = jointToPulse(joint, degrees);
  if (us < PULSE_MIN || us > PULSE_MAX) {
    us = constrain(us, PULSE_MIN, PULSE_MAX);
    degrees = pulseToJoint(joint, us);
  }
  if (fabsf(degrees - wanted) > 1.0f && !clampWarned[joint]) {
    clampWarned[joint] = true;
    Out.printf("AVISO: %s pide %.1f pero solo llega a %.1f (rango o tope del servo)\n",
                  SERVO_NAME[joint], wanted, degrees);
  }
  currentDeg[joint] = degrees;
  pwmWriteUs(joint, us);
}

void writeShoulders(float degrees) {
  writeJoint(HI, degrees);
  writeJoint(HD, degrees);
}

// ----------------------------------- Codos MG90S 360 -------------------------------------------------
int elbowServo(int elbow) {
  return CI + elbow;
}

void elbowSpin(int elbow, int direction) {
  int servo = elbowServo(elbow);
  float us = 1500.0f + cfg.trimUs[servo] + cfg.sign[servo] * direction * cfg.elbowSpinUs[elbow];
  pwmWriteUs(servo, us);
}

void elbowStop(int elbow) {
  elbows[elbow].rate = 0.0f;
  elbows[elbow].feedForward = 0.0f;
  elbows[elbow].burstLeft = 0;
  elbowSpin(elbow, 0);
}

void stopElbows() {
  handsUp = false;
  for (int e = 0; e < NUM_ELBOWS; e++) {
    elbows[e].manual = false;
    elbows[e].target = elbows[e].estimate;
    elbowStop(e);
  }
}

// 15/12: velocidad REAL de cada codo segun lo que se aparta el pulso de 1500, medida en el robot cronometrando 5
// vueltas con «us» (fuente a 7,4 V). El MG90S 360 no es lineal: con +100 us ya va a mas de la mitad de la velocidad
// de +300 us, y el modelo lineal de antes hacia que el codo se pasara ~2,5 veces. Entre la zona muerta («zone») y
// 100 us se interpola en linea recta desde 0 grados/s (ese tramo no esta medido). Si cambias de servo o de voltaje,
// vuelve a medir y cambia estos numeros. «elbowspeed» y «measure» ya no cambian el control (solo se muestran).
const int ELBOW_TABLE_N = 4;
const float ELBOW_TABLE_US[ELBOW_TABLE_N] = {0.0f, 100.0f, 200.0f, 300.0f};  // el primero se cambia por «zone»
// [codo][lado][punto]; lado 0 = pulso por DEBAJO de 1500 (1400, 1300, 1200), lado 1 = por ENCIMA (1600, 1700, 1800)
const float ELBOW_TABLE_SPEED[NUM_ELBOWS][2][ELBOW_TABLE_N] = {
  {{0.0f, 164.0f, 256.0f, 390.0f}, {0.0f, 194.0f, 319.0f, 430.0f}},  // ci (codo izquierdo; lado >1500 medido con video)
  {{0.0f, 341.0f, 460.0f, 619.0f}, {0.0f, 320.0f, 489.0f, 647.0f}},  // cd (codo derecho)
};

// Cuanto hay que apartar el pulso de la parada para girar a «rate» grados/s (con signo de codo). En *actual deja la
// velocidad que se consigue de verdad: si se pide mas de la maxima medida, va a la maxima; si se pide MENOS de la
// minima medida (la de 100 us), va a esa (19/12: por debajo de 100 us no se sabe a cuanto gira; quien llama hace
// rafagas para ir mas despacio).
float elbowOffsetFor(int e, float rate, float* actual) {
  int side = (cfg.sign[elbowServo(e)] * rate < 0.0f) ? 0 : 1;
  const float* table = ELBOW_TABLE_SPEED[e][side];
  float scale = elbowScale[e][rate > 0.0f ? 0 : 1];
  float v[ELBOW_TABLE_N];
  for (int k = 0; k < ELBOW_TABLE_N; k++) {
    v[k] = table[k] * scale;
  }
  float speed = fabsf(rate);
  if (speed >= v[ELBOW_TABLE_N - 1]) {
    *actual = v[ELBOW_TABLE_N - 1];
    return ELBOW_TABLE_US[ELBOW_TABLE_N - 1];
  }
  if (speed <= v[ELBOW_MIN_K]) {
    *actual = v[ELBOW_MIN_K];
    return ELBOW_TABLE_US[ELBOW_MIN_K];
  }
  *actual = speed;
  for (int k = ELBOW_MIN_K + 1; k < ELBOW_TABLE_N; k++) {
    if (speed <= v[k]) {
      float u = (speed - v[k - 1]) / (v[k] - v[k - 1]);
      return ELBOW_TABLE_US[k - 1] + u * (ELBOW_TABLE_US[k] - ELBOW_TABLE_US[k - 1]);
    }
  }
  return ELBOW_TABLE_US[ELBOW_TABLE_N - 1];
}

// Velocidad minima a la que puede girar el codo hacia ese lado (la medida con 100 us)
float elbowCruise(int e, float direction) {
  float actual = 0.0f;
  elbowOffsetFor(e, copysignf(1.0f, direction), &actual);
  return actual;
}

// Error por debajo del cual el codo parado no arranca: media rafaga (asi la rafaga lo deja mas cerca, no mas lejos)
float elbowStartTol(int e, float error) {
  return fmaxf(ELBOW_TOL_DEG, 0.5f * elbowCruise(e, error) * burstScale[e] * BURST_TICKS * TICK_MS / 1000.0f);
}

// ----------------------------------- Control de los codos (19/12) -------------------------------------
// Sin encoder: el angulo se estima sumando lo que se cree que gira. Reglas:
//  - Si el error pasa de media rafaga, gira hacia el objetivo. La velocidad es la que pide el plan mas la correccion
//    proporcional, pero NUNCA menos que la minima medida (100 us): si el plan va mas despacio, el codo llega antes,
//    se para y espera a que el objetivo se aleje otra vez (rafagas).
//  - Una rafaga que empieza dura BURST_TICKS ciclos con el mismo pulso; despues sigue ciclo a ciclo mientras girar
//    un ciclo mas lo deje mas cerca del objetivo.
// (10/12: en MuJoCo los golpes largos a toda velocidad hacian volcar el robot; estas rafagas son de 100 us.)
void elbowUpdate(float dt) {
  for (int e = 0; e < NUM_ELBOWS; e++) {
    Elbow& elbow = elbows[e];
    if (elbow.manual) {
      continue;
    }
    int servo = elbowServo(e);
    elbow.estimate += elbow.rate * dt;
    float error = elbow.target - elbow.estimate;
    float delta = 0.0f;
    bool wasMoving = elbow.rate != 0.0f;
    bool sameWay = wasMoving && (elbow.rate > 0.0f) == (error > 0.0f);
    if (elbow.burstLeft > 0) {
      elbow.burstLeft--;                                       // rafaga en curso: mismo pulso
      delta = elbow.burstDelta;
      elbow.rate = elbow.burstRate;
    } else {
      float cruise = elbowCruise(e, error);
      float keepTol = 0.5f * cruise * TICK_MS / 1000.0f;       // medio ciclo de giro
      bool go = sameWay ? fabsf(error) > keepTol : fabsf(error) > elbowStartTol(e, error);
      elbow.rate = 0.0f;
      if (go) {
        float want = elbow.feedForward + ELBOW_KP * error;
        float speed = ((want > 0.0f) == (error > 0.0f)) ? fabsf(want) : 0.0f;
        float actual = 0.0f;
        float offset = elbowOffsetFor(e, copysignf(fmaxf(speed, 1.0f), error), &actual);
        delta = copysignf(offset, error);
        elbow.rate = copysignf(actual, error);
        if (!sameWay) {
          elbow.rate *= burstScale[e];                         // arrancando gira menos de lo que dice la tabla
          elbow.burstLeft = BURST_TICKS - 1;
          elbow.burstDelta = delta;
          elbow.burstRate = elbow.rate;
        }
      } else if (elbowHoldUs[e] > 0.0f) {
        elbowHoldFlip[e] = !elbowHoldFlip[e];                   // freno: ida y vuelta en cada periodo de 20 ms
        delta = elbowHoldFlip[e] ? elbowHoldUs[e] : -elbowHoldUs[e];
      }
    }
    if (servosLive) {
      if (handsUp && delta == 0.0f) {
        pwmWriteUs(servo, 0.0f);                               // v9: andando con las manos arriba, codo parado = sin pulsos
      } else {
        pwmWriteUs(servo, 1500.0f + cfg.trimUs[servo] + cfg.sign[servo] * delta);
      }
    }
  }
}

bool elbowsSettled() {
  for (int e = 0; e < NUM_ELBOWS; e++) {
    float error = elbows[e].target - elbows[e].estimate;
    if (!elbows[e].manual && (elbows[e].rate != 0.0f || fabsf(error) > elbowStartTol(e, error))) {
      return false;
    }
  }
  return true;
}

void setElbowFeedForward(float rate) {
  for (int e = 0; e < NUM_ELBOWS; e++) {
    elbows[e].feedForward = rate;
  }
}

void setElbowTargets(float degrees) {
  for (int e = 0; e < NUM_ELBOWS; e++) {
    elbows[e].target = degrees;
  }
}

// ----------------------------------- Bateria, pulsador, LEDs, serie ----------------------------------
float readBatteryNow() {
  return analogReadMilliVolts(PIN_BATTERY) * cfg.batteryFactor / 1000.0f;
}

void updateBattery() {
  float now = readBatteryNow();
  batteryVolts = batteryVolts * 0.9f + now * 0.1f;           // filtro (~0,2 s): ignora picos de los servos
  if (ignoreBattery) {
    return;
  }
  uint32_t ms = millis();
  if (batteryVolts < BAT_PRESENT_V) {
    if (belowPresentSince == 0) {
      belowPresentSince = ms;
    }
  } else {
    belowPresentSince = 0;
  }
  if (batteryVolts < BAT_CUTOFF_V && batteryVolts >= BAT_PRESENT_V) {
    if (belowCutoffSince == 0) {
      belowCutoffSince = ms;
    }
    if (ms - belowCutoffSince > BAT_CUTOFF_MS && !batteryFault) {
      batteryFault = true;
      abortRequested = true;
      Out.printf("BATERIA BAJA: %.2f V. Corto el movimiento.\n", batteryVolts);
    }
  } else {
    belowCutoffSince = 0;
  }
}

void updateButton() {
  bool raw = HAS_BUTTON && digitalRead(PIN_BUTTON) == LOW;
  if (raw == buttonLastRaw && raw != buttonStable) {           // dos lecturas iguales seguidas (40 ms)
    buttonStable = raw;
    if (raw) {
      buttonPressedAt = millis();
      longFired = false;
      pressDuringMotion = busy;
      if (markMode) {
        markFlag = true;
      } else if (busy) {
        abortRequested = true;
        Out.println("PARO por el pulsador.");
      }
    } else if (!longFired && !busy && !pressDuringMotion && millis() - buttonPressedAt < LONG_PRESS_MS) {
      buttonEvent = EVENT_SHORT;
    }
  }
  buttonLastRaw = raw;
  if (buttonStable && !longFired && !busy && !pressDuringMotion && millis() - buttonPressedAt >= LONG_PRESS_MS) {
    longFired = true;
    buttonEvent = EVENT_LONG;
  }
}

float laserGapMm();

// v12: secuencia de LEDs de Elias (20/12).
//   los tres encendidos   encendido y esperando (al encender, en reposo, preparado, cuenta atras, parado)
//   azul fijo             andando
//   azul fijo + rojo      andando y el laser ve algo a menos de 20 cm
//   azul parpadeando      subiendo el escalon (desde que deja de andar hasta que acaba el plan)
//   verde                 escalon subido
// Avisos (no son de la secuencia): rojo parpadeando rapido = bateria baja; SOLO rojo parpadeando = corte por bateria.
void updateLeds() {
  static int lastPattern = -1;
  uint32_t ms = millis();
  bool red = false;
  bool blue = false;
  bool green = false;
  int pattern = 0;
  if (mode == MODE_FAULT) {
    pattern = 5;
    red = (ms / 150) % 2;
  } else if (ledTask == LED_TASK_CLIMB) {
    pattern = 3;
    blue = (ms / 250) % 2;
  } else if (ledTask == LED_TASK_WALK) {
    float gap = laserGapMm();
    if (gap >= 0.0f && gap < APPROACH_MM) {
      obstacleNear = true;
    }
    pattern = obstacleNear ? 2 : 1;
    blue = true;
    red = obstacleNear;
  } else if (mode == MODE_DONE) {
    pattern = 4;
    green = true;
  } else {
    red = true;
    blue = true;
    green = true;
  }
  if (mode != MODE_FAULT && batteryVolts >= BAT_PRESENT_V && batteryVolts < BAT_WARN_V) {
    red = (ms / 150) % 2;                                      // bateria baja: el rojo parpadea, haga lo que haga
  }
  digitalWrite(PIN_LED_RED, red);
  digitalWrite(PIN_LED_BLUE, blue);
  digitalWrite(PIN_LED_GREEN, green);
  if (pattern != lastPattern) {
    static const char* const NAMES[] = {"los tres encendidos (esperando)", "azul fijo (andando)",
                                        "azul fijo + rojo (obstaculo a menos de 20 cm)", "azul parpadeando (subiendo)",
                                        "verde (escalon subido)", "rojo parpadeando (corte por bateria)"};
    if (lastPattern >= 0) {
      Out.printf("LEDs: %s\n", NAMES[pattern]);
    }
    lastPattern = pattern;
  }
}

int nextInputChar() {
  int web = webNextChar();                                    // botones de la pagina web
  if (web >= 0) {
    return web;
  }
  if (Serial.available() > 0) {
    return Serial.read();
  }
  if (telnetClient && telnetClient.connected() && telnetClient.available() > 0) {
    return telnetClient.read();
  }
  return -1;
}

void readSerial() {
  int leido;
  while (!lineReady && (leido = nextInputChar()) >= 0) {
    char c = (char)leido;
    if (c == '\n' || c == '\r') {
      if (markMode && c == '\n') {
        markFlag = true;
      }
      if (serialLine.length() > 0) {
        lineReady = true;
      }
    } else if (serialLine.length() < 80) {
      serialLine += c;
    }
  }
  if (lineReady && busy) {
    String line = serialLine;
    line.trim();
    if (line == "x" || line == "parar") {
      abortRequested = true;
      Out.println("PARO por el Monitor Serie.");
    } else if (markMode) {
      // la marca ya se ha contado con el Enter
    } else {
      Out.println("Ocupado: solo «stop» (o «x») mientras se mueve.");
    }
    serialLine = "";
    lineReady = false;
  }
}

float lastTickDt = TICK_MS / 1000.0f;                       // duracion real del ultimo ciclo (s)
// Diagnostico (15/12): microsegundos acumulados en cada parte del ciclo (bateria, boton, serie, codos, leds, espera)
uint32_t tickPartUs[6] = {0, 0, 0, 0, 0, 0};

// Espera al siguiente periodo de 20 ms y hace todo lo comun. Devuelve false si hay que abortar.
void updateWifi() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  WiFiClient nuevo = telnetServer.accept();
#else
  WiFiClient nuevo = telnetServer.available();
#endif
  if (nuevo) {
    if (telnetClient && telnetClient.connected()) {
      telnetClient.stop();                                      // solo un terminal a la vez: el ultimo que entra
    }
    telnetClient = nuevo;
    telnetClient.setNoDelay(true);
    Out.println("\nTerminal WiFi conectado. Escribe «help» (o «x» para parar).");
  }
  ArduinoOTA.handle();
}

bool tick() {
  static uint32_t nextTick = 0;
  uint32_t now = millis();
  uint32_t t0 = micros();
  if ((int32_t)(nextTick - now) > 0) {
    delay(nextTick - now);
  }
  nextTick = millis() + TICK_MS;
  uint32_t t1 = micros();
  updateWifi();
  updateBattery();
  laserService();
  uint32_t t2 = micros();
  updateButton();
  uint32_t t3 = micros();
  readSerial();
  uint32_t t4 = micros();
  // 15/12: el codo se integra con el tiempo REAL desde el ultimo ciclo, no con 20 ms supuestos (en el robot el
  // codo giraba el doble de tiempo del que contaba el firmware y daba 2,5 vueltas en vez de 1)
  static uint32_t lastElbowUs = 0;
  uint32_t nowUs = micros();
  float dt = (lastElbowUs == 0) ? TICK_MS / 1000.0f : (nowUs - lastElbowUs) / 1000000.0f;
  lastElbowUs = nowUs;
  lastTickDt = fminf(dt, 0.5f);
  elbowUpdate(lastTickDt);
  uint32_t t5 = micros();
  updateLeds();
  uint32_t t6 = micros();
  tickPartUs[0] += t2 - t1;
  tickPartUs[1] += t3 - t2;
  tickPartUs[2] += t4 - t3;
  tickPartUs[3] += t5 - t4;
  tickPartUs[4] += t6 - t5;
  tickPartUs[5] += t1 - t0;
  return !abortRequested;
}

bool waitMs(uint32_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) {
    if (!tick()) {
      return false;
    }
  }
  return true;
}

// ----------------------------------- Movimientos -----------------------------------------------------
bool batteryOk() {
  if (ignoreBattery) {
    return true;
  }
  if (batteryVolts < BAT_PRESENT_V) {
    Out.println("No hay bateria (enciende el KCD1). Los servos no tienen tension.");
    return false;
  }
  if (batteryFault) {
    Out.println("Bateria por debajo del corte: cargala y reinicia el ESP32.");
    return false;
  }
  return true;
}

void beginMotion() {
  handsUp = false;
  busy = true;
  abortRequested = false;
  resetClampWarnings();
}

void endMotion() {
  busy = false;
  ledTask = LED_TASK_NONE;
  obstacleNear = false;
  if (abortRequested) {
    stopElbows();
  }
}

// Primera vez: los servos saltan a la postura, uno a uno para no tirar de golpe de la bateria
void startServosAtRest() {
  const int order[NUM_JOINTS] = {CA, RO, HI, HD};
  const float targets[NUM_JOINTS] = {REST_SHOULDER, REST_SHOULDER, REST_HIP, REST_KNEE};
  for (int e = 0; e < NUM_ELBOWS; e++) {
    elbowStop(e);
  }
  servosLive = true;
  for (int k = 0; k < NUM_JOINTS; k++) {
    int joint = order[k];
    writeJoint(joint, targets[joint]);
    uint32_t start = millis();
    while (millis() - start < 300) {
      tick();
    }
  }
}

// Interpolacion suave (arranque y parada lentos) de los MG996R; los codos van a elbowTarget (NAN = no tocar)
bool moveTo(float shoulder, float hip, float knee, float elbowTarget, float seconds) {
  float start[NUM_JOINTS];
  for (int i = 0; i < NUM_JOINTS; i++) {
    start[i] = currentDeg[i];
  }
  float goal[NUM_JOINTS] = {shoulder, shoulder, hip, knee};
  setElbowFeedForward(0.0f);
  if (!isnan(elbowTarget)) {
    setElbowTargets(elbowTarget);
  }
  int steps = max(1, (int)(seconds * 1000.0f / TICK_MS));
  for (int k = 1; k <= steps; k++) {
    float a = (float)k / steps;
    a = a * a * (3.0f - 2.0f * a);
    for (int i = 0; i < NUM_JOINTS; i++) {
      writeJoint(i, start[i] + (goal[i] - start[i]) * a);
    }
    if (!tick()) {
      return false;
    }
  }
  uint32_t waitStart = millis();
  while (!elbowsSettled() && millis() - waitStart < 3000) {
    if (!tick()) {
      return false;
    }
  }
  return true;
}

// El cero de los codos se pone a mano: antebrazo alineado con el brazo (como en el CAD)
void setElbowZero(int elbow) {
  elbows[elbow].manual = false;
  elbows[elbow].estimate = 0.0f;
  elbows[elbow].target = 0.0f;
  elbowStop(elbow);
}

void setElbowsZero() {
  for (int e = 0; e < NUM_ELBOWS; e++) {
    setElbowZero(e);
  }
  elbowsReferenced = true;
  elbowTurns = 0.0f;
  Out.println("Cero de los codos puesto: los antebrazos estan alineados con los brazos.");
}

// Espera a que se pulse el boton o Enter en el Monitor Serie
bool waitMark(uint32_t timeoutMs, uint32_t* when) {
  markFlag = false;
  uint32_t start = millis();
  while (!markFlag) {
    if (millis() - start > timeoutMs || !tick()) {
      return false;
    }
  }
  *when = millis();
  return true;
}

// Mide la velocidad de un codo a mano: se cronometran MEASURE_TURNS vueltas con el boton (o Enter).
// Mejor sin el antebrazo puesto (solo la pala con una marca) y con el robot en el aire.
bool measureElbow(int elbow) {
  int servo = elbowServo(elbow);
  Out.printf("Midiendo %s. Pon una marca en la pala. En cada sentido: pulsa el boton (o Enter) cuando la marca\n"
                "pase por un punto fijo y otra vez cuando haya dado %d vueltas.\n",
                SERVO_NAME[servo], MEASURE_TURNS);
  elbows[elbow].manual = true;
  markMode = true;
  const int directions[2] = {-1, 1};
  bool ok = true;
  for (int k = 0; k < 2 && ok; k++) {
    int direction = directions[k];
    Out.printf("  Sentido %+d: girando...\n", direction);
    elbowSpin(elbow, direction);
    uint32_t t0 = 0;
    uint32_t t1 = 0;
    ok = waitMark(MEASURE_TIMEOUT_MS, &t0);
    if (ok) {
      Out.println("  ...cuenta las vueltas");
      ok = waitMark(MEASURE_TIMEOUT_MS, &t1) && t1 > t0 + 300;
    }
    elbowSpin(elbow, 0);
    if (ok) {
      float speed = MEASURE_TURNS * 360000.0f / (float)(t1 - t0);
      if (direction < 0) {
        cfg.elbowSpeedNeg[elbow] = speed;
      } else {
        cfg.elbowSpeedPos[elbow] = speed;
      }
      Out.printf("  sentido %+d: %.0f grados/s (%d vueltas en %lu ms)\n", direction, speed, MEASURE_TURNS,
                    (unsigned long)(t1 - t0));
      waitMs(500);
    }
  }
  markMode = false;
  elbows[elbow].manual = false;
  elbowStop(elbow);
  elbowsReferenced = false;                                    // el codo ha girado: hay que volver a poner el cero
  if (!ok) {
    Out.println("Medida cancelada (paro o 30 s sin pulsar). Nada cambiado en ese sentido.");
    return false;
  }
  Out.println("Hecho. «save» para que no se pierda. Alinea otra vez los antebrazos antes de «prepare».");
  return true;
}

void goRest() {
  if (!batteryOk()) {
    return;
  }
  beginMotion();
  bool ok = true;
  if (!servosLive) {
    startServosAtRest();
  } else {
    ok = moveTo(REST_SHOULDER, REST_HIP, REST_KNEE, NAN, 2.0f);  // los codos se quedan donde estan
  }
  stopElbows();
  endMotion();
  if (ok) {
    mode = MODE_REST;
    Out.println("REPOSO. Pulsa el boton (o «prepare») con el robot en la mano.");
  } else {
    mode = MODE_STOPPED;
  }
}

// Con el robot en la mano: postura de salida del plan.
// La primera vez (sin cero) toma la posicion actual de los codos como cero: antes ALINEA LOS ANTEBRAZOS CON LOS
// BRAZOS. Despues de subir un peldano sigue con lo que estima y busca la vuelta entera mas cercana.
void prepare() {
  if (!batteryOk()) {
    return;
  }
  if (!servosLive) {
    goRest();
  }
  if (!elbowsReferenced) {
    setElbowsZero();
  } else {
    elbowTurns = roundf((elbows[0].estimate - PLAN[0].elbow - ELBOW_PLAN_SHIFT) / 360.0f) * 360.0f;
  }
  beginMotion();
  bool ok = moveTo(PLAN[0].shoulder, PLAN[0].hip, PLAN[0].knee, PLAN[0].elbow + elbowTurns + ELBOW_PLAN_SHIFT, 2.0f);
  endMotion();
  if (ok) {
    mode = MODE_READY;
    Out.println("PREPARADO. Deja el robot en el suelo con el morro a 3-4 cm de la tabica y pulsa el boton (o «climb»).");
  } else {
    stopElbows();
    mode = MODE_STOPPED;
    Out.println("No se ha podido preparar.");
  }
}

float smoothStep(float u) {
  u = constrain(u, 0.0f, 1.0f);
  return u * u * (3.0f - 2.0f * u);
}

// v9: cabeceo extra (grados, + = morro arriba) en el instante t del plan. Ver crossTiltDeg mas arriba.
float planTilt(float t) {
  static float start3 = -1.0f;
  static float end3 = 0.0f;
  static float start5 = 0.0f;
  static float end5 = 0.0f;
  if (start3 < 0.0f) {
    for (int k = 0; k < PLAN_LEN; k++) {
      if (PLAN[k].phase == 3 && start3 < 0.0f) {
        start3 = PLAN[k].t;
      }
      if (PLAN[k].phase == 4 && end3 == 0.0f) {
        end3 = PLAN[k].t;
      }
      if (PLAN[k].phase == 5 && start5 == 0.0f) {
        start5 = PLAN[k].t;
      }
      if (PLAN[k].phase == 6 && end5 == 0.0f) {
        end5 = PLAN[k].t;
      }
    }
  }
  float long3 = end3 - start3;
  float up = smoothStep((t - (start3 - CROSS_TILT_IN_S)) / CROSS_TILT_IN_S) *
             (1.0f - smoothStep((t - (start3 + 0.50f * long3)) / (0.35f * long3)));
  float down = smoothStep((t - (start3 + 0.75f * long3)) / (0.25f * long3)) *
               (1.0f - smoothStep((t - start5) / (0.25f * (end5 - start5))));
  return crossTiltDeg * up - settleTiltDeg * down;
}

// Sigue el plan de MuJoCo interpolando entre sus puntos
bool followPlan() {
  ledTask = LED_TASK_CLIMB;                                    // v12: azul parpadeando
  float factor = constrain(cfg.speedFactor, 0.2f, 1.5f);
  float endTime = PLAN[PLAN_LEN - 1].t;
  int index = 0;
  int lastPhase = -1;
  float lead = 0.0f;                                           // adelanto del codo en las fases de puntales
  float back = 0.0f;                                           // ajuste «back» de las fases 5 a 7
  uint32_t t0 = millis();
  while (true) {
    float t = (millis() - t0) / 1000.0f * factor;
    if (t >= endTime) {
      break;
    }
    while (index < PLAN_LEN - 2 && PLAN[index + 1].t <= t) {
      index++;
    }
    const PlanPoint& a = PLAN[index];
    const PlanPoint& b = PLAN[index + 1];
    float span = b.t - a.t;
    float u = (span > 0.0f) ? constrain((t - a.t) / span, 0.0f, 1.0f) : 1.0f;
    float tilt = planTilt(t);                                  // v9: morro arriba al cruzar, abajo al asentar
    writeShoulders(a.shoulder + (b.shoulder - a.shoulder) * u - tilt);
    writeJoint(CA, a.hip + (b.hip - a.hip) * u - tilt);
    writeJoint(RO, a.knee + (b.knee - a.knee) * u);
    float wantLead = PHASE_ELBOW_LEAD[a.phase] ? ELBOW_LEAD : 0.0f;
    if (wantLead > lead) {
      lead = fminf(wantLead, lead + ELBOW_LEAD_RATE * TICK_MS / 1000.0f);
    } else if (wantLead < lead) {
      for (int e = 0; e < NUM_ELBOWS; e++) {
        elbows[e].estimate -= lead;                            // la tabica no le ha dejado adelantarse: esta en el plan
      }
      lead = 0.0f;
    }
    float wantBack = PHASE_ELBOW_BACK[a.phase] ? elbowBackDeg : 0.0f;
    float backStep = 60.0f * TICK_MS / 1000.0f;                // entra y sale a 60 grados/s
    back += constrain(wantBack - back, -backStep, backStep);
    setElbowTargets(elbowTurns + ELBOW_PLAN_SHIFT + lead + back + a.elbow + (b.elbow - a.elbow) * u);
    setElbowFeedForward((span > 0.0f) ? (b.elbow - a.elbow) / span * factor : 0.0f);
    if (a.phase != lastPhase) {
      lastPhase = a.phase;
      Out.printf("[%5.1f s] %s   (bateria %.2f V)\n", t, PHASE_NAMES[a.phase], batteryVolts);
    }
    if (!tick()) {
      return false;
    }
  }
  setElbowFeedForward(0.0f);
  const PlanPoint& last = PLAN[PLAN_LEN - 1];
  return moveTo(last.shoulder, last.hip, last.knee, elbowTurns + ELBOW_PLAN_SHIFT + last.elbow, 0.3f);
}

void enterFault() {
  stopElbows();
  Out.println("Mantengo la postura 3 s y suelto los servos. Carga la bateria y reinicia.");
  uint32_t start = millis();
  while (millis() - start < 3000) {
    delay(TICK_MS);
    updateLeds();
  }
  servosOff();
  mode = MODE_FAULT;
}

void servosOff() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    pwmWriteUs(i, 0.0f);
  }
  for (int e = 0; e < NUM_ELBOWS; e++) {
    elbows[e].rate = 0.0f;
    elbows[e].feedForward = 0.0f;
  }
  servosLive = false;
}

bool floorHomeElbows();

void climbStep() {
  if (mode != MODE_READY) {
    Out.println("Primero «prepare» (o pulsa el boton en REPOSO).");
    return;
  }
  if (!batteryOk()) {
    return;
  }
  beginMotion();
  Out.println("Subo en 3 s... (pulsa el boton o escribe «x» para parar)");
  countdown = true;
  bool ok = waitMs(COUNTDOWN_MS);
  countdown = false;
  uint32_t start = millis();
  if (ok) {
    ledTask = LED_TASK_CLIMB;
    ok = floorHomeElbows();                                    // 19/12: manos contra el suelo = angulo de salida seguro
  }
  if (ok) {
    ok = followPlan();
  }
  endMotion();
  if (ok) {
    stopElbows();
    mode = MODE_DONE;
    Out.printf("PELDANO SUBIDO en %.1f s. Pulsa para preparar otra vez.\n", (millis() - start) / 1000.0f);
  } else if (batteryFault) {
    enterFault();
  } else {
    stopElbows();
    mode = MODE_STOPPED;
    Out.println("PARADO: mantiene la postura. Pulsa el boton (o «rest») para volver al reposo.");
  }
}

// ----------------------------------- Laser VL53L0X -------------------------------------------------
// v9: el laser se lee EN PARALELO al movimiento. Una tarea aparte (en el nucleo 0 del ESP32; el movimiento va en el
// 1) pide lecturas sin parar y guarda las 5 ultimas con su hora. El movimiento solo mira esa memoria: no espera
// nunca al sensor (antes cada consulta paraba el robot ~170 ms, y solo se consultaba una vez por paso).
const int LASER_RING = 5;
const uint32_t LASER_FRESH_MS = 400;                          // una lectura mas vieja que esto no cuenta
volatile uint16_t laserRing[LASER_RING] = {0, 0, 0, 0, 0};
volatile uint32_t laserRingMs[LASER_RING] = {0, 0, 0, 0, 0};
volatile int laserRingNext = 0;
volatile uint32_t laserReads = 0;                             // lecturas buenas desde que se encendio
volatile uint32_t laserTimeouts = 0;                          // veces que el sensor no ha contestado
#if defined(ARDUINO_ARCH_ESP32)
portMUX_TYPE laserMux = portMUX_INITIALIZER_UNLOCKED;
#define LASER_LOCK() portENTER_CRITICAL(&laserMux)
#define LASER_UNLOCK() portEXIT_CRITICAL(&laserMux)
#else
#define LASER_LOCK()
#define LASER_UNLOCK()
#endif

// Una lectura del sensor (espera a que la tenga, ~35 ms) y a la memoria
void laserSample() {
  uint16_t mm = laser.readRangeContinuousMillimeters();
  if (laser.timeoutOccurred()) {
    laserTimeouts = laserTimeouts + 1;
    return;
  }
  uint32_t now = millis();
  LASER_LOCK();
  laserRing[laserRingNext] = mm;
  laserRingMs[laserRingNext] = now;
  laserRingNext = (laserRingNext + 1) % LASER_RING;
  laserReads = laserReads + 1;
  LASER_UNLOCK();
}

#if defined(ARDUINO_ARCH_ESP32)
void laserTask(void* unused) {
  (void)unused;
  for (;;) {
    laserSample();
    vTaskDelay(pdMS_TO_TICKS(5));                              // deja sitio al WiFi, que va en el mismo nucleo
  }
}
#endif

void laserInit() {
  Wire.begin(PIN_SDA, PIN_SCL);
  laser.setTimeout(200);
  laserOk = laser.init();
  if (laserOk) {
    laser.startContinuous();
#if defined(ARDUINO_ARCH_ESP32)
    xTaskCreatePinnedToCore(laserTask, "laser", 4096, NULL, 1, NULL, 0);
    Out.println("Laser VL53L0X listo: se lee en paralelo (tarea aparte, nucleo 0).");
#else
    Out.println("Laser VL53L0X listo.");
#endif
  } else {
    Out.println("ERROR: no encuentro el VL53L0X (SDA 14, SCL 13, 3,3 V). Andara sin parar en el escalon: no hay «walk».");
  }
}

// Sin tarea aparte (simulacion en el PC): se lee desde el ciclo de control, una vez cada 3 ciclos
void laserService() {
#if !defined(ARDUINO_ARCH_ESP32)
  static int skip = 0;
  if (laserOk && ++skip >= 3) {
    skip = 0;
    laserSample();
  }
#endif
}

// Distancia del morro a lo que tenga delante (mm). -1 si el sensor no contesta, 2000 si no ve nada.
// MEDIANA de las ultimas lecturas que ven algo (una lectura «fuera de rango» suelta no lo ciega). No espera al
// sensor: usa lo que la tarea del laser ha ido guardando. En *crudo deja la ultima lectura tal cual (0 = ninguna).
float laserGapRaw(uint16_t* raw) {
  if (raw != NULL) {
    *raw = 0;
  }
  if (!laserOk) {
    return -1.0f;
  }
  uint16_t ring[LASER_RING];
  uint32_t stamp[LASER_RING];
  int next;
  LASER_LOCK();
  for (int k = 0; k < LASER_RING; k++) {
    ring[k] = laserRing[k];
    stamp[k] = laserRingMs[k];
  }
  next = laserRingNext;
  LASER_UNLOCK();
  uint32_t now = millis();
  float seen[LASER_RING];
  int count = 0;
  int answers = 0;
  for (int k = 0; k < LASER_RING; k++) {
    if (stamp[k] == 0 || now - stamp[k] > LASER_FRESH_MS) {
      continue;
    }
    answers++;
    if (ring[k] < 2000) {
      int pos = count++;
      while (pos > 0 && seen[pos - 1] > ring[k]) {             // insercion ordenada
        seen[pos] = seen[pos - 1];
        pos--;
      }
      seen[pos] = ring[k];
    }
  }
  int last = (next + LASER_RING - 1) % LASER_RING;
  if (raw != NULL && stamp[last] != 0 && now - stamp[last] <= LASER_FRESH_MS) {
    *raw = ring[last];
  }
  if (answers == 0) {
    return -1.0f;
  }
  if (count == 0) {
    return 2000.0f;
  }
  return seen[count / 2] - cfg.laserOffsetMm;
}

float laserGapMm() {
  return laserGapRaw(NULL);
}

// Al empezar a andar: espera (como mucho 1 s) a que haya lecturas recientes
float laserGapWait() {
  uint32_t start = millis();
  float gap = laserGapMm();
  while (gap < 0.0f && laserOk && millis() - start < 1000) {
    if (!tick()) {
      break;
    }
    gap = laserGapMm();
  }
  return gap;
}

// ----------------------------------- Marcha en llano -------------------------------------------------
// Cinematica inversa de la pata trasera (como frogot_static.rear_solve): pie en (x, z) del cuerpo.
bool rearIK(float x, float z, float* hip, float* knee) {
  float dx = x - HIP_X;
  float dz = z - HIP_Z;
  float dist = sqrtf(dx * dx + dz * dz);
  if (dist > THIGH_L + TIBIA_L - 0.5f || dist < fabsf(TIBIA_L - THIGH_L) + 0.5f) {
    return false;
  }
  float base = atan2f(dz, dx);
  float cosInner = (THIGH_L * THIGH_L + dist * dist - TIBIA_L * TIBIA_L) / (2.0f * THIGH_L * dist);
  float thigh = base - acosf(constrain(cosInner, -1.0f, 1.0f));
  float kx = HIP_X + THIGH_L * cosf(thigh);
  float kz = HIP_Z + THIGH_L * sinf(thigh);
  float tibia = atan2f(z - kz, x - kx);
  float hipDeg = degrees(thigh);
  while (hipDeg < 0.0f) {
    hipDeg += 360.0f;
  }
  float kneeDeg = degrees(tibia - thigh);
  while (kneeDeg < -90.0f) {
    kneeDeg += 360.0f;
  }
  while (kneeDeg > 270.0f) {
    kneeDeg -= 360.0f;
  }
  *hip = hipDeg;
  *knee = kneeDeg;
  return true;
}

// Lleva el pie trasero en linea recta de (x0, z0) a (x1, z1)
bool footLine(float x0, float z0, float x1, float z1, float seconds) {
  int steps = max(1, (int)(seconds * 1000.0f / TICK_MS));
  for (int k = 1; k <= steps; k++) {
    float u = (float)k / steps;
    float hip = 0.0f;
    float knee = 0.0f;
    if (rearIK(x0 + (x1 - x0) * u, z0 + (z1 - z0) * u, &hip, &knee)) {
      writeJoint(CA, hip);
      writeJoint(RO, knee);
    }
    if (!tick()) {
      return false;
    }
  }
  return true;
}

float walkElbow = PLAN[0].elbow;                               // v6: las manos se suben con raiseHands()
float walkShoulder = PLAN[0].shoulder;

float walkElbowTarget() {
  return roundf((elbows[0].estimate - walkElbow) / 360.0f) * 360.0f + walkElbow;
}

// Postura de marcha: brazos arriba, antebrazos hacia atras, pie trasero encima de donde baja
bool walkPose() {
  float hip = 0.0f;
  float knee = 0.0f;
  rearIK(WALK_FRONT_X, FOOT_R + WALK_HOVER, &hip, &knee);
  if (currentDeg[HD] < walkShoulder - 30.0f) {
    // Desde el reposo: primero suben los brazos con los codos QUIETOS (pata quieta), y luego giran los codos y baja
    // la pata. (14/12, prueba real: si los codos giran con el brazo aun tumbado, clavan los antebrazos en el suelo,
    // hacen palanca y el robot se pone de pie hacia atras.)
    if (!moveTo(walkShoulder, currentDeg[CA], currentDeg[RO], NAN, 1.5f)) {
      return false;
    }
  }
  return moveTo(walkShoulder, hip, knee, walkElbowTarget(), 1.5f);
}

// Un paso: baja el pie, rema stroke mm hacia atras (el cuerpo avanza), lo levanta y lo devuelve.
// v9: mientras rema mira el laser en cada ciclo; si ve algo a menos de stopGap mm (0 = no mirar) corta la remada
// ahi mismo, levanta el pie y lo devuelve. Asi nunca se pasa aunque el paso avance mas de lo calculado.
bool walkCut = false;                                          // el ultimo paso se corto por el laser

bool walkStep(float stroke, float stopGap) {
  ledTask = LED_TASK_WALK;                                     // v12: azul fijo
  float xf = WALK_FRONT_X;
  float xb = WALK_FRONT_X - stroke;
  float down = FOOT_R - WALK_PRESS;
  float up = FOOT_R + WALK_HOVER;
  float stance = fmaxf(0.3f, WALK_STANCE_S * stroke / WALK_STROKE);
  walkCut = false;
  if (!footLine(xf, up, xf, down, 0.25f)) {
    return false;
  }
  int steps = max(1, (int)(stance * 1000.0f / TICK_MS));
  float x = xf;
  for (int k = 1; k <= steps; k++) {
    x = xf + (xb - xf) * k / steps;
    float hip = 0.0f;
    float knee = 0.0f;
    if (rearIK(x, down, &hip, &knee)) {
      writeJoint(CA, hip);
      writeJoint(RO, knee);
    }
    if (!tick()) {
      return false;
    }
    float gap = (stopGap > 0.0f) ? laserGapMm() : -1.0f;
    if (gap >= 0.0f && gap < stopGap) {
      walkCut = true;
      break;
    }
  }
  return footLine(x, down, x, up, 0.2f) && footLine(x, up, xf, up, WALK_SWING_S * fmaxf(0.3f, (xf - x) / stroke));
}

// v7. Las manos se levantan UNA sola vez, al empezar a andar, y siempre desde el suelo (el suelo las deja en el
// angulo de salida del plan, que es conocido). Cada codo recibe su pulso minimo durante un numero entero de ciclos
// de 20 ms calculado con SU velocidad medida, para que los dos suban lo mismo aunque uno gire el doble de rapido.
// (La v6 las volvia a subir en cada paso por si se caian: en el robot real no se caen, y acababan arriba y distintas.)
bool floorHomeElbows();

bool lowerHands() {
  elbowTurns = roundf((elbows[0].estimate - PLAN[0].elbow) / 360.0f) * 360.0f;
  handsUp = false;
  return floorHomeElbows();
}

bool raiseHands() {
  if (!lowerHands()) {
    return false;
  }
  if (walkRaiseDeg < 1.0f) {
    return true;
  }
  int cycles[NUM_ELBOWS];
  int longest = 0;
  for (int e = 0; e < NUM_ELBOWS; e++) {
    int servo = elbowServo(e);
    float actual = 0.0f;
    float delta = elbowOffsetFor(e, 1.0f, &actual);            // pulso minimo hacia arriba y su velocidad medida
    cycles[e] = max(1, (int)roundf(walkRaiseDeg / (actual * burstScale[e] * TICK_MS / 1000.0f)));
    longest = max(longest, cycles[e]);
    elbows[e].manual = true;
    pwmWriteUs(servo, 1500.0f + cfg.trimUs[servo] + cfg.sign[servo] * delta);
  }
  bool ok = true;
  for (int k = 1; k <= longest && ok; k++) {
    ok = waitMs(TICK_MS);
    for (int e = 0; e < NUM_ELBOWS; e++) {
      if (k == cycles[e] || !ok) {
        elbows[e].manual = false;
        elbows[e].estimate += walkRaiseDeg;
        elbows[e].target = elbows[e].estimate;
        elbowStop(e);
      }
    }
  }
  Out.printf("Manos arriba %.0f grados (ciclos de 20 ms: izq %d, dcho %d)\n", walkRaiseDeg, cycles[0], cycles[1]);
  handsUp = true;
  return ok && waitMs(200);
}

// Anda hacia delante hasta dejar el morro a CLIMB_GAP_MM de la tabica. Lejos del escalon anda con las manos
// levantadas (no rozan y no lo tuercen). Levantadas llegan casi 4 cm por delante del morro, asi que a menos de
// HANDS_DOWN_GAP_MM las apoya en el suelo y da los ultimos pasos cortos con ellas abajo: no tocan la tabica antes
// de que el laser vea la distancia de subida. Devuelve false si se para o no encuentra el escalon.
bool walkToStep() {
  ledTask = LED_TASK_WALK;                                     // v12: azul fijo
  walkElbow = PLAN[0].elbow;
  walkShoulder = PLAN[0].shoulder;
  if (!walkPose()) {
    return false;
  }
  float first = laserGapWait();
  Out.printf("Laser al empezar: %.0f mm (2000 = no ve nada, -1 = no contesta)\n", first);
  if (first < 0.0f || first > HANDS_DOWN_GAP_MM + 10.0f) {
    if (!raiseHands()) {
      return false;
    }
  } else if (!lowerHands()) {
    return false;
  }
  for (int n = 0; n < WALK_MAX_STEPS; n++) {
    float gap = laserGapMm();
    if (gap < 0.0f) {
      Out.println("ERROR: el laser no responde. Me paro.");
      return false;
    }
    if (handsUp && gap < HANDS_DOWN_GAP_MM + 10.0f) {
      Out.printf("Escalon a %.0f mm: apoyo las manos en el suelo.\n", gap);
      if (!lowerHands()) {
        return false;
      }
      continue;
    }
    float left = gap - CLIMB_GAP_MM;
    if (left < 5.0f) {
      Out.printf("Escalon a %.0f mm: empiezo a subir.\n", gap);
      return true;
    }
    if (handsUp) {
      left = gap - HANDS_DOWN_GAP_MM;                         // primero hasta donde se bajan las manos
    }
    float stroke = fminf(WALK_STROKE, left / WALK_GAIN + WALK_LOSS_MM);
    if (gap < APPROACH_MM) {
      Out.printf("Paso %d: escalon a %.0f mm (menos de %.0f): paso corto de %.0f mm\n", n + 1, gap, APPROACH_MM, stroke);
    } else {
      Out.printf("Paso %d: delante a %.0f mm\n", n + 1, gap);
    }
    // con las manos arriba el paso se corta donde toca bajarlas; con ellas abajo, donde empieza la subida
    if (!walkStep(stroke, handsUp ? HANDS_DOWN_GAP_MM + 10.0f : CLIMB_GAP_MM + 5.0f)) {
      return false;
    }
    if (walkCut) {
      Out.println("  (el laser ha cortado el paso)");
    }
  }
  Out.println("No he llegado al escalon tras muchos pasos. Me paro.");
  return false;
}

// Sin KW11 el angulo de los codos se va desviando (en MuJoCo, ~8 grados al andar). Antes de subir, con el robot en la
// postura de salida, los antebrazos se apoyan en el suelo delante del morro: el suelo los para justo en el angulo de
// salida del plan, y ahi se pone su estimacion. Asi da igual lo mal que se pusiera el cero al encender.
const float FLOOR_HOME_RATE = 60.0f;                          // (19/12: sale el pulso minimo medido, el de 100 us)
const uint32_t FLOOR_HOME_MS = 300;                           // 19/12: 300 ms (con 100 us giran mas deprisa que antes)
float floorHomeOffset = 0.0f;                                 // ajustable con «floor <grados>» (pruebas)

bool floorHomeElbows() {
  for (int e = 0; e < NUM_ELBOWS; e++) {
    int servo = elbowServo(e);
    float actual = 0.0f;
    float delta = elbowOffsetFor(e, -FLOOR_HOME_RATE, &actual);
    elbows[e].manual = true;
    pwmWriteUs(servo, 1500.0f + cfg.trimUs[servo] - cfg.sign[servo] * delta);
  }
  bool ok = waitMs(FLOOR_HOME_MS);
  for (int e = 0; e < NUM_ELBOWS; e++) {
    elbows[e].manual = false;
    elbows[e].estimate = elbowTurns + PLAN[0].elbow + floorHomeOffset;
    elbows[e].target = elbows[e].estimate;
    elbowStop(e);
  }
  return ok;
}

// Mision completa: 3 s de espera, andar hasta el escalon y subirlo
void mission() {
  if (!batteryOk()) {
    return;
  }
  if (!servosLive) {
    goRest();
  }
  if (!elbowsReferenced) {
    setElbowsZero();
  }
  beginMotion();
  Out.println("Ando en 3 s... (pulsa el boton o escribe «x» para parar)");
  countdown = true;
  bool ok = waitMs(COUNTDOWN_MS);
  countdown = false;
  uint32_t start = millis();
  if (ok) {
    ok = walkToStep();
  }
  if (ok) {
    ledTask = LED_TASK_CLIMB;                                  // v12: ya no anda, se coloca para subir
    elbowTurns = roundf((elbows[0].estimate - PLAN[0].elbow - ELBOW_PLAN_SHIFT) / 360.0f) * 360.0f;
    ok = moveTo(PLAN[0].shoulder, PLAN[0].hip, PLAN[0].knee, PLAN[0].elbow + elbowTurns + ELBOW_PLAN_SHIFT, 2.0f);
  }
  if (ok) {
    ok = floorHomeElbows();
  }
  if (ok) {
    ok = followPlan();
  }
  endMotion();
  if (ok) {
    stopElbows();
    mode = MODE_DONE;
    Out.printf("PELDANO SUBIDO en %.1f s desde que empezo a andar. Pulsa para repetir.\n", (millis() - start) / 1000.0f);
  } else if (batteryFault) {
    enterFault();
  } else {
    stopElbows();
    mode = MODE_STOPPED;
    Out.println("PARADO: mantiene la postura. Pulsa el boton (o «rest») para volver al reposo.");
  }
}

// ----------------------------------- Comandos del Monitor Serie --------------------------------------
int findServo(const char* id) {
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (strcmp(id, SERVO_ID[i]) == 0) {
      return i;
    }
  }
  Out.println("Servo desconocido: hi hd ca ro ci cd");
  return -1;
}

void printHelp() {
  Out.println(
    "\n--- Frogot: comandos (servos: hi hd ca ro = MG996R, ci cd = codos) ---\n"
    "state                  lo que hace ahora, bateria, angulos y pulsos\n"
    "walk                   3 s, anda hasta el escalon (laser) y lo sube (lo mismo que al encender)\n"
    "steps <n>              solo anda n pasos (prueba de la marcha)\n"
    "lidar                  distancia del morro a lo que tiene delante\n"
    "viewlidar              va escribiendo lo que mide el laser 4 veces por segundo (para con «x» o el boton)\n"
    "tilt <grados>          subida: cuanto mas levanta el morro al cruzar el canto (6 por defecto; 1 grado = 1,9 mm)\n"
    "settle <grados>        subida: cuanto baja el morro al final del avance para apoyarlo en la huella (5)\n"
    "hands <grados>         cuanto levanta las manos para andar (12 por defecto; 0 = no las levanta)\n"
    "back <grados>          ajuste de los antebrazos mientras empuja la pata (negativo = mas arriba y atras)\n"
    "lidaroffset <mm>       lo que mide «lidar» con el morro pegado a una pared (se resta)\n"
    "auto                   activa/desactiva andar y subir solo al encender\n"
    "rest | prepare | climb | stop (o x)   (prepare/climb: solo la subida, robot pegado)\n"
    "center                 los 4 MG996R a 1500 us y codos parados (para poner cuernos)\n"
    "release                sin pulsos: servos sueltos\n"
    "angle <servo> <grados>  MG996R: va despacio a ese angulo. Codo: gira hasta ese angulo\n"
    "us <servo> <us>        pulso crudo (en un codo = velocidad continua; «stop» lo para)\n"
    "tune <servo> <us>      ajuste fino del cero (codos: pulso de parada respecto a 1500)\n"
    "mid <servo> <grad>     angulo de la articulacion con el servo a 1500 us\n"
    "usdeg <servo> <v>      microsegundos por grado del MG996R (por defecto 11,1)\n"
    "inv <servo>            invierte el sentido de giro\n"
    "spin <codo> <us>       cuanto se aparta el pulso de la parada al girar (por defecto 300)\n"
    "zone <codo> <us>       (ya no se usa desde la v5: el pulso minimo es siempre el de 100 us)\n"
    "brake <codo> <us>      codo parado: temblor de ida y vuelta para que aguante (0 = nada; prueba 60-150)\n"
    "zero [codo]            los antebrazos estan alineados con los brazos: eso es el cero\n"
    "step <codo> <grados>   gira el codo esos grados (para alinearlo antes de «zero»)\n"
    "measure <codo>         mide su velocidad: cronometras 5 vueltas con el boton o Enter\n"
    "elbowspeed <codo> <n> <p> pone a mano la velocidad (grados/s) hacia negativo y positivo\n"
    "scale <codo> <+> [<->] corrige la tabla: si paso 360 se pasa X grados, (360+X)/360\n"
    "slow <codo> <grados>   gira el codo DESPACIO (15 grados/s, a rafagas, como en la subida)\n"
    "burst <codo> <factor> corrige las rafagas: si «slow ci 180» gira X grados de verdad, X/180\n"
    "bat <voltios>          calibra la bateria con lo que marca el polimetro\n"
    "speed <factor>         velocidad del plan: 1 = 40 s, 0.7 = 57 s (0.2..1.5)\n"
    "ignorebat              no mira la bateria (solo pruebas)\n"
    "save | erase           guarda la calibracion / vuelve a la de fabrica\n"
    "help");
}

void printStatus() {
  Out.printf("\nModo: %s   Bateria: %.2f V%s   Velocidad del plan: %.2f\n", MODE_NAME[mode], batteryVolts,
                ignoreBattery ? " (ignorada)" : "", cfg.speedFactor);
  for (int i = 0; i < NUM_JOINTS; i++) {
    Out.printf("  %s %-11s %7.1f grados  pulso %6.0f us  (centro %.1f, %.2f us/grado, signo %+.0f, ajuste %+.0f)\n",
                  SERVO_ID[i], SERVO_NAME[i], currentDeg[i], lastPulse[i], cfg.centerDeg[i], cfg.usPerDeg[i],
                  cfg.sign[i], cfg.trimUs[i]);
  }
  for (int e = 0; e < NUM_ELBOWS; e++) {
    int servo = elbowServo(e);
    Out.printf("  %s %-11s %7.1f grados (%s) objetivo %.1f  pulso %.0f  (parada %+.0f, giro %.0f, "
                  "zona %.0f, %.0f/%.0f grados/s, signo %+.0f, escala %.3f/%.3f)\n",
                  SERVO_ID[servo], SERVO_NAME[servo], elbows[e].estimate, elbowsReferenced ? "con cero" : "SIN CERO",
                  elbows[e].target, lastPulse[servo], cfg.trimUs[servo],
                  cfg.elbowSpinUs[e], cfg.elbowDeadbandUs[e], cfg.elbowSpeedNeg[e], cfg.elbowSpeedPos[e], cfg.sign[servo],
                  elbowScale[e][0], elbowScale[e][1]);
  }
}

void handleCommand(String line) {
  line.trim();
  line.toLowerCase();
  char buffer[84];
  line.toCharArray(buffer, sizeof(buffer));
  char* command = strtok(buffer, " ");
  char* arg1 = strtok(NULL, " ");
  char* arg2 = strtok(NULL, " ");
  if (command == NULL) {
    return;
  }
  String cmd = command;
  if (cmd == "help" || cmd == "?") {
    printHelp();
  } else if (cmd == "state") {
    printStatus();
  } else if (cmd == "walk") {
    mission();
  } else if (cmd == "steps" && arg1 != NULL) {
    if (batteryOk()) {
      if (!servosLive) {
        goRest();
      }
      beginMotion();
      walkElbow = PLAN[0].elbow;
      bool ok = walkPose() && raiseHands();
      int n = atoi(arg1);
      for (int k = 0; k < n && ok; k++) {
        ok = ok && walkStep(WALK_STROKE, 0.0f);
      }
      endMotion();
      mode = MODE_STOPPED;
      Out.println(ok ? "Pasos hechos." : "Parado.");
    }
  } else if (cmd == "back" && arg1 != NULL) {
    elbowBackDeg = constrain(atof(arg1), -60.0f, 60.0f);
    Out.printf("Antebrazos al empujar (fases 5 a 7): %+.0f grados sobre el plan (negativo = mas arriba y atras). «save» para conservarlo\n", elbowBackDeg);
  } else if (cmd == "hands" && arg1 != NULL) {
    walkRaiseDeg = constrain(atof(arg1), 0.0f, 40.0f);
    Out.printf("Manos al andar: %.0f grados arriba (0 = por el suelo). «save» para conservarlo\n", walkRaiseDeg);
  } else if (cmd == "floor" && arg1 != NULL) {
    floorHomeOffset = atof(arg1);
    Out.printf("Codos tras apoyarse en el suelo: plan %+.0f grados\n", floorHomeOffset);
  } else if (cmd == "lidar") {
    uint16_t raw = 0;
    float gap = laserGapRaw(&raw);
    Out.printf("Laser: %.0f mm (ultima lectura sin restar %u, offset %.0f; lecturas %lu, sin respuesta %lu)\n", gap, raw,
               cfg.laserOffsetMm, (unsigned long)laserReads, (unsigned long)laserTimeouts);
  } else if (cmd == "viewlidar") {
    Out.println("Laser en directo (para con «x» o el boton). Acerca y aleja la mano o el escalon:");
    beginMotion();
    bool ok = true;
    while (ok) {
      uint16_t raw = 0;
      float gap = laserGapRaw(&raw);
      Out.printf("  %5.0f mm   (lectura %u, lecturas %lu, sin respuesta %lu)\n", gap, raw, (unsigned long)laserReads,
                 (unsigned long)laserTimeouts);
      ok = waitMs(250);
    }
    endMotion();
    Out.println("Fin de «viewlidar».");
  } else if (cmd == "tilt" && arg1 != NULL) {
    crossTiltDeg = constrain(atof(arg1), -5.0f, 15.0f);
    Out.printf("Al cruzar el canto: morro %.0f grados mas arriba (unos %.0f mm). «save» para conservarlo\n", crossTiltDeg,
               crossTiltDeg * 1.9f);
  } else if (cmd == "settle" && arg1 != NULL) {
    settleTiltDeg = constrain(atof(arg1), 0.0f, 15.0f);
    Out.printf("Al final del avance: morro %.0f grados abajo (unos %.0f mm). «save» para conservarlo\n", settleTiltDeg,
               settleTiltDeg * 1.9f);
  } else if (cmd == "lidaroffset" && arg1 != NULL) {
    cfg.laserOffsetMm = atof(arg1);
    Out.printf("Offset del laser: %.0f mm («save» para conservarlo)\n", cfg.laserOffsetMm);
  } else if (cmd == "auto") {
    cfg.autoStart = !cfg.autoStart;
    Out.printf("Al encender: %s («save» para conservarlo)\n", cfg.autoStart ? "anda y sube solo" : "espera en reposo");
  } else if (cmd == "rest") {
    goRest();
  } else if (cmd == "prepare") {
    prepare();
  } else if (cmd == "climb") {
    climbStep();
  } else if (cmd == "stop" || cmd == "x") {
    stopElbows();
    Out.println("Codos parados.");
  } else if (cmd == "release") {
    servosOff();
    mode = MODE_STOPPED;
    Out.println("Servos sueltos. «rest» para volver.");
  } else if (cmd == "center") {
    if (!batteryOk()) {
      return;
    }
    for (int i = 0; i < NUM_JOINTS; i++) {
      pwmWriteUs(i, 1500.0f);
      currentDeg[i] = pulseToJoint(i, 1500.0f);
    }
    stopElbows();
    servosLive = true;
    mode = MODE_STOPPED;
    Out.println("MG996R a 1500 us. Pon los cuernos como dice la guia de montaje.");
  } else if (cmd == "zero" && arg1 == NULL) {
    setElbowsZero();
  } else if (cmd == "ignorebat") {
    ignoreBattery = !ignoreBattery;
    Out.printf("Bateria %s.\n", ignoreBattery ? "IGNORADA (cuidado)" : "vigilada");
  } else if (cmd == "save") {
    saveConfig();
  } else if (cmd == "erase") {
    setDefaults();
    saveConfig();
  } else if (cmd == "bat" && arg1 != NULL) {
    float measured = atof(arg1);
    float pinVolts = analogReadMilliVolts(PIN_BATTERY) / 1000.0f;
    if (pinVolts > 0.5f && measured > 1.0f) {
      cfg.batteryFactor = measured / pinVolts;
      batteryVolts = measured;
      Out.printf("Factor de la bateria: %.3f («save» para conservarlo)\n", cfg.batteryFactor);
    } else {
      Out.println("No leo tension en GPIO34.");
    }
  } else if (cmd == "speed" && arg1 != NULL) {
    cfg.speedFactor = constrain(atof(arg1), 0.2f, 1.5f);
    Out.printf("Plan a %.2f: dura %.0f s.\n", cfg.speedFactor, PLAN[PLAN_LEN - 1].t / cfg.speedFactor);
  } else if (cmd == "lidaroffset") {
    Out.printf("Offset del laser: %.0f mm. Para cambiarlo: «lidaroffset <mm>»\n", cfg.laserOffsetMm);
  } else if (cmd == "speed") {
    Out.printf("Velocidad del plan: %.2f. Para cambiarla: «speed <factor>»\n", cfg.speedFactor);
  } else if (cmd == "back") {
    Out.printf("Antebrazos al empujar: %+.0f grados sobre el plan. Para cambiarlo: «back <grados>»\n", elbowBackDeg);
  } else if (cmd == "hands") {
    Out.printf("Manos al andar: %.0f grados arriba. Para cambiarlo: «hands <grados>»\n", walkRaiseDeg);
  } else if (cmd == "tilt") {
    Out.printf("Al cruzar el canto: morro %.0f grados mas arriba. Para cambiarlo: «tilt <grados>»\n", crossTiltDeg);
  } else if (cmd == "settle") {
    Out.printf("Al final del avance: morro %.0f grados abajo. Para cambiarlo: «settle <grados>»\n", settleTiltDeg);
  } else if (arg1 == NULL) {
    Out.println("Comando desconocido o le falta el servo. Escribe «help».");
  } else {
    int servo = findServo(arg1);
    if (servo < 0) {
      return;
    }
    bool isElbow = servo >= CI;
    int elbow = servo - CI;
    float value = (arg2 != NULL) ? atof(arg2) : 0.0f;
    if (cmd == "zero" && isElbow) {
      setElbowZero(elbow);
      Out.printf("%s: cero puesto aqui.\n", SERVO_NAME[servo]);
    } else if (cmd == "inv") {
      cfg.sign[servo] = -cfg.sign[servo];
      Out.printf("%s: signo %+.0f\n", SERVO_NAME[servo], cfg.sign[servo]);
    } else if (cmd == "measure" && isElbow) {
      if (batteryOk()) {
        beginMotion();
        measureElbow(elbow);
        endMotion();
      }
    } else if (arg2 == NULL) {
      Out.println("Falta el valor. Escribe «help».");
    } else if (cmd == "tune") {
      cfg.trimUs[servo] = value;
      if (!isElbow && servosLive) {
        writeJoint(servo, currentDeg[servo]);
      } else if (isElbow) {
        elbowSpin(elbow, 0);
      }
      Out.printf("%s: ajuste %+.0f us\n", SERVO_NAME[servo], value);
    } else if (cmd == "mid" && !isElbow) {
      cfg.centerDeg[servo] = value;
      Out.printf("%s: %.1f grados a 1500 us\n", SERVO_NAME[servo], value);
    } else if (cmd == "usdeg" && !isElbow) {
      cfg.usPerDeg[servo] = constrain(value, 5.0f, 20.0f);
      Out.printf("%s: %.2f us/grado\n", SERVO_NAME[servo], cfg.usPerDeg[servo]);
    } else if (cmd == "step" && isElbow) {
      if (!batteryOk()) {
        return;
      }
      servosLive = true;
      beginMotion();
      elbows[elbow].manual = false;
      elbows[elbow].target = elbows[elbow].estimate + value;
      uint32_t start = millis();
      float movingS = 0.0f;
      int ticks = 0;
      float maxOffset = 0.0f;
      float wasRate = 0.0f;
      for (int k = 0; k < 6; k++) {
        tickPartUs[k] = 0;
      }
      while (!elbowsSettled() && millis() - start < 5000 && tick()) {
        ticks++;
        if (wasRate != 0.0f) {
          movingS += lastTickDt;
        }
        wasRate = elbows[elbow].rate;
        if (elbows[elbow].rate != 0.0f) {
          maxOffset = fmaxf(maxOffset, fabsf(lastPulse[servo] - 1500.0f - cfg.trimUs[servo]));
        }
      }
      endMotion();
      uint32_t totalMs = millis() - start;
      Out.printf("%s girado %.0f grados (estimado %.1f). Girando %.0f ms, pulso hasta %.0f us de la parada. "
                    "Ciclo medio %.1f ms%s\n",
                    SERVO_NAME[servo], value, elbows[elbow].estimate, movingS * 1000.0f, maxOffset,
                    ticks > 0 ? (float)totalMs / ticks : 0.0f, totalMs >= 5000 ? ". NO LLEGO en 5 s" : "");
      if (ticks > 0) {
        Out.printf("  ciclo (ms): bateria %.2f, boton %.2f, serie %.2f, codos %.2f, leds %.2f, espera %.2f\n",
                      tickPartUs[0] / 1000.0f / ticks, tickPartUs[1] / 1000.0f / ticks, tickPartUs[2] / 1000.0f / ticks,
                      tickPartUs[3] / 1000.0f / ticks, tickPartUs[4] / 1000.0f / ticks, tickPartUs[5] / 1000.0f / ticks);
      }
    } else if (cmd == "elbowspeed" && isElbow) {
      char* arg3 = strtok(NULL, " ");
      cfg.elbowSpeedNeg[elbow] = constrain(value, 50.0f, 2000.0f);
      cfg.elbowSpeedPos[elbow] = constrain(arg3 != NULL ? atof(arg3) : value, 50.0f, 2000.0f);
      Out.printf("%s: %.0f / %.0f grados/s\n", SERVO_NAME[servo], cfg.elbowSpeedNeg[elbow], cfg.elbowSpeedPos[elbow]);
    } else if (cmd == "scale" && isElbow) {
      char* arg3 = strtok(NULL, " ");
      elbowScale[elbow][0] = constrain(value, 0.3f, 3.0f);
      elbowScale[elbow][1] = constrain(arg3 != NULL ? atof(arg3) : value, 0.3f, 3.0f);
      Out.printf("%s: escala %.3f (paso positivo) / %.3f (paso negativo). «save» para quedartela\n",
                    SERVO_NAME[servo], elbowScale[elbow][0], elbowScale[elbow][1]);
    } else if (cmd == "burst" && isElbow) {
      burstScale[elbow] = constrain(value, 0.2f, 2.0f);
      Out.printf("%s: rafagas x %.2f. «save» para quedartelo\n", SERVO_NAME[servo], burstScale[elbow]);
    } else if (cmd == "slow" && isElbow) {
      if (!batteryOk()) {
        return;
      }
      servosLive = true;
      beginMotion();
      elbows[elbow].manual = false;
      float from = elbows[elbow].estimate;
      float rate = copysignf(LENTO_RATE, value);
      float seconds = fabsf(value) / LENTO_RATE;
      uint32_t start = millis();
      elbows[elbow].feedForward = rate;
      while (tick()) {
        float t = (millis() - start) / 1000.0f;
        if (t >= seconds) {
          break;
        }
        elbows[elbow].target = from + rate * t;
      }
      elbows[elbow].feedForward = 0.0f;
      elbows[elbow].target = from + value;
      waitMs(500);
      endMotion();
      Out.printf("%s: girado despacio %.0f grados segun el firmware (estimado %.1f). Mide lo que ha girado de verdad:\n"
                 "si son X grados, escribe «burst %s» con %.2f * X / %.0f.\n",
                 SERVO_NAME[servo], value, elbows[elbow].estimate - from, SERVO_ID[servo], burstScale[elbow], fabsf(value));
    } else if (cmd == "zone" && isElbow) {
      cfg.elbowDeadbandUs[elbow] = constrain(value, 0.0f, 250.0f);
      Out.printf("%s: zona muerta %.0f us\n", SERVO_NAME[servo], cfg.elbowDeadbandUs[elbow]);
    } else if (cmd == "brake" && isElbow) {
      elbowHoldUs[elbow] = constrain(value, 0.0f, 300.0f);
      Out.printf("%s: freno %.0f us (0 = sin freno). Prueba a moverlo con la mano; «save» para quedartelo\n",
                    SERVO_NAME[servo], elbowHoldUs[elbow]);
    } else if (cmd == "spin" && isElbow) {
      cfg.elbowSpinUs[elbow] = constrain(value, 50.0f, 1000.0f);
      Out.printf("%s: giro %.0f us (vuelve a «measure»)\n", SERVO_NAME[servo], cfg.elbowSpinUs[elbow]);
    } else if (cmd == "us") {
      if (!batteryOk()) {
        return;
      }
      servosLive = true;
      if (isElbow) {
        elbows[elbow].manual = true;
        elbows[elbow].rate = 0.0f;
        elbowsReferenced = false;
        pwmWriteUs(servo, constrain(value, PULSE_MIN, PULSE_MAX));
      } else {
        pwmWriteUs(servo, constrain(value, PULSE_MIN, PULSE_MAX));
        currentDeg[servo] = pulseToJoint(servo, lastPulse[servo]);
      }
      mode = MODE_STOPPED;
      Out.printf("%s a %.0f us\n", SERVO_NAME[servo], lastPulse[servo]);
    } else if (cmd == "angle") {
      if (!batteryOk()) {
        return;
      }
      if (!servosLive) {
        goRest();
      }
      beginMotion();
      if (isElbow) {
        if (!elbowsReferenced) {
          Out.println("Los codos no tienen cero: alinea los antebrazos y escribe «zero».");
        } else {
          elbows[elbow].manual = false;
          elbows[elbow].target = value;
          uint32_t start = millis();
          while (!elbowsSettled() && millis() - start < 5000 && tick()) {
          }
        }
      } else {
        float start = currentDeg[servo];
        int steps = (int)(fabsf(value - start) / 1.5f) + 1;    // unos 75 grados/s
        for (int k = 1; k <= steps; k++) {
          writeJoint(servo, start + (value - start) * k / steps);
          if (!tick()) {
            break;
          }
        }
      }
      endMotion();
      mode = MODE_STOPPED;
      Out.printf("%s en %.1f grados (pulso %.0f us)\n", SERVO_NAME[servo],
                    isElbow ? elbows[elbow].estimate : currentDeg[servo], lastPulse[servo]);
    } else {
      Out.println("Comando desconocido. Escribe «help».");
    }
  }
}

// ----------------------------------- setup / loop ----------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_NAME, WIFI_PASS);
  telnetServer.begin();
  telnetServer.setNoDelay(true);
  webBegin();                                                 // pagina con botones en http://192.168.4.1
  ArduinoOTA.setHostname("frogot");
  ArduinoOTA.setPassword(WIFI_PASS);
  ArduinoOTA.onStart([]() { servosOff(); });                 // al grabar por WiFi se sueltan los servos
  ArduinoOTA.begin();
  Out.println("\n=== Frogot: firmware de movimiento v12 (20/12/2026): LEDs todos/azul/rojo/verde y calibracion por defecto ===");
  Out.println("Codos: TABLA de velocidades medida (15/12), pulso minimo 100 us (19/12)");
  Out.printf("WiFi: red «%s» (clave %s). Terminal: telnet %s puerto 23\n", WIFI_NAME, WIFI_PASS,
             WiFi.softAPIP().toString().c_str());
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_BLUE, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  for (int e = 0; e < NUM_ELBOWS; e++) {
    elbows[e] = {PLAN[0].elbow, PLAN[0].elbow, 0.0f, 0.0f, false, 0, 0.0f, 0.0f};   // 16/12: manos en el suelo al encender
  }
  analogReadResolution(12);
  loadConfig();
  for (int i = 0; i < NUM_SERVOS; i++) {
    pwmAttach(i);
    pwmWriteUs(i, 0.0f);                                       // sin pulsos hasta saber que hay bateria
  }
  batteryVolts = readBatteryNow();
  for (int k = 0; k < 10; k++) {
    updateBattery();
    delay(10);
  }
  Out.printf("Bateria: %.2f V\n", batteryVolts);
  laserInit();
  printHelp();
  // Los codos se dejan a mano en su cero antes de encender: antebrazo alineado con el brazo
  elbowsReferenced = true;
  if (ignoreBattery) {
    Out.println("Bateria IGNORADA (IGNORE_BATTERY_AT_BOOT): sin corte por bateria baja.");
  }
  if (ignoreBattery || batteryVolts >= BAT_PRESENT_V) {
    goRest();
    if (cfg.autoStart && mode == MODE_REST && laserOk) {
      mission();
    }
  } else {
    Out.println("Sin bateria: espero a que enciendas el KCD1.");
  }
}

void loop() {
  tick();
  if (lineReady) {
    String line = serialLine;
    serialLine = "";
    lineReady = false;
    handleCommand(line);
  }
  if (batteryFault && mode != MODE_FAULT) {
    enterFault();
  }
  if (!ignoreBattery && mode != MODE_FAULT) {
    if (mode == MODE_NO_BATTERY && batteryVolts >= BAT_PRESENT_V + 0.5f) {
      Out.printf("Bateria detectada: %.2f V\n", batteryVolts);
      goRest();
    } else if (mode != MODE_NO_BATTERY && belowPresentSince != 0 && millis() - belowPresentSince > 1000) {
      Out.println("Bateria desconectada: servos sueltos.");
      servosOff();
      mode = MODE_NO_BATTERY;
    }
  }
  ButtonEvent event = buttonEvent;
  buttonEvent = EVENT_NONE;
  if (event == EVENT_LONG && mode != MODE_FAULT && mode != MODE_NO_BATTERY) {
    goRest();
  } else if (event == EVENT_SHORT) {
    if (mode == MODE_REST || mode == MODE_DONE) {
      mission();
    } else if (mode == MODE_READY) {
      climbStep();
    } else if (mode == MODE_STOPPED) {
      goRest();
    }
  }
}
