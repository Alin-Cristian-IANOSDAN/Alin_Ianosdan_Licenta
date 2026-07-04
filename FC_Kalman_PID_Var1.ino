#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ════════════════════════════════════════════════════
//  CONFIGURARE — modifică doar aici
// ════════════════════════════════════════════════════
//
//  ARHITECTURĂ:
//  - nRF24L01 primește comenzi (Roll, Pitch, Yaw, Throttle, TrimPitch, TrimYaw).
//  - Roll/Pitch din stick devin UNGHI ȚINTĂ (grade), trimis către bucla
//    de stabilizare PID care rulează la 250Hz.
//  - NUCLEUL 0: o task FreeRTOS dedicată citește MPU6050 și filtrează
//    unghiul cu filtrul Kalman 1D (IDENTIC cu varianta ta deja testată),
//    INDEPENDENT de restul programului — dacă I2C are vreo problemă,
//    se blochează DOAR acest task, nu și RF/PID/servo.
//  - NUCLEUL 1 (loop() implicit): citește ultima valoare Kalman calculată
//    (sub mutex) și calculează poziția servo-urilor de eleroane/profundor
//    prin PID, ca să atingă unghiul cerut.
//  - Yaw: dacă pilotul NU dă comandă de yaw (stick în deadband), rudder-ul
//    e controlat AUTOMAT, proporțional cu comanda BRUTĂ de roll de la stick
//    (NU unghiul măsurat — logică păstrată EXACT ca în receptorul simplu).
//    Dacă pilotul deviază maneta de yaw peste prag, comanda lui e folosită
//    DIRECT (pass-through cu trim), fără auto-coordonare.
//  - ESC: pass-through direct, cu rate limiter pentru tranziții line.
//
//  CONEXIUNI ESP32 (pinii de RF24/servo/ESC — PĂSTRAȚI din receptorul simplu;
//  MPU6050 e nou adăugat pe I2C):
//
//  nRF24L01      ESP32
//  ----------    -----
//  VCC      -->  3V3   (+ capacitor 10-100uF pe VCC/GND)
//  GND      -->  GND
//  CE       -->  GPIO 4
//  CSN      -->  GPIO 17
//  SCK      -->  GPIO 18   (SPI hardware - VSPI)
//  MOSI     -->  GPIO 23   (SPI hardware - VSPI)
//  MISO     -->  GPIO 19   (SPI hardware - VSPI)
//
//  Servo Roll   -->  GPIO 25
//  Servo Pitch  -->  GPIO 14
//  Servo Yaw    -->  GPIO 26
//  ESC          -->  GPIO 27
//
//  MPU6050 SDA  -->  GPIO 21   (nou adăugat)
//  MPU6050 SCL  -->  GPIO 22   (nou adăugat)
//
// ════════════════════════════════════════════════════

// ---- nRF24L01 ----
#define PIN_CE   4
#define PIN_CSN  17

// ---- Servo / ESC (păstrate din receptorul simplu) ----
#define PIN_SERVO_ROLL  25
#define PIN_SERVO_PITCH 14
#define PIN_SERVO_YAW   26
#define PIN_ESC         27

// ---- I2C MPU6050 (nou) ----
#define I2C_SDA 21
#define I2C_SCL 22

const byte RF_ADRESA[6] = "00001";
const uint8_t RF_CANAL  = 108;

// ---- MPU6050 / Kalman ----
#define MPU_ADDR 0x68
#define CALIBRATION_RANGE 2000
#define LOOP_TIMER 0.004f      // 4 ms => 250Hz, bucla IMU + Kalman + PID
                                // (folosit ca dt FIX in kalman_1d si PID,
                                //  EXACT ca in codul Kalman original)
const unsigned long LOOP_TIMER_US = (unsigned long)(LOOP_TIMER * 1000000.0f);

// Centre și limite fizice servo (NESCHIMBATE)
const int ROLL_CENTRU  = 90,  ROLL_MIN  = 50,  ROLL_MAX  = 130;
const int PITCH_CENTRU = 86,  PITCH_MIN = 53,  PITCH_MAX = 120;
const int YAW_CENTRU   = 90,  YAW_MIN   = 20,  YAW_MAX   = 160;

const int ESC_MIN = 1000;
const int ESC_MAX = 2000;

const int JOY_MIN = -512;
const int JOY_MAX =  511;

// Trim YAW (servo, pass-through) — IDENTIC cu receptorul simplu
const int TRIM_MIN = -5;
const int TRIM_MAX =  5;

// Trim PITCH — acum e offset pe UNGHIUL ȚINTĂ (nu pe poziția servo), pentru
// că Pitch e controlat prin PID de unghi, nu mai e pass-through.
// Crește valoarea dacă vrei un trim mai pronunțat.
const float TRIM_PITCH_DEG = 1.0f;   // grade offset per unitate trim TX (-5..+5)

// Unghiuri maxime cerute prin stick (mod fly-by-wire / self-level)
// Ajustează în funcție de aeronavă!
const float ANGLE_MAX_ROLL  = 45.0f;
const float ANGLE_MAX_PITCH = 45.0f;

// ── Viteză maximă de mișcare (rate limiter) ──────────────────────────────
// Pentru Roll/Pitch: limitează cât de rapid se schimbă UNGHIUL ȚINTĂ trimis
// către PID (NU poziția finală a servo-ului — aceea e rezultatul calculat
// de PID pe baza erorii față de unghiul Kalman măsurat).
// Pentru Yaw/ESC (pass-through, fără PID): limitează direct poziția fizică,
// exact ca în receptorul simplu.
const float VITEZA_MAX_ROLL_GPS   = 600.0f;  // grade/secundă, unghi țintă Roll
const float VITEZA_MAX_PITCH_GPS  = 600.0f;  // grade/secundă, unghi țintă Pitch
const float VITEZA_MAX_YAW_GPS    = 600.0f;  // grade/secundă, poziție servo Yaw
const float VITEZA_MAX_ESC_USPS   = 8000.0f; // µs/secundă, ESC

// ── Coordonare automată YAW <-> ROLL (anti-glisare în viraj) ─────────────
// IDENTIC cu receptorul simplu: folosește comanda BRUTĂ de roll de la stick
// (nu unghiul măsurat de IMU) — logică păstrată neschimbată, cum ai cerut.
const int16_t YAW_ZONA_MOARTA_PILOT  = 40;
const float   COORDONARE_YAW_CASTIG  = 0.5f;
const int     COORDONARE_YAW_SEMN    = 1;

// ════════════════════════════════════════════════════
//  STRUCTURA DATE — identică cu TX-ul
// ════════════════════════════════════════════════════
struct Comanda {
  int16_t Roll;
  int16_t Pitch;
  int16_t Yaw;
  int16_t Throttle;    // 0–100
  int16_t TrimPitch;   // -5 ... +5
  int16_t TrimYaw;     // -5 ... +5
};

// ════════════════════════════════════════════════════
//  OBIECTE
// ════════════════════════════════════════════════════
RF24  radio(PIN_CE, PIN_CSN);
Servo servoRoll;
Servo servoPitch;
Servo servoYaw;
Servo esc;

// ════════════════════════════════════════════════════
//  STARE — YAW / ESC (pass-through, IDENTIC cu receptorul simplu)
// ════════════════════════════════════════════════════
float pozActualaYaw = YAW_CENTRU;
float escActual      = ESC_MIN;

int tintaYaw = YAW_CENTRU;
int tintaESC = ESC_MIN;

int centrYaw = YAW_CENTRU;
int16_t trimYawVechi = 0;

unsigned long ultimaRX = 0;
const unsigned long FAILSAFE_MS = 500;

// ════════════════════════════════════════════════════
//  STARE — ROLL / PITCH (unghi țintă + PID)
// ════════════════════════════════════════════════════
float stickTintaRoll  = 0.0f;   // unghi cerut de stick, brut (fără trim/rampă)
float stickTintaPitch = 0.0f;

float trimPitchDeg     = 0.0f;
int16_t trimPitchVechi = 0;

float tintaRoll  = 0.0f;   // unghi țintă RAMPAT (rate-limited), trimis la PID
float tintaPitch = 0.0f;

// ════════════════════════════════════════════════════
//  STARE — MPU6050 / KALMAN (identic cu codul tău testat)
// ════════════════════════════════════════════════════
float RateRoll, RatePitch, RateYaw;
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;

float RateCalibrationRoll = 0;
float RateCalibrationPitch = 0;
float RateCalibrationYaw = 0;

// KalmanAngleRoll/KalmanAnglePitch sunt scrise de task-ul de pe nucleul 0
// si citite de bucla PID de pe nucleul 1 -> volatile + critical section
// (vezi kalmanMux mai jos) la fiecare acces, pentru consistenta.
volatile float KalmanAngleRoll = 0;
float KalmanUncertaintyAngleRoll = 4; // 2*2 — folosit DOAR de task-ul Kalman
volatile float KalmanAnglePitch = 0;
float KalmanUncertaintyAnglePitch = 4; // folosit DOAR de task-ul Kalman
float KalmanGain;
float Kalman1DOutput[] = { 0, 0 };

// ════════════════════════════════════════════════════
//  STARE — PID Roll / Pitch
// ════════════════════════════════════════════════════
float Kp_roll = 0.6, Ki_roll = 0.1, Kd_roll = 0.15;
float sumaEroareRoll = 0;
float ultimaRollFiltrat = 0;     // pentru derivativ pe măsurătoare (fără "kick")

float Kp_pitch = 0.6, Ki_pitch = 0.1, Kd_pitch = 0.15;
float sumaEroarePitch = 0;
float ultimaPitchFiltrat = 0;

// Anti-windup: integratorul (I) se acumulează DOAR când eroarea e sub acest
// prag (în °) — adică doar în regim de "fine-trim", aproape de țintă.
const float INTEGRAL_ERROR_THRESHOLD = 5.0f;
const float LIMITA_INTEGRATOR = 40.0f;

// ── Agresivitate filtrare Kalman ──────────────────────────────────────────
// KALMAN_VARIANTA_GIROSCOP   -> cât de mult te încrezi în integrarea giroscopică
//                                pe termen scurt (predicție). Valoare mai mică
//                                = predicție mai "rigidă", filtrare mai agresivă.
// KALMAN_VARIANTA_ACCELEROMETRU -> cât de mult te încrezi în unghiul brut
//                                calculat din accelerometru (măsurătoare).
//                                Valoare mai mare = ai mai puțină încredere în
//                                accelerometru = filtrare mai agresivă (rezultat
//                                mai neted, dar cu mai multă întârziere).
// Raportul dintre cele două decide gain-ul Kalman -> agresivitatea filtrării.
// Crescând KALMAN_VARIANTA_ACCELEROMETRU (sau scăzând KALMAN_VARIANTA_GIROSCOP)
// obții filtrare mai agresivă; fă-o gradual, fiecare pas vine cu mai multă
// întârziere în unghiul filtrat trimis la PID.
const float KALMAN_VARIANTA_GIROSCOP      = 16.0f;  // implicit: 4° std dev (4^2)
const float KALMAN_VARIANTA_ACCELEROMETRU = 25.0f;  // mărit de la 9 (3°) la 25 (5°) — filtrare mai agresivă

unsigned long lastTimePID = 0;   // micros(), pentru bucla IMU+PID de 250Hz
bool mpuOk = true;                // setat in setup() — daca MPU6050 nu raspunde,
                                   // bucla PID e oprita (Roll/Pitch raman la centru)
                                   // in loc sa primeasca date corupte de la senzor.

// ════════════════════════════════════════════════════
//  HELPER — RF / Servo pass-through (Yaw, ESC, trim Yaw) — NESCHIMBATE
// ════════════════════════════════════════════════════

// Calculează centrul efectiv: centruFizic + trim * 6 grade
int calcCentru(int centruFizic, int16_t trim) {
  int t = constrain((int)trim, TRIM_MIN, TRIM_MAX);
  return constrain(centruFizic + t*6, 0, 180);
}

// Mapează joystick-ul față de centrul efectiv cu trim
int calcServo(int16_t val, int centrEfectiv, int sMin, int sMax) {
  int v = constrain((int)val, JOY_MIN, JOY_MAX);
  if (v >= 0)
    return map(v, 0, JOY_MAX, centrEfectiv, sMax);
  else
    return map(v, JOY_MIN, 0, sMin, centrEfectiv);
}

int calcESC(int16_t throttle) {
  int t = constrain((int)throttle, 0, 100);
  return map(t, 0, 100, ESC_MIN, ESC_MAX);
}

// Mapează joystick-ul (-512..511) într-un unghi țintă (-angleMax..+angleMax)
float calcAngle(int16_t val, float angleMax) {
  int v = constrain((int)val, JOY_MIN, JOY_MAX);
  float deg = (float)v / (float)JOY_MAX * angleMax;
  return constrain(deg, -angleMax, angleMax);
}

// Rate limiter generic — aceeași logică ca în receptorul simplu, dar acum
// primește dt în SECUNDE (nu ms), ca să poată fi folosit și pentru rampa
// unghiului-țintă din bucla PID de 250Hz, și pentru poziția fizică Yaw/ESC.
float pasSpreTinta(float actual, float tinta, float vitezaPeSec, float dtSec) {
  float pasMax = vitezaPeSec * dtSec;
  float diff = tinta - actual;
  if (fabs(diff) <= pasMax) return tinta;
  return actual + (diff > 0 ? pasMax : -pasMax);
}

// ════════════════════════════════════════════════════
//  HELPER — MPU6050 / Kalman (EXACT ca în codul tău testat)
// ════════════════════════════════════════════════════

void kalman_1d(float &KalmanState, float &KalmanUncertainty, float KalmanInput, float KalmanMeasurement) {
  KalmanState += LOOP_TIMER * KalmanInput;
  KalmanUncertainty += LOOP_TIMER * LOOP_TIMER * KALMAN_VARIANTA_GIROSCOP;

  KalmanGain = KalmanUncertainty / (KalmanUncertainty + KALMAN_VARIANTA_ACCELEROMETRU);

  KalmanState += KalmanGain * (KalmanMeasurement - KalmanState);
  KalmanUncertainty *= (1 - KalmanGain);

  Kalman1DOutput[0] = KalmanState;
  Kalman1DOutput[1] = KalmanUncertainty;
}

void read_mpu6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6);
  int16_t AccXLSB = Wire.read() << 8 | Wire.read();
  int16_t AccYLSB = Wire.read() << 8 | Wire.read();
  int16_t AccZLSB = Wire.read() << 8 | Wire.read();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x43);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 6);
  int16_t GyroX = Wire.read() << 8 | Wire.read();
  int16_t GyroY = Wire.read() << 8 | Wire.read();
  int16_t GyroZ = Wire.read() << 8 | Wire.read();

  RateRoll  = (float)GyroX / 65.5;
  RatePitch = (float)GyroY / 65.5;
  RateYaw   = (float)GyroZ / 65.5;

  AccX = (float)AccXLSB / 4096.0 - 0.04;
  AccY = (float)AccYLSB / 4096.0;
  AccZ = (float)AccZLSB / 4096.0 - 0.03;

  AngleRoll  = atan2(AccY, sqrt(AccX * AccX + AccZ * AccZ)) * RAD_TO_DEG;
  AnglePitch = -atan2(AccX, sqrt(AccY * AccY + AccZ * AccZ)) * RAD_TO_DEG;
}

// ════════════════════════════════════════════════════
//  TASK PE NUCLEUL 0 — citire MPU6050 + filtrare Kalman
// ════════════════════════════════════════════════════
//  Rulează INDEPENDENT de bucla principală (care e pe nucleul 1, locul
//  implicit al loop() pe ESP32/Arduino). Așa, dacă I2C are vreo problemă
//  sau întârziere, se blochează DOAR acest task — niciodată RF/PID/servo
//  din bucla principală. Starea recursivă a filtrului (kRoll/kPitch +
//  incertitudini) trăiește local în task; doar rezultatul final e copiat
//  în variabilele globale, sub mutex, ca bucla principală să nu citească
//  vreodată o valoare pe jumătate actualizată.

portMUX_TYPE kalmanMux = portMUX_INITIALIZER_UNLOCKED;

void TaskIMUKalman(void *pvParametri) {
  TickType_t ultimaTrezire = xTaskGetTickCount();
  const TickType_t perioada = pdMS_TO_TICKS(4);   // 250Hz, ca LOOP_TIMER

  float kRoll        = KalmanAngleRoll;
  float kIncertRoll  = KalmanUncertaintyAngleRoll;
  float kPitch       = KalmanAnglePitch;
  float kIncertPitch = KalmanUncertaintyAnglePitch;

  for (;;) {
    read_mpu6050();
    RateRoll  -= RateCalibrationRoll;
    RatePitch -= RateCalibrationPitch;
    RateYaw   -= RateCalibrationYaw;

    kalman_1d(kRoll, kIncertRoll, RateRoll, AngleRoll);
    kRoll = Kalman1DOutput[0];
    kIncertRoll = Kalman1DOutput[1];

    kalman_1d(kPitch, kIncertPitch, RatePitch, AnglePitch);
    kPitch = Kalman1DOutput[0];
    kIncertPitch = Kalman1DOutput[1];

    portENTER_CRITICAL(&kalmanMux);
    KalmanAngleRoll  = kRoll;
    KalmanAnglePitch = kPitch;
    portEXIT_CRITICAL(&kalmanMux);

    vTaskDelayUntil(&ultimaTrezire, perioada);
  }
}

// ════════════════════════════════════════════════════
//  SETUP
// ════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);

  // ---- Servo / ESC — atașate ÎNAINTE de MPU6050, ca să ai mereu control
  // RF/servo funcțional chiar dacă senzorul are o problemă de conexiune ----
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoRoll.setPeriodHertz(50);   servoRoll.attach(PIN_SERVO_ROLL);   servoRoll.write(ROLL_CENTRU);
  servoPitch.setPeriodHertz(50);  servoPitch.attach(PIN_SERVO_PITCH); servoPitch.write(PITCH_CENTRU);
  servoYaw.setPeriodHertz(50);    servoYaw.attach(PIN_SERVO_YAW);     servoYaw.write(YAW_CENTRU);
  esc.setPeriodHertz(50);         esc.attach(PIN_ESC);                esc.writeMicroseconds(ESC_MIN);
  delay(2000);

  // ---- nRF24L01 ----
  radio.begin();
  radio.setAutoAck(false);
  radio.setDataRate(RF24_250KBPS);
  radio.setPayloadSize(sizeof(Comanda));
  radio.setChannel(RF_CANAL);
  radio.setPALevel(RF24_PA_LOW);
  radio.openReadingPipe(0, RF_ADRESA);
  radio.startListening();
  ultimaRX = millis();
  Serial.println("[OK] Servo + RF24 pornite.");

  // ---- I2C / MPU6050 ----
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(3);   // ms — IMPORTANT: la 250Hz, un ciclu complet trebuie
                        // sa dureze ~4ms. Un timeout de 50ms (vechea valoare)
                        // blocheaza TOT loop()-ul (inclusiv Yaw/ESC) la orice
                        // esec I2C ocazional. 3ms e suficient pentru o
                        // tranzactie normala (~0.3ms) fara sa tina sistemul
                        // blocat la o eroare.
  delay(250);

  // Verificare explicită: MPU6050 răspunde pe bus?
  Wire.beginTransmission(MPU_ADDR);
  byte mpuEroare = Wire.endTransmission();
  mpuOk = (mpuEroare == 0);
  if (!mpuOk) {
    Serial.print("[EROARE] MPU6050 nu raspunde pe I2C (cod ");
    Serial.print(mpuEroare);
    Serial.println("). Verifica SDA->GPIO21, SCL->GPIO22, VCC, GND si adresa (0x68/0x69).");
    Serial.println("Continui fara stabilizare PID — Roll/Pitch nu vor avea senzor valid.");
  }

  // Activare MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();

  // Configurare MPU6050 (DLPF, scale-uri) — EXACT ca în codul testat
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A); Wire.write(0x05); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1C); Wire.write(0x10); Wire.endTransmission();
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();

  // ---- Calibrare giroscop — EXACT ca în codul testat (doar dacă senzorul a răspuns) ----
  if (mpuEroare == 0) {
    Serial.println("Calibrare senzor... NU misca aeronava!");
    for (int i = 0; i < CALIBRATION_RANGE; i++) {
      read_mpu6050();
      RateCalibrationRoll  += RateRoll;
      RateCalibrationPitch += RatePitch;
      RateCalibrationYaw   += RateYaw;
      delay(1);
    }
    RateCalibrationRoll  /= CALIBRATION_RANGE;
    RateCalibrationPitch /= CALIBRATION_RANGE;
    RateCalibrationYaw   /= CALIBRATION_RANGE;
  }

  lastTimePID = micros();

  // ---- Lansare task IMU+Kalman pe nucleul 0 (doar dacă senzorul e OK) ----
  if (mpuOk) {
    xTaskCreatePinnedToCore(
      TaskIMUKalman,      // functia task-ului
      "TaskIMUKalman",    // nume (doar pentru debug)
      4096,                // stack (bytes)
      NULL,                // parametru
      1,                   // prioritate
      NULL,                // handle (nu avem nevoie)
      0                    // nucleul 0 (loop() ruleaza implicit pe nucleul 1)
    );
    Serial.println("[OK] Task IMU+Kalman pornit pe nucleul 0.");
  }

  Serial.println("[OK] Pornit. Bucla PID 250Hz activa pe nucleul 1.");
}

// ════════════════════════════════════════════════════
//  LOOP
// ════════════════════════════════════════════════════
void loop() {
  unsigned long acumMillis = millis();

  // dt (secunde) pentru rate limiterul Yaw/ESC — rulează la fiecare trecere
  // prin loop(), independent de bucla IMU+PID de 250Hz de mai jos.
  static unsigned long ultimaActualizareUs = 0;
  unsigned long acumUs = micros();
  float dtSecExtern = (acumUs - ultimaActualizareUs) / 1000000.0f;
  if (dtSecExtern <= 0.0f) dtSecExtern = 0.00001f;
  ultimaActualizareUs = acumUs;

  // ── 1. Recepție pachet RF (non-blocant) ─────────────
  if (radio.available()) {
    Comanda cmd;
    radio.read(&cmd, sizeof(cmd));
    ultimaRX = acumMillis;

    // Roll / Pitch -> unghi țintă brut (rampat mai jos, în bucla PID)
    stickTintaRoll  = calcAngle(cmd.Roll, ANGLE_MAX_ROLL);
    // Semn inversat pe Pitch — verifică în zbor/pe banc: dacă profundorul
    // reacționează invers, scoate minusul.
    stickTintaPitch = calcAngle(-cmd.Pitch, ANGLE_MAX_PITCH);

    // Trim Pitch -> offset pe unghiul țintă
    if (cmd.TrimPitch != trimPitchVechi) {
      trimPitchDeg = constrain((int)cmd.TrimPitch, TRIM_MIN, TRIM_MAX) * TRIM_PITCH_DEG;
      trimPitchVechi = cmd.TrimPitch;
      Serial.print("[TRIM] Pitch offset tinta: "); Serial.println(trimPitchDeg);
    }

    // Trim Yaw -> centru servo (pass-through) — NESCHIMBAT
    if (cmd.TrimYaw != trimYawVechi) {
      centrYaw = calcCentru(YAW_CENTRU, cmd.TrimYaw);
      trimYawVechi = cmd.TrimYaw;
      Serial.print("[TRIM] Yaw centru nou: "); Serial.println(centrYaw);
    }

    // Yaw: prioritate pilot, altfel coordonare automată cu ROLL-UL DE LA STICK
    // (logică IDENTICĂ cu receptorul simplu — neschimbată)
    bool pilotComandaYaw = abs(cmd.Yaw) > YAW_ZONA_MOARTA_PILOT;
    if (pilotComandaYaw) {
      tintaYaw = calcServo(cmd.Yaw, centrYaw, YAW_MIN, YAW_MAX);
    } else {
      int16_t yawAuto = (int16_t)constrain(
                           (float)cmd.Roll * COORDONARE_YAW_CASTIG * COORDONARE_YAW_SEMN,
                           JOY_MIN, JOY_MAX);
      tintaYaw = calcServo(yawAuto, centrYaw, YAW_MIN, YAW_MAX);
    }

    // Throttle -> direct (pass-through, cu rate limiter mai jos)
    tintaESC = calcESC(cmd.Throttle);
  }

  // ── 2. Failsafe
  if (acumMillis - ultimaRX > FAILSAFE_MS) {
    stickTintaRoll  = 0.0f;
    stickTintaPitch = -10.0f;   
    tintaYaw = centrYaw;
    tintaESC = ESC_MIN;// OPRIRE MOTOR
  }

  // ── 3. Rate limiter Yaw / ESC (pass-through, IDENTIC ca în receptorul simplu) ──
  pozActualaYaw = pasSpreTinta(pozActualaYaw, tintaYaw, VITEZA_MAX_YAW_GPS, dtSecExtern);
  escActual     = pasSpreTinta(escActual,     tintaESC, VITEZA_MAX_ESC_USPS, dtSecExtern);
  servoYaw.write((int)roundf(pozActualaYaw));
  esc.writeMicroseconds((int)roundf(escActual));

  // ── 4. Bucla IMU + Kalman + PID, STRICT la 250Hz (doar dacă MPU6050 e OK) ──
  unsigned long now = micros();

  if (!mpuOk) {
    static unsigned long ultimAvertisment = 0;
    if (acumMillis - ultimAvertisment >= 1000) {
      ultimAvertisment = acumMillis;
      Serial.println("[EROARE] MPU6050 indisponibil — Roll/Pitch raman la centru fix.");
    }
    servoRoll.write(ROLL_CENTRU);
    servoPitch.write(PITCH_CENTRU);
  }

  if (mpuOk && (now - lastTimePID >= LOOP_TIMER_US)) {
    lastTimePID = now;

   
    float kalmanRollLocal, kalmanPitchLocal;
    portENTER_CRITICAL(&kalmanMux);
    kalmanRollLocal  = KalmanAngleRoll;
    kalmanPitchLocal = KalmanAnglePitch;
    portEXIT_CRITICAL(&kalmanMux);

    tintaRoll  = pasSpreTinta(tintaRoll,  stickTintaRoll,                 VITEZA_MAX_ROLL_GPS,  LOOP_TIMER);
    tintaPitch = pasSpreTinta(tintaPitch, stickTintaPitch + trimPitchDeg, VITEZA_MAX_PITCH_GPS, LOOP_TIMER);

    // ==========================================
    // PID ROLL (Eleroane) 
    // ==========================================
    float eroareRoll = tintaRoll - kalmanRollLocal;
    if (eroareRoll > 180.0)  eroareRoll -= 360.0;
    if (eroareRoll < -180.0) eroareRoll += 360.0;

    float comp_P_roll = eroareRoll * Kp_roll;
    if (fabs(eroareRoll) < INTEGRAL_ERROR_THRESHOLD) {
      sumaEroareRoll += eroareRoll * LOOP_TIMER;
      sumaEroareRoll = constrain(sumaEroareRoll, -LIMITA_INTEGRATOR, LIMITA_INTEGRATOR);
    }
    float comp_I_roll = sumaEroareRoll * Ki_roll;

    
    float derivativRoll = -(kalmanRollLocal - ultimaRollFiltrat) / LOOP_TIMER;
    float comp_D_roll = derivativRoll * Kd_roll;

    float outputRoll = comp_P_roll + comp_I_roll + comp_D_roll;
    ultimaRollFiltrat = kalmanRollLocal;

    int pozitieServoRoll = constrain((int)round(ROLL_CENTRU + outputRoll), ROLL_MIN, ROLL_MAX);

    // ==========================================
    // PID PITCH (Profundor) — țintă = stick+trim rampat, măsură = unghi Kalman
    // ==========================================
    float eroarePitch = tintaPitch - kalmanPitchLocal;
    if (eroarePitch > 180.0)  eroarePitch -= 360.0;
    if (eroarePitch < -180.0) eroarePitch += 360.0;

    float comp_P_pitch = eroarePitch * Kp_pitch;
    if (fabs(eroarePitch) < INTEGRAL_ERROR_THRESHOLD) {
      sumaEroarePitch += eroarePitch * LOOP_TIMER;
      sumaEroarePitch = constrain(sumaEroarePitch, -LIMITA_INTEGRATOR, LIMITA_INTEGRATOR);
    }
    float comp_I_pitch = sumaEroarePitch * Ki_pitch;

    float derivativPitch = -(kalmanPitchLocal - ultimaPitchFiltrat) / LOOP_TIMER;
    float comp_D_pitch = derivativPitch * Kd_pitch;

    float outputPitch = comp_P_pitch + comp_I_pitch + comp_D_pitch;
    ultimaPitchFiltrat = kalmanPitchLocal;

    int pozitieServoPitch = constrain((int)round(PITCH_CENTRU + outputPitch), PITCH_MIN, PITCH_MAX);

    // ==========================================
    // Scriere servo Roll / Pitch
    // ==========================================
    servoRoll.write(pozitieServoRoll);
    servoPitch.write(pozitieServoPitch);

    // ==========================================
    // Monitorizare Serial (o dată la ~60ms)
    // ==========================================
    static unsigned long ultimaAfisare = 0;
    if (millis() - ultimaAfisare >= 60) {
      ultimaAfisare = millis();
      Serial.print("R_tinta:");   Serial.print(tintaRoll, 1);
      Serial.print(" R_kalman:"); Serial.print(kalmanRollLocal, 1);
      Serial.print(" R_srv:");    Serial.print(pozitieServoRoll);
      Serial.print(" || P_tinta:");   Serial.print(tintaPitch, 1);
      Serial.print(" P_kalman:");     Serial.print(kalmanPitchLocal, 1);
      Serial.print(" P_srv:");        Serial.print(pozitieServoPitch);
      Serial.print(" || Yaw_srv:");   Serial.print((int)roundf(pozActualaYaw));
      Serial.print(" ESC:");          Serial.println((int)roundf(escActual));
    }
  }
}
