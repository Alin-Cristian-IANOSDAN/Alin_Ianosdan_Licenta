#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>
#include <ESP32Servo.h>   // <-- ATENȚIE: necesită biblioteca "ESP32Servo"
                          //     (Library Manager -> caută "ESP32Servo" de
                          //     Kevin Harrington / madhephaestus)

// ════════════════════════════════════════════════════
//  CONFIGURARE — modifică doar aici
// ════════════════════════════════════════════════════
//
//  CONEXIUNI ESP32 (exemplu placă DevKit 30/38 pini):
//
//  nRF24L01      ESP32
//  ----------    -----
//  VCC      -->  3V3   (recomandat: capacitor 10-100uF intre VCC si GND
//                        lipit chiar pe pinii modulului — nRF24 e sensibil
//                        la zgomot pe alimentare si poate da resete random)
//  GND      -->  GND
//  CE       -->  GPIO 4
//  CSN      -->  GPIO 17
//  SCK      -->  GPIO 18   (SPI hardware - VSPI)
//  MOSI     -->  GPIO 23   (SPI hardware - VSPI)
//  MISO     -->  GPIO 19   (SPI hardware - VSPI)
//  IRQ      -->  (neconectat)
//
//  Servo Roll   -->  GPIO 25
//  Servo Pitch  -->  GPIO 14
//  Servo Yaw    -->  GPIO 26
//  ESC          -->  GPIO 27
//
//  NOTĂ: GPIO 0, 2, 5, 12, 15 sunt "strapping pins" (afectează modul de
//  boot al ESP32) — au fost evitate intenționat în alocarea de mai sus.
//  GPIO 34-39 sunt doar input — nu pot fi folosite pentru servo/ESC.
//
//  Semnalele de servo/ESC ies pe 3.3V (logică ESP32). Majoritatea
//  servo-urilor și ESC-urilor moderne citesc corect un semnal de 3.3V,
//  dar dacă observi comportament instabil, poți trece semnalul printr-un
//  level shifter spre 5V.
//
// ════════════════════════════════════════════════════

#define PIN_CE   4
#define PIN_CSN  17

// ---- Servo / ESC ----
#define PIN_SERVO_ROLL  25
#define PIN_SERVO_PITCH 14
#define PIN_SERVO_YAW   26
#define PIN_ESC         27

const byte RF_ADRESA[6] = "00001";
const uint8_t RF_CANAL  = 108;

// Centre și limite fizice ale servo-urilor
const int ROLL_CENTRU  = 90,  ROLL_MIN  = 50,  ROLL_MAX  = 130;
const int PITCH_CENTRU = 86,  PITCH_MIN = 53,  PITCH_MAX = 120;
const int YAW_CENTRU   = 90,  YAW_MIN   = 20,  YAW_MAX   = 160;

const int ESC_MIN = 1000;
const int ESC_MAX = 2000;

const int JOY_MIN = -512;
const int JOY_MAX =  511;

// Trim: fiecare unitate = 1 grad deplasare față de centru
// Range TX: -5 ... +5  →  centru ±5 grade
const int TRIM_MIN = -5;
const int TRIM_MAX =  5;

// ════════════════════════════════════════════════════
//  VITEZĂ MAXIMĂ DE MIȘCARE — AICI reglezi fluiditatea
// ════════════════════════════════════════════════════
//
//  Cât de repede are voie poziția FIZICĂ a servo-ului să se
//  schimbe, indiferent cât de mult s-a schimbat comanda dintr-o
//  dată. Unitate: grade / secundă (pentru ESC: microsecunde / secundă).
//
//  - Valoare mare  -> reacție mai rapidă, dar mai "sacadat" pe salturi mari
//  - Valoare mică  -> mișcare foarte lină, dar răspuns mai lent
//
//  Un servo obișnuit (fără sarcină) face ~60° in 0.10-0.20s, adică
//  undeva intre 300-600°/s "fizic posibil". Pornește de la valorile
//  de mai jos și ajustează după cum simți avionul/drona din mână.
//
const float VITEZA_MAX_ROLL_GPS   = 300.0;  // grade/secundă, Roll (fără trim)
const float VITEZA_MAX_PITCH_GPS  = 300.0;  // grade/secundă, Pitch
const float VITEZA_MAX_YAW_GPS    = 300.0;  // grade/secundă, Yaw
const float VITEZA_MAX_ESC_USPS   = 4000.0; // µs/secundă pentru ESC
                                             // (4000 = 0->100% in ~0.25s;
                                             //  pune o valoare foarte mare,
                                             //  ex. 50000, dacă vrei throttle
                                             //  practic instant)

// La cât de des recalculăm un "pas" — mai mic = mișcare mai fină,
// dar mai mult overhead. 5ms e un compromis bun.
const unsigned long PERIOADA_BUCLA_MS = 5;

// ════════════════════════════════════════════════════
//  COORDONARE YAW <-> ROLL (anti-glisare în viraj)
// ════════════════════════════════════════════════════
//
//  Dacă pilotul NU dă comandă de yaw (joystick yaw aproape de centru),
//  direcția se mișcă automat proporțional cu roll-ul, ca să compenseze
//  glisarea din viraj (gen "rudder mixing" clasic la avioane).
//  Dacă pilotul DĂ comandă de yaw, comanda lui are prioritate totală
//  și mixajul automat se dezactivează instant.
//
//  YAW_ZONA_MOARTA_PILOT -> cât de mult poate sta joystick-ul de yaw
//  față de centru ca să fie considerat "tot pe neutru" (din JOY_MIN..JOY_MAX)
//  COORDONARE_YAW_CASTIG -> cât yaw automat se aplică per unitate de roll
//  (0.0 = dezactivat, 1.0 = yaw-ul automat ar atinge maximul în același timp
//  cu roll-ul). Pornește mic (0.2-0.3) și crește dacă simți că avionul
//  glisează încă în viraj.
//  COORDONARE_YAW_SEMN -> +1 sau -1, schimbă sensul dacă observi că
//  direcția merge în sensul greșit fată de viraj.
//
const int16_t YAW_ZONA_MOARTA_PILOT  = 30;
const float   COORDONARE_YAW_CASTIG  = 0.2;//0.5 este agresiv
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
//  STARE
// ════════════════════════════════════════════════════

// Poziția FIZICĂ curentă (ce se scrie efectiv pe servo), in float
// pentru precizie sub-grad — se mișcă lin spre "ținta" de mai jos.
float pozActualaRoll   = ROLL_CENTRU;
float pozActualaPitch  = PITCH_CENTRU;
float pozActualaYaw    = YAW_CENTRU;
float escActual        = ESC_MIN;

// Ținta — ce ar trebui să fie poziția conform ultimei comenzi primite
// (calculată instant din pachet, dar NU se scrie direct pe servo)
int tintaRoll   = ROLL_CENTRU;
int tintaPitch  = PITCH_CENTRU;
int tintaYaw    = YAW_CENTRU;
int tintaESC    = ESC_MIN;

// Centre efective — se modifică odată cu trim-ul
int centrPitch = PITCH_CENTRU;
int centrYaw   = YAW_CENTRU;

// Valorile de trim din ciclul anterior — detectăm schimbarea
int16_t trimPitchVechi = 0;
int16_t trimYawVechi   = 0;

unsigned long ultimaRX = 0;
unsigned long ultimaActualizare = 0;
const unsigned long FAILSAFE_MS = 500;

// ════════════════════════════════════════════════════
//  HELPER
// ════════════════════════════════════════════════════

// Calculează centrul efectiv: centruFizic + trim * 3 grade
int calcCentru(int centruFizic, int16_t trim) {
  int t = constrain((int)trim, TRIM_MIN, TRIM_MAX);
  return constrain(centruFizic + t*6, 0, 180);
}

// Mapează joystick-ul față de centrul efectiv cu trim
// Când joystick-ul e la zero → ținta servo-ului e centrEfectiv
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

// Mișcă "actual" cu maxim "vitezaPeSec" unități, in direcția "tinta",
// pe durata "dtMs" milisecunde. Dacă diferența e mai mică decât pasul
// maxim posibil, ajunge direct la țintă (nu mai oscilează in jurul ei).
float pasSpreTinta(float actual, float tinta, float vitezaPeSec, unsigned long dtMs) {
  float pasMax = vitezaPeSec * (dtMs / 1000.0f);
  float diff = tinta - actual;
  if (fabs(diff) <= pasMax) return tinta;
  return actual + (diff > 0 ? pasMax : -pasMax);
}

// ════════════════════════════════════════════════════
//  SETUP
// ════════════════════════════════════════════════════

void setup() {
  Serial.begin(115200);

  servoRoll.setPeriodHertz(50);
  servoPitch.setPeriodHertz(50);
  servoYaw.setPeriodHertz(50);
  esc.setPeriodHertz(50);

  servoRoll.attach(PIN_SERVO_ROLL);   servoRoll.write(ROLL_CENTRU);
  servoPitch.attach(PIN_SERVO_PITCH); servoPitch.write(PITCH_CENTRU);
  servoYaw.attach(PIN_SERVO_YAW);     servoYaw.write(YAW_CENTRU);

  esc.attach(PIN_ESC);
  esc.writeMicroseconds(ESC_MIN);
  delay(2000);

  radio.begin();
  radio.setAutoAck(false);
  radio.setDataRate(RF24_250KBPS);
  radio.setPayloadSize(sizeof(Comanda));
  radio.setChannel(RF_CANAL);
  radio.setPALevel(RF24_PA_HIGH);
  radio.openReadingPipe(0, RF_ADRESA);
  radio.startListening();

  ultimaRX = millis();
  ultimaActualizare = millis();
  Serial.println("[OK] Pornit.");
}

// ════════════════════════════════════════════════════
//  LOOP
// ════════════════════════════════════════════════════

void loop() {
  unsigned long acum = millis();
  unsigned long dt = acum - ultimaActualizare;
  if (dt == 0) dt = 1;   // evită un pas de mărime 0 la rulări foarte rapide
  ultimaActualizare = acum;

  // ── Recepție pachet — actualizează doar ȚINTA, nu poziția fizică ──
  if (radio.available()) {
    Comanda cmd;
    radio.read(&cmd, sizeof(cmd));
    ultimaRX = acum;

    if (cmd.TrimPitch != trimPitchVechi) {
      centrPitch     = calcCentru(PITCH_CENTRU, cmd.TrimPitch);
      trimPitchVechi = cmd.TrimPitch;
      Serial.print("[TRIM] Pitch centru nou: "); Serial.println(centrPitch);
    }

    if (cmd.TrimYaw != trimYawVechi) {
      centrYaw     = calcCentru(YAW_CENTRU, cmd.TrimYaw);
      trimYawVechi = cmd.TrimYaw;
      Serial.print("[TRIM] Yaw centru nou: "); Serial.println(centrYaw);
    }

    tintaRoll  = calcServo(cmd.Roll,   ROLL_CENTRU, ROLL_MIN,  ROLL_MAX);
    tintaPitch = calcServo(-cmd.Pitch, centrPitch,  PITCH_MIN, PITCH_MAX);
    tintaESC   = calcESC(cmd.Throttle);

    // ── Yaw: prioritate pilot, altfel coordonare automată cu roll ──
    bool pilotComandaYaw = abs(cmd.Yaw) > YAW_ZONA_MOARTA_PILOT;

    if (pilotComandaYaw) {
      // Pilotul mișcă manșa de yaw -> comanda lui are prioritate totală
      tintaYaw = calcServo(cmd.Yaw, centrYaw, YAW_MIN, YAW_MAX);
    } else {
      // Yaw neutru la pilot -> direcție automată, proporțională cu roll-ul,
      // pentru a preveni glisarea în viraj
      int16_t yawAuto = (int16_t)constrain(
                           (float)cmd.Roll * COORDONARE_YAW_CASTIG * COORDONARE_YAW_SEMN,
                           JOY_MIN, JOY_MAX);
      tintaYaw = calcServo(yawAuto, centrYaw, YAW_MIN, YAW_MAX);
    }
  }

  // ── Failsafe — ținta se duce la centru/minim, dar tot lin ────────
  if (acum - ultimaRX > FAILSAFE_MS) {
    tintaRoll  = ROLL_CENTRU;
    tintaPitch = centrPitch;
    tintaYaw   = centrYaw;
    tintaESC   = ESC_MIN;
  }

  // ── Interpolare: la FIECARE iterație (pachet nou sau nu) poziția ──
  // ── fizică face un pas limitat spre țintă ─────────────────────────
  pozActualaRoll  = pasSpreTinta(pozActualaRoll,  tintaRoll,  VITEZA_MAX_ROLL_GPS,  dt);
  pozActualaPitch = pasSpreTinta(pozActualaPitch, tintaPitch, VITEZA_MAX_PITCH_GPS, dt);
  pozActualaYaw   = pasSpreTinta(pozActualaYaw,   tintaYaw,   VITEZA_MAX_YAW_GPS,   dt);
  escActual       = pasSpreTinta(escActual,       tintaESC,   VITEZA_MAX_ESC_USPS,  dt);

  servoRoll.write((int)roundf(pozActualaRoll));
  servoPitch.write((int)roundf(pozActualaPitch));
  servoYaw.write((int)roundf(pozActualaYaw));
  esc.writeMicroseconds((int)roundf(escActual));

  static unsigned long ultimulPrint = 0;
  if (acum - ultimulPrint > 100) {   // print de debug, nu la fiecare buclă
    ultimulPrint = acum;
    Serial.print("Roll:");   Serial.print(pozActualaRoll, 1);
    Serial.print(" ->");     Serial.print(tintaRoll);
    Serial.print(" Pitch:"); Serial.print(pozActualaPitch, 1);
    Serial.print(" ->");     Serial.print(tintaPitch);
    Serial.print(" Yaw:");   Serial.print(pozActualaYaw, 1);
    Serial.print(" ->");     Serial.print(tintaYaw);
    Serial.print(" ESC:");   Serial.println((int)roundf(escActual));
  }

  delay(PERIOADA_BUCLA_MS);
}