/*
  ============================================================================
   R0b0 D0ba – ursul robotic din „Jocul Ursului" (Bucovina / Moldova)
   („dobă" = tobă, în graiul popular)
  ----------------------------------------------------------------------------
   Platformă : Arduino UNO + QGPMaker MotorShield V5.x + șasiu 4WD mecanum
               + receptor PS2 (din kit)
   Urechea   : laptopul ascultă toba (web/urechea_digitala.html, în Chrome sau
               Edge) și trimite litera 'B' pe cablul USB la fiecare lovitură.
               Opțional: microfon pe robot, pe A0 (MIC_ROBOT 1).
   Extra     : servo pentru cap și labe (PWM0..PWM2), ochi LED (PWM4, PWM5),
               difuzor în gura ursului (A1); opțional 4 x HC-SR04: unul în
               piept (pereți, salut) și trei cu fața în jos (marginea mesei)

   Ce face:
   - La pornire HIBERNEAZĂ: ochii „respiră", din când în când sforăie.
   - START sau un ropot de 5 bătăi -> „Învierea": un singur tur, lent, pe loc.
   - Treaz: la fiecare bătaie de tobă (laptop, microfon sau □ / △) se mișcă
     rapid stânga-dreapta, pe loc.
   - După ce a dansat, dacă toba tace 5 s -> „Moartea ursului".
   - SIGURANȚĂ (cu senzorii montați): nu cade de pe masă, nu intră în perete.
   - Ursarul (maneta PS2) îl poate conduce manual oricând.

   Biblioteci: fișierele QGPMaker / PS2X sunt în acest folder. Placa: Arduino Uno.
  ============================================================================
*/

#include <Wire.h>
#include <EEPROM.h>
#include "PS2X_lib.h"
#include "QGPMaker_MotorShield.h"
#include "tipuri.h"   // tipurile trebuie să fie aici, înaintea funcțiilor

// ============================ CONFIGURARE ===================================

// ---------- CE ARE MONTAT (1 = da, 0 = nu) ----------
#define USE_MARGINI  0  // senzorii de margine: puneți 1 DOAR după ce trec TEST_SENZORI
                        // (cu 1 și senzori nelegați/nemontați, robotul crede că e la margine
                        //  și se oprește după câțiva cm)
#define TIP_MARGINE  2  // 2 = 3 ultrasonice cu fața în jos; 1 = 4 senzori IR (FC-51)
#define USE_US_FATA  1  // ultrasonicul din piept (pereți + salut): 1 după TEST_SENZORI
#define USE_US_SPATE 0  // ultrasonic de perete în spate (doar cu TIP_MARGINE 1)
#define SUNET        2  // 2 = sunete făcute de Arduino pe difuzor (pinul A1)
                        // 3 = modul ISD1820 cu un mormăit real înregistrat (PLAYL pe A1)
                        // 1 = DFPlayer Mini (mp3 de pe card); 0 = fără sunet
#define SFORAIT      1  // sforăie cât hibernează
#define USE_LAPTOP   1  // 1 = laptopul aude toba (pagina urechea_digitala.html) și trimite bătăile pe USB
#define MIC_ROBOT    0  // 1 = ascultă și microfonul de pe robot (KY-037); 0 = doar laptopul
#define MIC_METODA   2  // 2 = energia pe 20 ms (prinde și semnal foarte slab); 1 = vârful (vechi)
#define SERVO_360    1  // 1 = brațe cu SG90 „360°” (rotație continuă); 0 = SG90 de 180°

// ---------- TESTE (puneți 1 doar pe rând, apoi înapoi 0) ----------
#define DEBUG_MIC    0  // Serial Plotter (115200): reglajul microfonului
#define TEST_ROTI    0  // fiecare motor se învârte pe rând (robotul pe o cutie!)
#define TEST_BUTOANE 0  // Serial Monitor (115200): ce buton apăsați
#define TEST_SENZORI 0  // Serial Monitor (115200): ce văd senzorii

// ---------- ROȚI: completați după TEST_ROTI ----------
const uint8_t MOTOR_FATA_STANGA   = 1;
const uint8_t MOTOR_SPATE_STANGA  = 2;
const uint8_t MOTOR_SPATE_DREAPTA = 3;
const uint8_t MOTOR_FATA_DREAPTA  = 4;
const bool INVERS_M1 = false;   // true = la test, roata s-a învârtit ÎNAPOI
const bool INVERS_M2 = false;
const bool INVERS_M3 = false;
const bool INVERS_M4 = false;

// ---------- PINI ----------
// Header „Ultrasonic" de pe shield: pinul TRIG = A0, pinul ECHO = A1
const uint8_t MIC_PIN     = A0;  // microfon OUT/AO -> pinul TRIG al headerului
const uint8_t DF_BUSY_PIN = A1;  // SUNET 1: DFPlayer BUSY -> pinul ECHO al headerului
const uint8_t TON_PIN     = A1;  // SUNET 2: difuzor (prin 330 ohmi) -> pinul ECHO
                                 // SUNET 3: pinul PLAYL al ISD1820 -> pinul ECHO
// SUNET 3: cât din înregistrare se aude la fiecare moment (ms, de la început)
const uint16_t ISD_MS_MORMAIT = 1500;  // învierea
const uint16_t ISD_MS_MOARTE  = 3000;  // moartea (toată înregistrarea)
const uint16_t ISD_MS_SALUT   = 700;
const uint16_t ISD_MS_AVERT   = 500;   // margine, perete
// Ultrasonicele: TRIG/ECHO în găurile numerotate de pe rândul de jos al shield-ului,
// VCC/GND de pe breadboard (alimentat din coloana Servo 7: mijloc +5V, jos GND).
// Cablurile encoderelor se scot: folosesc aceiași pini 2..9.
const uint8_t US_FATA_TRIG  = 9, US_FATA_ECHO  = 8;  // găurile 9 și 8: ultrasonic în piept
// TIP_MARGINE 2: trei ultrasonice cu fața în jos
const uint8_t JOS_FS_TRIG = 3, JOS_FS_ECHO = 2;  // găurile 3 și 2: față-stânga
const uint8_t JOS_FD_TRIG = 5, JOS_FD_ECHO = 4;  // găurile 5 și 4: față-dreapta
const uint8_t JOS_S_TRIG  = 7, JOS_S_ECHO  = 6;  // găurile 7 și 6: spate, la mijloc
const uint16_t MASA_MAX_CM = 12;  // în jos: mai departe de atât = margine
// TIP_MARGINE 1: senzori IR, câte un fir OUT
const uint8_t US_SPATE_TRIG = 7, US_SPATE_ECHO = 6;  // Encoder2 (doar cu IR)
const uint8_t PIN_MARGINE_FS = 3;  // față-stânga   (Encoder3)
const uint8_t PIN_MARGINE_FD = 2;  // față-dreapta  (Encoder3)
const uint8_t PIN_MARGINE_SS = 5;  // spate-stânga  (Encoder4)
const uint8_t PIN_MARGINE_SD = 4;  // spate-dreapta (Encoder4)
const bool    MARGINE_E_HIGH = true; // FC-51 / TCRT5000: OUT = HIGH când nu vede masa
const uint8_t PS2_CLK = 13, PS2_CMD = 11, PS2_ATT = 10, PS2_DAT = 12;

// Canalele de pe shield: PWM0 = cap, PWM1 = laba stângă, PWM2 = laba dreaptă,
// PWM3 = falcă (opțional), PWM4 / PWM5 = ochii. Motoarele folosesc 8..15.
const uint8_t CH_EYE_L = 4, CH_EYE_R = 5;

// ---------- DISTANȚE (cm) ----------
const uint16_t OBSTACOL_CM     = 20;  // obiect mai aproape de atât în fața pieptului = nu mai merge înainte
const uint16_t US_FATA_MAX_CM  = 40;  // senzorul din piept „vede” doar până aici; mai departe = drum liber
const bool     SALUT_VIZITATORI = false; // true = salută / se dă înapoi când vine cineva (mișcă robotul)
const uint16_t VIZITATOR_CM    = 50;  // salută când vine cineva
const uint16_t PREA_APROAPE_CM = 10;  // mârâie și se dă un pas înapoi

// ---------- MIȘCĂRI ----------
const uint8_t  MANUAL_SPEED    = 180;   // condus din manetă
const uint16_t MANUAL_SOFT_MS  = 300;   // din manetă pornește lin (0 = brusc): motoarele trag
                                        // mai puțin curent la pornire și placa nu se resetează
const uint8_t  SHIMMY_SPEED    = 220;   // dansul: stânga-dreapta rapid
const bool     DANS_ROTIRE     = false; // true = se răsucește stânga-dreapta
const uint8_t  SPIN_SPEED      = 140;   // turul de la înviere
const uint16_t SPIN_MS_IMPLICIT = 2500; // până îl calibrați cu R3
const uint8_t  SLOW_SPEED      = 120;   // moarte și salut
const uint8_t  ESCAPE_SPEED    = 160;   // retragerea de la margine / perete
const uint16_t RAMP_MS         = 250;   // pornire și oprire lină
const uint8_t  RAMP_MIN_SPEED  = 70;

// Unghiuri servo – AJUSTAȚI după montaj (0..180)
const uint8_t HEAD_ANG[3]  = {130, 90, 60};   // [JOS, MIJLOC, SUS]
const uint8_t PAWL_ANG[3]  = {150, 90, 30};   // [JOS, MIJLOC, SUS] stânga
const uint8_t PAWR_ANG[3]  = { 30, 90, 150};  // [JOS, MIJLOC, SUS] dreapta
const uint8_t JAW_ANG[2]   = { 90, 60};       // [ÎNCHISĂ, DESCHISĂ]
// Doar pentru SERVO_360 1: cât de repede și cât timp „flutură" o labă
const uint8_t  FLAP_SPEED = 35;   // 10..80 (mai mare = mișcare mai mare)
const uint16_t FLAP_MS    = 110;  // ms într-un sens, apoi tot atât înapoi

// ---------- BRAȚELE (SG90 360°): PWM1 = bățul stâng, PWM2 = bățul drept ----------
// Cât țineți apăsat L3 (apăsați stickul stâng), brațele se leagănă: stângul puțin în FAȚĂ și
// dreptul puțin în SPATE în același timp, apoi amândouă înapoi la locul lor, și tot așa.
// Când dați drumul, se opresc la locul lor. Altfel brațele stau pe loc (și în dans).
// Dus și întors au exact același număr de impulsuri, deci bețele revin mereu unde au fost.
const uint8_t  BRAT_PULS       = 1;     // cât de departe: atâtea impulsuri de 20 ms (1 = cel mai puțin)
const uint8_t  BRAT_VITEZA     = 50;    // 50 = maxim, dus = întors. Mai mic = mișcare mai mică,
                                        // dar sub ~30 un băț poate începe să fugă într-o parte
const uint16_t BRAT_PAUZA_MS   = 200;   // cât stă între „dus” și „întors”
const bool     BRAT_INVERS_L   = false; // true dacă bățul STÂNG merge în spate în loc de în față
const bool     BRAT_INVERS_R   = false; // true dacă bățul DREPT merge în față în loc de în spate

// ---------- SUNETE: card microSD, folderul /mp3/ ----------
const uint8_t TR_GROWL       = 1;   // 0001.mp3 mormăit (înviere)
const uint8_t TR_DEATH       = 2;   // 0002.mp3 moartea ursului
const uint8_t TR_STORY_FIRST = 3;   // 0003.mp3 ... povești
const uint8_t TR_STORY_LAST  = 7;   // ... 0007.mp3
const uint8_t TR_SALUT       = 8;   // 0008.mp3 mormăit prietenos (salut)
const uint8_t TR_WARN        = 9;   // 0009.mp3 mârâit de avertizare
const uint8_t TR_SNORE       = 10;  // 0010.mp3 sforăit
const uint8_t DF_VOLUME      = 20;  // 0..30 (difuzor de 0,5 W: nu mai sus de ~22)

// ---------- RITUAL ----------
const unsigned long SILENCE_TO_DIE_MS  = 5000;   // atâta liniște după dans = moare
const uint8_t       BEATS_BEFORE_DEATH = 4;      // moare doar după ce a dansat măcar atât
const unsigned long ROLL_WINDOW_MS     = 1600;
const uint8_t       ROLL_BEATS         = 5;
const unsigned long SNORE_EVERY_MS     = 20000;
const unsigned long SALUT_PAUZA_MS     = 15000;

uint8_t micSens = 9;   // sensibilitate microfon 1..9 (R2 / L2); se ține minte după oprire
                       // 9 = cea mai mare, potrivită pentru KY-037 pe AO (semnal slab)

#define SERIAL_DEBUG (DEBUG_MIC || TEST_ROTI || TEST_BUTOANE || TEST_SENZORI)
#define USE_DFPLAYER (SUNET == 1)
#define USE_TON      (SUNET == 2)
#define USE_ISD      (SUNET == 3)

#if USE_MARGINI && TIP_MARGINE == 2 && USE_US_SPATE
#error "Cu margini ultrasonice nu mai e loc pentru ultrasonicul din spate: puneti USE_US_SPATE 0"
#endif

// ======================= OBIECTE HARDWARE ===================================

QGPMaker_MotorShield AFMS = QGPMaker_MotorShield();
PS2X ps2x;
QGPMaker_DCMotor *M[4];
QGPMaker_Servo   *SV[4];

// ======================= MIȘCĂRI DE BAZĂ ====================================

enum Move : uint8_t { M_STOP, M_FWD, M_BACK, M_STRAFE_L, M_STRAFE_R, M_ROT_L, M_ROT_R };
const uint8_t OPPOSITE[7] = {M_STOP, M_BACK, M_FWD, M_STRAFE_R, M_STRAFE_L, M_ROT_R, M_ROT_L};

// Sensul roților: față-stânga, spate-stânga, spate-dreapta, față-dreapta
const int8_t DIRS[7][4] = {
  { 0,  0,  0,  0},  // M_STOP
  {+1, +1, +1, +1},  // M_FWD
  {-1, -1, -1, -1},  // M_BACK
  {-1, +1, -1, +1},  // M_STRAFE_L
  {+1, -1, +1, -1},  // M_STRAFE_R
  {-1, -1, +1, +1},  // M_ROT_L  (pe loc)
  {+1, +1, -1, -1},  // M_ROT_R  (pe loc)
};
const uint8_t POS_MOTOR[4] = {MOTOR_FATA_STANGA, MOTOR_SPATE_STANGA,
                              MOTOR_SPATE_DREAPTA, MOTOR_FATA_DREAPTA};
const bool INVERS[4] = {INVERS_M1, INVERS_M2, INVERS_M3, INVERS_M4};

uint8_t curMove = 255, curSpeed = 0;

void drive(uint8_t mv, uint8_t spd) {
  if (mv == M_STOP) spd = 0;
  if (mv == curMove && spd == curSpeed) return;   // nu retrimitem pe I2C
  curMove = mv; curSpeed = spd;
  for (uint8_t p = 0; p < 4; p++) {
    uint8_t m = POS_MOTOR[p] - 1;
    int8_t d = DIRS[mv][p];
    if (INVERS[m]) d = -d;
    M[m]->setSpeed(d == 0 ? 0 : spd);
    M[m]->run(d > 0 ? FORWARD : (d < 0 ? BACKWARD : RELEASE));
  }
}

void brakeAll() {                 // frânare bruscă (margine / perete)
  for (uint8_t i = 0; i < 4; i++) { M[i]->setSpeed(0); M[i]->run(BRAKE); }
  curMove = 254; curSpeed = 0;     // forțează următorul drive()
}

// Viteză cu pornire și oprire lină (se schimbă din 20 în 20 ms)
uint8_t rampSpeed(uint8_t target, unsigned long t, unsigned long dur) {
  t = t / 20 * 20;
  unsigned long r = RAMP_MS;
  if (dur / 2 < r) r = dur / 2;
  if (r == 0) return target;
  unsigned long edge = t < dur ? t : 0;
  if (dur - t < edge) edge = dur - t;
  if (t >= dur) edge = 0;
  if (edge >= r) return target;
  uint16_t s = RAMP_MIN_SPEED + (uint32_t)(target - RAMP_MIN_SPEED) * edge / r;
  return target <= RAMP_MIN_SPEED ? target : (uint8_t)s;
}

// ======================= POZE (servo + ochi) ================================

enum { H_DOWN = 0, H_MID = 1, H_UP = 2 };
enum { P_DOWN = 0, P_MID = 1, P_UP = 2, P_L_UP = 3, P_R_UP = 4 };
enum { J_CLOSED = 0, J_OPEN = 1 };

uint8_t lastAng[4] = {255, 255, 255, 255};

#if SERVO_360
// Servo de 360°: nu ține o poziție. La fiecare schimbare de poză „flutură":
// merge FLAP_MS într-un sens, FLAP_MS înapoi, apoi semnalul se oprește (stă).
bool servo360Ready = false;
uint8_t flapPhase[4] = {0, 0, 0, 0};   // 0 = stă, 1 = dus, 2 = întors
int8_t flapDir[4] = {0, 0, 0, 0};
unsigned long flapStart[4] = {0, 0, 0, 0};

void servoOff(uint8_t i) { AFMS.setPWM(i, 0); }   // fără impulsuri = stă pe loc

void startFlap(uint8_t i, int8_t dir) {
  flapPhase[i] = 1; flapDir[i] = dir; flapStart[i] = millis();
  SV[i]->writeServo((uint8_t)(90 + dir * (int)FLAP_SPEED));
}

void updateFlaps(unsigned long now) {
  for (uint8_t i = 0; i < 4; i++) {
    if (flapPhase[i] == 0) continue;
    unsigned long t = now - flapStart[i];
    if (flapPhase[i] == 1 && t >= FLAP_MS) {
      flapPhase[i] = 2;
      SV[i]->writeServo((uint8_t)(90 - flapDir[i] * (int)FLAP_SPEED));
    } else if (flapPhase[i] == 2 && t >= 2UL * FLAP_MS) {
      flapPhase[i] = 0;
      servoOff(i);
    }
  }
}
#endif

void servoTo(uint8_t idx, uint8_t ang) {
  if (lastAng[idx] == ang) return;
#if SERVO_360
  int8_t dir = (lastAng[idx] == 255 || ang > lastAng[idx]) ? 1 : -1;
  lastAng[idx] = ang;
  if (servo360Ready) startFlap(idx, dir);   // la pornire doar ținem minte poza
#else
  lastAng[idx] = ang;
  SV[idx]->writeServo(ang);
#endif
}

void setHead(uint8_t h) { servoTo(0, HEAD_ANG[h]); }
void setJaw(uint8_t j)  { servoTo(3, JAW_ANG[j]); }

void setPaws(uint8_t p) {
  uint8_t l = P_MID, r = P_MID;
  switch (p) {
    case P_DOWN: l = P_DOWN; r = P_DOWN; break;
    case P_MID:  l = P_MID;  r = P_MID;  break;
    case P_UP:   l = P_UP;   r = P_UP;   break;
    case P_L_UP: l = P_UP;   r = P_DOWN; break;
    case P_R_UP: l = P_DOWN; r = P_UP;   break;
  }
#if SERVO_360
  (void)l; (void)r;              // brațele de 360° se mișcă doar din manetă (L3 ținut)
#else
  servoTo(1, PAWL_ANG[l]);
  servoTo(2, PAWR_ANG[r]);
#endif
}

#if SERVO_360
// O comandă nouă intră în vigoare la începutul impulsului următor (la 20 ms), deci dacă trec
// exact n × 20 ms între pornire și oprire, servo-ul primește exact n impulsuri.
int8_t bratSens(uint8_t i) {            // ce comandă înseamnă „în față” (brațele sunt montate în oglindă)
  int8_t d = (i == 1) ? -1 : 1;
  if ((i == 1 && BRAT_INVERS_L) || (i == 2 && BRAT_INVERS_R)) d = -d;
  return d;
}
// sens = +1: stângul în față și dreptul în spate;  -1: amândouă înapoi la loc.
void bratMuta(int8_t sens) {
  if (!servo360Ready) return;
  SV[1]->writeServo((uint8_t)(90 + sens * bratSens(1) * (int)BRAT_VITEZA));
  unsigned long t1 = micros();
  SV[2]->writeServo((uint8_t)(90 - sens * bratSens(2) * (int)BRAT_VITEZA));
  unsigned long t2 = micros();
  unsigned long dur = (unsigned long)BRAT_PULS * 20000UL - 200UL;   // 200 µs = cât durează oprirea pe I2C
  while (micros() - t1 < dur) {}
  servoOff(1);
  while (micros() - t2 < dur) {}
  servoOff(2);
}
// Legănatul: cât e L3 ținut, „dus” / „întors” la fiecare BRAT_PAUZA_MS; la eliberare, înapoi la loc.
bool l3Tinut = false;
void bratUpdate(unsigned long now) {
  static bool dus = false;               // true = bețele sunt acum „duse” (nu la locul lor)
  static unsigned long ult = 0;
  if (dus && (!l3Tinut || now - ult >= BRAT_PAUZA_MS)) { bratMuta(-1); dus = false; ult = now; }
  else if (!dus && l3Tinut && now - ult >= BRAT_PAUZA_MS) { bratMuta(1); dus = true; ult = now; }
}
#endif

uint8_t eyesNow = 0, eyesBase = 0;

void setEyes(uint8_t b) {             // 0..255
  if (b == eyesNow) return;
  eyesNow = b;
  uint16_t v = (b == 255) ? 4096 : (uint16_t)(((uint32_t)b * b) >> 4); // gamma
  AFMS.setPWM(CH_EYE_L, v);
  AFMS.setPWM(CH_EYE_R, v);
}

// ======================= DFPLAYER (fără bibliotecă) =========================

unsigned long micMuteUntil = 0;

void dfCmd(uint8_t cmd, uint16_t param) {
#if USE_DFPLAYER && !SERIAL_DEBUG
  uint8_t b[10] = {0x7E, 0xFF, 0x06, cmd, 0x00, (uint8_t)(param >> 8), (uint8_t)param, 0, 0, 0xEF};
  uint16_t sum = 0;
  for (uint8_t i = 1; i < 7; i++) sum += b[i];
  sum = (uint16_t)(0 - sum);
  b[7] = sum >> 8; b[8] = sum & 0xFF;
  Serial.write(b, 10);
#else
  (void)cmd; (void)param;
#endif
}

#if USE_TON
// ---- Sunete făcute de Arduino: „voce de robot-urs" pe difuzor ----
// Fiecare sunet = câteva bucăți: frecvența trece de la f0 la f1 în „ms";
// chop = sunetul se taie și pornește la atâtea ms („rrr", ca un mârâit).
// (structura Seg e în tipuri.h)
const Seg SND_GROWL[] PROGMEM = {{150, 115, 350, 22}, {115, 90, 450, 26}};
const Seg SND_DEATH[] PROGMEM = {{140, 60, 1600, 30}};
const Seg SND_SALUT[] PROGMEM = {{150, 150, 180, 40}, {0, 0, 80, 0}, {170, 200, 280, 40}};
const Seg SND_WARN[]  PROGMEM = {{210, 250, 140, 14}, {0, 0, 60, 0}, {230, 270, 180, 14}};
const Seg SND_SNORE[] PROGMEM = {{75, 100, 900, 35}, {0, 0, 300, 0}, {100, 65, 1000, 40}};

const Seg *sndPtr = 0;
uint8_t sndLen = 0, sndIdx = 0;
unsigned long sndSegStart = 0, lastSndUpd = 0;
bool sndOn = false;

void startSound(const Seg *p, uint8_t len) {
  sndPtr = p; sndLen = len; sndIdx = 0;
  sndSegStart = millis(); sndOn = true; lastSndUpd = 0;
  unsigned long total = 0;
  for (uint8_t i = 0; i < len; i++) total += pgm_read_word(&p[i].ms);
  micMuteUntil = millis() + total + 150;       // nu ne auzim singuri
}

void updateSound(unsigned long now) {
  if (!sndOn) return;
  Seg sg;
  memcpy_P(&sg, &sndPtr[sndIdx], sizeof(Seg));
  unsigned long t = now - sndSegStart;
  if (t >= sg.ms) {
    sndIdx++;
    if (sndIdx >= sndLen) { noTone(TON_PIN); sndOn = false; return; }
    sndSegStart = now; t = 0;
    memcpy_P(&sg, &sndPtr[sndIdx], sizeof(Seg));
  }
  if (now - lastSndUpd < (sg.chop ? 3UL : 10UL)) return;   // tonul se schimbă des
  lastSndUpd = now;
  if (sg.f0 == 0) { noTone(TON_PIN); return; }
  if (sg.chop && ((t / sg.chop) & 1)) { noTone(TON_PIN); return; }
  long f = (long)sg.f0 + ((long)sg.f1 - (long)sg.f0) * (long)t / (long)sg.ms;
  if (sg.chop) f = f * random(65, 136) / 100;   // „răgușeală": frecvența sare ±35 %
  if (f < 31) f = 31;
  tone(TON_PIN, (unsigned int)f);
}
#endif

#if USE_ISD
bool isdOn = false;
unsigned long isdUntil = 0;
void updateSound(unsigned long now) {
  if (isdOn && (long)(now - isdUntil) >= 0) { digitalWrite(TON_PIN, LOW); isdOn = false; }
}
#endif

void playTrack(uint8_t n) {
  if (n == 0) return;
#if USE_ISD
  uint16_t ms = 0;
  switch (n) {
    case TR_GROWL: ms = ISD_MS_MORMAIT; break;
    case TR_DEATH: ms = ISD_MS_MOARTE;  break;
    case TR_SALUT: ms = ISD_MS_SALUT;   break;
    case TR_WARN:  ms = ISD_MS_AVERT;   break;
    default: return;                            // sforăit, povești: nu
  }
  if (!isdOn) digitalWrite(TON_PIN, HIGH);      // PLAYL ținut sus = cântă
  isdOn = true;
  isdUntil = millis() + ms;
  micMuteUntil = isdUntil + 200;
#elif USE_TON
  switch (n) {
    case TR_GROWL: startSound(SND_GROWL, sizeof(SND_GROWL) / sizeof(Seg)); break;
    case TR_DEATH: startSound(SND_DEATH, sizeof(SND_DEATH) / sizeof(Seg)); break;
    case TR_SALUT: startSound(SND_SALUT, sizeof(SND_SALUT) / sizeof(Seg)); break;
    case TR_WARN:  startSound(SND_WARN,  sizeof(SND_WARN)  / sizeof(Seg)); break;
    case TR_SNORE: startSound(SND_SNORE, sizeof(SND_SNORE) / sizeof(Seg)); break;
    default: break;                             // poveștile: de pe telefon
  }
#else
  dfCmd(0x06, DF_VOLUME);   // volum
  delay(25);
  dfCmd(0x12, n);           // redă /mp3/000n.mp3
  micMuteUntil = millis() + 600;  // nu ne auzim singuri
#endif
}

void stopAudio() {
#if USE_ISD
  isdOn = false; digitalWrite(TON_PIN, LOW);
#elif USE_TON
  sndOn = false; noTone(TON_PIN);
#else
  dfCmd(0x16, 0);
#endif
}

bool audioBusy() {
#if USE_ISD
  return isdOn;
#elif USE_TON
  return sndOn;
#elif USE_DFPLAYER
  return digitalRead(DF_BUSY_PIN) == LOW;      // LOW = cântă
#else
  return false;
#endif
}

// ======================= SENZORI DE SIGURANȚĂ ===============================

const uint8_t MARGINE_PINS[4] = {PIN_MARGINE_FS, PIN_MARGINE_FD, PIN_MARGINE_SS, PIN_MARGINE_SD};
enum { C_FS = 0, C_FD = 1, C_SS = 2, C_SD = 3 };
bool edgeNow[4] = {false, false, false, false};   // true = colțul nu mai vede masa
unsigned long edgeSince[4] = {0, 0, 0, 0};

uint16_t distFata = 999, distSpate = 999;          // cm, 999 = nimic
bool frontBlocked = false;                          // obiect în fața pieptului
bool usFataPornit = true;                           // L3 pe manetă oprește / pornește senzorul din piept
uint16_t usBufF[3] = {999, 999, 999}, usBufS[3] = {999, 999, 999};
uint8_t usIdx = 0;
unsigned long lastUs = 0;
bool usTurnSpate = false;

const uint8_t JOS_TRIG[3] = {JOS_FS_TRIG, JOS_FD_TRIG, JOS_S_TRIG};
const uint8_t JOS_ECHO[3] = {JOS_FS_ECHO, JOS_FD_ECHO, JOS_S_ECHO};
uint16_t josCm[3] = {0, 0, 0};       // ultima distanță în jos (0 = fără ecou)
uint8_t josFar[3] = {2, 2, 2};       // de câte ori la rând n-a văzut masa
uint8_t josIdx = 0;
unsigned long lastJos = 0;

// Ultrasonic cu fața în jos: 0 = fără ecou în 3 ms (nimic sub el = margine)
uint16_t readJos(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long d = pulseIn(echo, HIGH, 3000UL);
  return d == 0 ? 0 : (uint16_t)(d / 58);
}

void readEdges(unsigned long now) {
#if USE_MARGINI && TIP_MARGINE == 2
  if (now - lastJos < 5) return;      // câte un senzor la 5 ms, pe rând
  lastJos = now;
  uint8_t k = josIdx;
  josIdx = (josIdx + 1) % 3;
  uint16_t d = readJos(JOS_TRIG[k], JOS_ECHO[k]);
  josCm[k] = d;
  if (d == 0 || d > MASA_MAX_CM) { if (josFar[k] < 2) josFar[k]++; }
  else josFar[k] = 0;
  bool e = josFar[k] >= 2;            // 2 citiri la rând = sigur
  if (k == 0) edgeNow[C_FS] = e;
  else if (k == 1) edgeNow[C_FD] = e;
  else { edgeNow[C_SS] = e; edgeNow[C_SD] = e; }
#elif USE_MARGINI
  for (uint8_t c = 0; c < 4; c++) {
    bool e = digitalRead(MARGINE_PINS[c]) == (MARGINE_E_HIGH ? HIGH : LOW);
    if (!e) { edgeNow[c] = false; edgeSince[c] = 0; continue; }
    if (edgeSince[c] == 0) edgeSince[c] = now;
    if (now - edgeSince[c] >= 4) edgeNow[c] = true;   // 4 ms la rând = sigur
  }
#else
  (void)now;
#endif
}

uint16_t readUs(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);  delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  unsigned long d = pulseIn(echo, HIGH, 7000UL);   // max ~1,2 m
  if (d == 0) return 999;
  return d / 58;
}

uint16_t med3(const uint16_t *b) {
  uint16_t a = b[0], c = b[1], d = b[2];
  if (a > c) { uint16_t t = a; a = c; c = t; }
  if (c > d) { c = d; }
  return a > c ? a : c;
}

// ---- Senzorul din piept (HC-SR04) ----
// Măsurăm „de mână”, fără pulseIn: unele HC-SR04 pornesc ECHO abia la câteva ms după TRIG,
// iar unele clone rămân „agățate” cu ECHO sus când nu primesc ecou.
enum { US_OK = 0, US_DEPARTE, US_OCUPAT, US_MUT, US_ZGOMOT };
uint8_t usUltimaStare = US_MUT;    // ce a ieșit la ultima încercare
uint16_t usUltimCm = 999;          // ultima distanță măsurată (999 = nimic până la US_FATA_MAX_CM)
unsigned long usUltimSemn = 0;     // când a mers ultima măsurare (OK sau DEPARTE)
uint8_t usOcupat = 0;              // de câte ori la rând ECHO era încă sus

uint8_t masoaraFata(uint16_t &cm) {
  cm = 999;
  if (digitalRead(US_FATA_ECHO) == HIGH) {         // încă ocupat cu măsurarea trecută
    if (++usOcupat >= 6) {                          // ~0,4 s agățat: îl „dezagățăm”
      usOcupat = 0;
      pinMode(US_FATA_ECHO, OUTPUT); digitalWrite(US_FATA_ECHO, LOW);
      delayMicroseconds(10);
      pinMode(US_FATA_ECHO, INPUT);
    }
    return US_OCUPAT;
  }
  usOcupat = 0;
  digitalWrite(US_FATA_TRIG, LOW);  delayMicroseconds(4);
  digitalWrite(US_FATA_TRIG, HIGH); delayMicroseconds(12);
  digitalWrite(US_FATA_TRIG, LOW);
  unsigned long t0 = micros();
  while (digitalRead(US_FATA_ECHO) == LOW) {       // ecoul pornește după 0,2..3 ms, după model
    if (micros() - t0 > 8000UL) return US_MUT;     // nu pornește deloc: TRIG / VCC / GND
  }
  unsigned long t1 = micros();
  if (t1 - t0 < 40) return US_ZGOMOT;              // prea devreme: niciun HC-SR04 nu răspunde așa (fir slăbit)
  const unsigned long maxUs = (unsigned long)US_FATA_MAX_CM * 58UL;
  while (digitalRead(US_FATA_ECHO) == HIGH) {
    if (micros() - t1 > maxUs) return US_DEPARTE;  // nimic până la US_FATA_MAX_CM = drum liber
  }
  unsigned long w = micros() - t1;
  if (w < 60) return US_ZGOMOT;                    // puls prea scurt = zgomot, nu ecou
  cm = (uint16_t)(w / 58);
  if (cm < 2) cm = 2;                              // lipit de senzor = foarte aproape
  return US_OK;
}

// Cât merg motoarele, senzorul e bruiat: vede ceva la câțiva cm. Bruiajul însă doar
// SCURTEAZĂ citirile (ecou fals devreme), nu le lungește. Așa că, din mers:
//  - „liber” (nimic sub 20 cm) se crede pe loc;
//  - „aproape” e doar suspect: peste 25 ms se măsoară din nou cu roțile oprite o clipă
//    (~8 ms, nu se simte). Dacă atunci e liber, a fost bruiaj și ursul merge mai departe lin;
//  - dacă și atunci pare aproape, ursul se oprește o clipă (~40 ms) și se uită bine:
//    obstacolul se confirmă doar cu roțile oprite de tot.
// Cu ursul pe loc, senzorul e crezut direct. Citirile sub 5 cm = vibrații, nu obstacol.
const uint8_t  LINISTE_MS      = 30;   // după oprirea roților, atâta așteaptă până crede senzorul
const uint8_t  MIN_REAL_CM     = 5;    // sub atât = vibrații, nu obstacol
const uint16_t ASEZAT_MS       = 700;  // după oprire, atâta timp ursul se mai leagănă (vede podeaua)
const uint16_t PRIVIRE_LA_MS   = 500;  // dacă din mers n-a aflat nimic sigur atâta timp, se uită oprit
const uint16_t PRIVIRE_MAX_MS  = 200;  // cât stă cel mult ca să se uite
const uint16_t PAS_MIN_MS      = 250;  // între două opriri ca să se uite: cel puțin atât (100 dacă vede ceva la 20..40 cm)

extern unsigned long rumbleUntil;      // vibrația manetei (definită mai jos): și ea bruiază senzorul
unsigned long lastMotorOn = 0;         // ultima dată când roțile primeau curent
unsigned long lastManetaVibra = 0;     // ultima dată când vibra maneta
unsigned long ultimaPrivire = 0;       // ultima dată când a știut sigur că e liber în față
unsigned long ultimaOprire = 0;        // ultima dată când s-a oprit și s-a uitat (liber)
uint16_t ultimaOprireCm = 999;         // ce a văzut atunci
bool usVerifica = false;               // următoarea măsurare din mers: cu roțile oprite o clipă
bool cerePrivire = false;              // pare ceva aproape: ursul se oprește să se uite bine
bool privesteAcum = false;             // ursul s-a oprit din mers ca să se uite
unsigned long privireStart = 0;
bool usOrb = false;                    // ultima citire = vibrații
uint16_t usZgomot = 0;                 // câte citiri false (bruiaj) au fost ignorate

bool rotiMerg() { return curSpeed > 0 && curMove >= M_FWD && curMove <= M_ROT_R; }

// Măsoară cu difuzorul tăcut o clipă (și el bruiază când mârâie).
uint8_t masoaraTacut(uint16_t &cm) {
#if USE_TON
  bool sunet = sndOn;
  if (sunet) { noTone(TON_PIN); delayMicroseconds(2000); }
  uint8_t st = masoaraFata(cm);
  if (sunet) lastSndUpd = 0;           // sunetul continuă imediat
  return st;
#else
  return masoaraFata(cm);
#endif
}

// Din mers: roțile primesc o clipă zero curent, măsurăm, apoi pornesc exact cum erau.
uint8_t masoaraCuPauza(uint16_t &cm) {
  uint8_t mv = curMove, sp = curSpeed;
  for (uint8_t i = 0; i < 4; i++) M[i]->run(RELEASE);
  delayMicroseconds(3000);
  uint8_t st = masoaraTacut(cm);
  curMove = 254; drive(mv, sp);
  return st;
}

void updateUltrasonic(unsigned long now) {
  if (rotiMerg()) lastMotorOn = now;
  if ((long)(now - rumbleUntil) < 0) lastManetaVibra = now;
#if USE_US_SPATE
  if (now - lastUs < 70) return;
  lastUs = now;
  usTurnSpate = !usTurnSpate;
  if (usTurnSpate) {
    usBufS[usIdx % 3] = readUs(US_SPATE_TRIG, US_SPATE_ECHO);
    distSpate = med3(usBufS);
    return;
  }
#endif
#if USE_US_FATA
  if (!usFataPornit) { frontBlocked = false; distFata = 999; cerePrivire = false; return; }
  if (now - lastManetaVibra < LINISTE_MS) return;      // maneta vibrează: receiverul bruiază senzorul
  bool linistit = now - lastMotorOn >= LINISTE_MS;     // roțile oprite de tot
  if (privesteAcum && !linistit) return;               // s-a oprit să se uite: așteaptă liniștea
  if (now - lastUs < (privesteAcum ? 12 : (usVerifica ? 25 : (linistit ? 70 : 40)))) return;
  lastUs = now;
  uint16_t cm;
  bool pauza = !linistit && usVerifica && rotiMerg();
  uint8_t st = pauza ? masoaraCuPauza(cm) : masoaraTacut(cm);
  usUltimaStare = st;
  if (st == US_OCUPAT || st == US_MUT) {
    // dacă senzorul tace 1,5 s cu roțile oprite, nu-l lăsăm să țină ursul blocat
    if (linistit && now - usUltimSemn > 1500) { frontBlocked = false; distFata = 999; usUltimCm = 999; }
    return;
  }
  usUltimSemn = now;
  bool orb = (st == US_ZGOMOT) || (st == US_OK && cm < MIN_REAL_CM);
  bool liber = (st == US_DEPARTE) || (st == US_OK && cm >= OBSTACOL_CM);
  static uint8_t nAproape = 0, nDeparte = 0;
  static uint16_t suspectCm = 999;            // ce părea aproape din mers (în pauzele scurte)
  static unsigned long suspectT = 0;
  static uint8_t nSuspect = 0, nIgnor = 0;

  if (!linistit) {
    // ---- din mers ----
    if (liber) {                                       // „liber” se crede: bruiajul nu lungește citirile
      if (pauza) usZgomot++;                           // citirea suspectă de dinainte a fost bruiaj
      usVerifica = false; usOrb = false; nSuspect = 0;
      ultimaPrivire = now;
      usUltimCm = cm;
      if (cm > OBSTACOL_CM + 5) { nAproape = 0; if (nDeparte < 3) nDeparte++; }
      if (nDeparte >= 3) frontBlocked = false;
      return;
    }
    if (!pauza) { usVerifica = true; return; }        // suspect: verificăm cu roțile oprite o clipă
    if (orb) { usZgomot++; usVerifica = false; return; }   // sub 5 cm: vibrații
    // și cu roțile oprite o clipă pare aproape: mai verificăm (la 25 ms). 3 la rând care se potrivesc
    // = obstacol adevărat (bruiajul sare aiurea): ursul se oprește. Așa nu se oprește degeaba să se uite.
    uint16_t d = (suspectCm < 999 && now - suspectT < 400) ? (cm > suspectCm ? cm - suspectCm : suspectCm - cm) : 999;
    nSuspect = d <= 6 ? nSuspect + 1 : 1;
    suspectCm = cm; suspectT = now;
    usUltimCm = cm;
    if (nSuspect >= 3) { frontBlocked = true; nDeparte = 0; usVerifica = false; }
    else usVerifica = true;
    return;
  }

  // ---- roțile oprite de tot ----
  usVerifica = false;
  if (orb) { usOrb = true; usZgomot++; return; }
  if (st == US_OK && cm < OBSTACOL_CM && now - lastMotorOn < ASEZAT_MS) {
    // Abia s-a oprit: ursul se mai leagănă (senzorul vede podeaua) și mai vibrează.
    // „Aproape” contează doar dacă e același lucru văzut din mers, în pauzele scurte.
    bool acelasi = suspectCm < 999 && now - suspectT < 1000 &&
                   (cm > suspectCm ? cm - suspectCm : suspectCm - cm) <= 6;
    if (!acelasi) {
      usOrb = true; usZgomot++;
      if (privesteAcum && ++nIgnor >= 2) {     // s-a uitat și n-a văzut nimic adevărat: merge mai departe
        nIgnor = 0; cerePrivire = false;
        ultimaPrivire = now; ultimaOprire = now; ultimaOprireCm = 0;
      }
      return;
    }
    suspectCm = cm; suspectT = now;
  }
  nIgnor = 0;
  usOrb = false;
  static uint16_t urmCm = 999;                // obiectul văzut la citirea trecută
  static unsigned long urmT = 0;
  static unsigned long ultimAproape = 0;
  bool aproape = false, departe = false;
  if (st == US_OK) {
    bool recent = urmCm < 999 && now - urmT < 400;
    uint16_t dif = recent ? (cm > urmCm ? cm - urmCm : urmCm - cm) : 999;
    if (cm < OBSTACOL_CM && dif <= 6) aproape = true;    // 2 citiri la rând care se potrivesc
    else if (cm > OBSTACOL_CM + 5) departe = true;
    urmCm = cm; urmT = now;
  } else {
    departe = true; urmCm = 999;
  }
  usUltimCm = cm;
  usIdx++;
  usBufF[usIdx % 3] = cm;
  distFata = med3(usBufF);
  if (aproape)      { nDeparte = 0; if (nAproape < 2) nAproape++; ultimAproape = now; }
  else if (departe) { nAproape = 0; if (nDeparte < 3) nDeparte++; }
  if (nAproape >= 2) frontBlocked = true;     // 3 citiri curate, sub OBSTACOL_CM, același obiect
  if (nDeparte >= 3) frontBlocked = false;    // 3 citiri libere la rând (doar așa se deblochează)
  (void)ultimAproape;
  if (frontBlocked) cerePrivire = false;
  if (!frontBlocked && liber) {               // drum liber în față
    ultimaPrivire = now;
    ultimaOprire = now; ultimaOprireCm = cm;
    cerePrivire = false;
  }
#endif
}

// Pe USB (Serial Monitor 115200 sau pagina urechea_digitala.html): ce vede senzorul din piept.
#define RAPORT_PIEPT (USE_US_FATA && !USE_DFPLAYER && !DEBUG_MIC && (USE_LAPTOP || SERIAL_DEBUG))
#if RAPORT_PIEPT
void raportPiept(unsigned long now) {
  static unsigned long t = 0;
  if (now - t < 300) return;
  t = now;
  Serial.print(F("piept: "));
  if (!usFataPornit) { Serial.println(F("OPRIT din maneta (L3) - ursul nu se mai fereste")); return; }
  if (now - usUltimSemn > 1500 && now - lastMotorOn > 1500) {
    if (usUltimaStare == US_MUT)         Serial.println(F("NU RASPUNDE - ECHO nu porneste (TRIG in 9? VCC? GND?)"));
    else if (usUltimaStare == US_ZGOMOT) Serial.println(F("NU RASPUNDE - ECHO da zgomot (fir ECHO slabit, gaura 8?)"));
    else                                 Serial.println(F("NU RASPUNDE - ECHO sta mereu sus (ECHO in 8?)"));
    return;
  }
  if (privesteAcum)              Serial.print(F("se uita - "));
  else if (now - lastMotorOn < 300) Serial.print(F("din mers - "));
  else if (usOrb)               Serial.print(F("vibratii, asteapta - "));
  if (usUltimCm >= 999) { Serial.print(F("nimic pana la ")); Serial.print(US_FATA_MAX_CM); }
  else Serial.print(usUltimCm);
  Serial.print(frontBlocked ? F(" cm - BLOCAT inainte") : F(" cm - liber"));
  if (usZgomot) { Serial.print(F(" (vibratii ignorate: ")); Serial.print(usZgomot); Serial.print(')'); }
  Serial.println();
}
#endif

// Are voie robotul să facă mișcarea asta acum?
bool moveAllowed(uint8_t m) {
  bool fs = edgeNow[C_FS], fd = edgeNow[C_FD], ss = edgeNow[C_SS], sd = edgeNow[C_SD];
  switch (m) {
    case M_FWD:      return !fs && !fd && !frontBlocked;   // obiect în față: doar înainte e interzis
    case M_BACK:     return !ss && !sd && distSpate >= OBSTACOL_CM;
    case M_STRAFE_L: return !fs && !ss;
    case M_STRAFE_R: return !fd && !sd;
    case M_ROT_L:
    case M_ROT_R:    return !fs && !fd && !ss && !sd;   // colțurile se rotesc
  }
  return true;
}

// ======================= TURUL CALIBRAT (R3) ================================

const int EE_ADDR = 0;
const uint8_t EE_MAGIC = 0xB7;
uint16_t spinMs = SPIN_MS_IMPLICIT;

void loadSpin() {
  uint16_t v = 0;
  if (EEPROM.read(EE_ADDR) == EE_MAGIC) {
    EEPROM.get(EE_ADDR + 1, v);
    if (v >= 400 && v <= 20000) spinMs = v;
  }
}

const int EE_SENS = 8;          // sensibilitatea microfonului (R2 / L2)
const uint8_t EE_SENS_MAGIC = 0x5E;

void saveSens() {
  EEPROM.update(EE_SENS, EE_SENS_MAGIC);
  EEPROM.update(EE_SENS + 1, micSens);
}

void loadSens() {
  if (EEPROM.read(EE_SENS) != EE_SENS_MAGIC) return;
  uint8_t v = EEPROM.read(EE_SENS + 1);
  if (v >= 1 && v <= 9) micSens = v;
}

void saveSpin(uint16_t v) {
  spinMs = v;
  EEPROM.update(EE_ADDR, EE_MAGIC);
  EEPROM.put(EE_ADDR + 1, v);
}

unsigned long spinTotalMs() { return (unsigned long)spinMs + RAMP_MS; }

// ======================= SECVENȚE ==========================================

// „Învierea": pornește IMEDIAT, un singur tur complet, lent, pe loc.
const Step SEQ_WAKE[] PROGMEM = {
  {   0, M_ROT_L, SPIN_SPEED, H_UP,  P_UP,  J_OPEN,   255, TR_GROWL },  // 0 = turul calibrat
  { 400, M_STOP,  0,          H_MID, P_MID, J_CLOSED, 200, 0 },
};

// „Moartea ursului": se clatină încet pe loc, lasă capul, se stinge.
const Step SEQ_DEATH[] PROGMEM = {
  { 600, M_ROT_L, SLOW_SPEED, H_MID,  P_MID,  J_CLOSED, 170, TR_DEATH },
  { 600, M_ROT_R, SLOW_SPEED, H_DOWN, P_MID,  J_CLOSED, 120, 0 },
  { 500, M_STOP,  0,          H_DOWN, P_L_UP, J_OPEN,    60, 0 },
  {1200, M_STOP,  0,          H_DOWN, P_DOWN, J_CLOSED,   0, 0 },
};

// „Salutul ursului": o plecăciune în fața publicului.
// (întâi un pas înapoi, apoi revine: nu se apropie de vizitator)
const Step SEQ_BOW[] PROGMEM = {
  { 400, M_BACK, SLOW_SPEED, H_DOWN, P_DOWN, J_CLOSED, 200, 0 },
  { 400, M_FWD,  SLOW_SPEED, H_MID,  P_MID,  J_CLOSED, 200, 0 },
  { 700, M_STOP, 0,          H_UP,   P_UP,   J_OPEN,   255, TR_SALUT },
  { 400, M_STOP, 0,          H_MID,  P_MID,  J_CLOSED, 200, 0 },
};

const Step *seqPtr = 0;
uint8_t seqLen = 0, seqIdx = 0;
unsigned long seqStepStart = 0, seqStepDur = 0;
uint8_t seqMove = M_STOP, seqSpeed = 0;

void applySeqStep() {
  Step st;
  memcpy_P(&st, &seqPtr[seqIdx], sizeof(Step));
  seqStepStart = millis();
  seqStepDur = st.ms ? st.ms : spinTotalMs();
  seqMove = st.move; seqSpeed = st.spd;
  setHead(st.head); setPaws(st.paws); setJaw(st.jaw); setEyes(st.eyes);
  if (st.sound) playTrack(st.sound);
}

void startSeq(const Step *s, uint8_t len) {
  seqPtr = s; seqLen = len; seqIdx = 0;
  applySeqStep();
}

bool updateSeq() {
  if (millis() - seqStepStart < seqStepDur) return false;
  seqIdx++;
  if (seqIdx >= seqLen) { seqMove = M_STOP; return true; }
  applySeqStep();
  return false;
}

uint8_t seqSpeedNow(unsigned long now) {
  if (seqMove == M_STOP) return 0;
  return rampSpeed(seqSpeed, now - seqStepStart, seqStepDur);
}

// ======================= DANSUL PE BĂTĂI ===================================

const BeatStep FIGURES[4][4] PROGMEM = {
  {{H_MID, P_L_UP}, {H_MID, P_R_UP}, {H_UP, P_L_UP}, {H_UP, P_R_UP}},  // legănat
  {{H_DOWN, P_DOWN}, {H_UP, P_UP}, {H_DOWN, P_DOWN}, {H_UP, P_UP}},    // tropăit
  {{H_UP, P_UP}, {H_MID, P_MID}, {H_UP, P_UP}, {H_MID, P_MID}},        // labele sus
  {{H_UP, P_UP}, {H_DOWN, P_DOWN}, {H_UP, P_UP}, {H_MID, P_MID}},      // ridicare
};
const uint8_t ORDER[] = {0, 1, 0, 2, 1, 3};
const uint8_t ORDER_LEN = sizeof(ORDER);

uint8_t orderIdx = 0, figStep = 0;
bool shimmyActive = false, shimmyFlip = false;
uint8_t shimmyA = M_STRAFE_L, shimmyB = M_STRAFE_R;
unsigned long shimmyStart = 0, shimmyHalf = 90;
uint8_t beatsSinceWake = 0;

// ======================= DETECȚIA BĂTĂILOR =================================

unsigned long lastBeat = 0;
unsigned long beatMs = 600;
unsigned long ibi[4] = {600, 600, 600, 600};
uint8_t ibiIdx = 0;
unsigned long rollTs[ROLL_BEATS];
uint8_t rollIdx = 0;
bool micEnabled = true;
unsigned long rumbleUntil = 0;

long dcAcc = 512L << 6;
uint16_t env = 0;
long slowAcc = 0;
long noiseAcc = 20L << 10;
uint16_t micThr = 0;
unsigned long lastSampleUs = 0;

uint16_t medianIbi() {
  unsigned long a[4];
  for (uint8_t i = 0; i < 4; i++) a[i] = ibi[i];
  for (uint8_t i = 0; i < 3; i++)
    for (uint8_t j = i + 1; j < 4; j++)
      if (a[j] < a[i]) { unsigned long t = a[i]; a[i] = a[j]; a[j] = t; }
  return (a[1] + a[2]) / 2;
}

bool rollDetected(unsigned long now) {
  unsigned long oldest = rollTs[rollIdx];
  return oldest != 0 && (now - oldest) <= ROLL_WINDOW_MS;
}

// ======================= STĂRI =============================================

enum State : uint8_t { ST_SLEEP, ST_WAKING, ST_DANCE, ST_DYING, ST_BOW, ST_CALIB };
State state = ST_SLEEP;

bool ps2ok = false;
bool hibernating = true;            // până la prima înviere: hibernează
uint8_t manualMove = M_STOP;
uint8_t storyIdx = TR_STORY_FIRST;
unsigned long twitchUntil = 0;
bool calibHeld = false;             // butonul de calibrare a turului (R2) ținut apăsat
unsigned long calibStart = 0, calibRelease = 0;
unsigned long lastSnore = 0, lastWarn = 0, lastSalut = 0;
bool vizitatorAproape = false, preaAproape = false;

// retragere de la margine / perete
enum { ESC_NONE, ESC_BRAKE, ESC_MOVE };
uint8_t escPhase = ESC_NONE, escMove = M_STOP;
unsigned long escUntil = 0;
uint8_t lockMove = M_STOP;          // mișcarea care a dus spre pericol...
unsigned long lockUntil = 0;        // ...e blocată încă 1,5 s

void warn(unsigned long now) {     // mârâit + vibrație scurtă, cel mult o dată la 3 s
  if (now - lastWarn < 3000) return;  // (vibrația continuă a manetei bruia senzorul și îl ținea blocat)
  lastWarn = now;
  rumbleUntil = now + 300;
  playTrack(TR_WARN);
}

void startEscape(uint8_t move, unsigned long now, bool brakeFirst) {
  if (brakeFirst) {
    brakeAll(); escPhase = ESC_BRAKE; escUntil = now + 80;
    lockMove = OPPOSITE[move]; lockUntil = now + 1500;
  }
  else            { escPhase = ESC_MOVE;  escUntil = now + 300; }
  escMove = move;
  warn(now);
}

void enterSleep() {
  state = ST_SLEEP;
  setHead(H_DOWN); setPaws(P_DOWN); setJaw(J_CLOSED);
  eyesBase = 0; setEyes(0);
}

void startWake() {
  state = ST_WAKING;
  hibernating = false;
  stopAudio();
  for (uint8_t i = 0; i < ROLL_BEATS; i++) rollTs[i] = 0;
  startSeq(SEQ_WAKE, sizeof(SEQ_WAKE) / sizeof(Step));
}

void startDeath() {
  state = ST_DYING;
  shimmyActive = false;
  startSeq(SEQ_DEATH, sizeof(SEQ_DEATH) / sizeof(Step));
}

void startBow(unsigned long now) {
  state = ST_BOW;
  shimmyActive = false;
  lastSalut = now;
  startSeq(SEQ_BOW, sizeof(SEQ_BOW) / sizeof(Step));
}

void startCalib(unsigned long now) {
  state = ST_CALIB;
  calibStart = now; calibRelease = 0;
  setHead(H_UP); setPaws(P_UP); setEyes(255);
}

// Se apelează la fiecare bătaie (din microfon sau din butoanele □ / △)
void onBeat(unsigned long now) {
  unsigned long d = now - lastBeat;
  if (lastBeat != 0 && d >= 250 && d <= 1500) {
    ibi[ibiIdx] = d; ibiIdx = (ibiIdx + 1) & 3;
    beatMs = medianIbi();
  }
  lastBeat = now;
  rollTs[rollIdx] = now; rollIdx = (rollIdx + 1) % ROLL_BEATS;
  rumbleUntil = now + 70;

  if (state == ST_SLEEP) {
    if (rollDetected(now)) {
      startWake();
    } else {
      setPaws(P_R_UP);       // tresare: simte toba, dar mai trebuie
      twitchUntil = now + 160;
    }
    return;
  }

  if (state != ST_DANCE) return;
  if (beatsSinceWake < 255) beatsSinceWake++;

  BeatStep bs;
  memcpy_P(&bs, &FIGURES[ORDER[orderIdx]][figStep], sizeof(BeatStep));
  setHead(bs.head); setPaws(bs.paws);
  setJaw(bs.paws == P_UP ? J_OPEN : J_CLOSED);
  if (++figStep >= 4) { figStep = 0; orderIdx = (orderIdx + 1) % ORDER_LEN; }

  // roțile: stânga-dreapta rapid, pe loc, pornește imediat
  uint8_t a = DANS_ROTIRE ? M_ROT_L : M_STRAFE_L;
  uint8_t b = DANS_ROTIRE ? M_ROT_R : M_STRAFE_R;
  shimmyFlip = !shimmyFlip;
  shimmyA = shimmyFlip ? a : b;
  shimmyB = shimmyFlip ? b : a;
  shimmyHalf = constrain(beatMs / 6, 60UL, 110UL);
  shimmyStart = now;
  shimmyActive = true;
  if (moveAllowed(shimmyA) && manualMove == M_STOP && escPhase == ESC_NONE)
    drive(shimmyA, SHIMMY_SPEED);   // fără să așteptăm următorul loop

  setEyes(255);
  eyesBase = 160;
}

#if DEBUG_MIC
unsigned long dbgMaxGapUs = 0, dbgLastCallUs = 0;
#endif

uint16_t isqrt32(uint32_t v) {            // radical întreg
  uint32_t r = 0, bit = 1UL << 30;
  while (bit > v) bit >>= 2;
  while (bit) {
    if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; }
    else r >>= 1;
    bit >>= 2;
  }
  return (uint16_t)r;
}

void processMic(unsigned long now) {
#if !MIC_ROBOT
  (void)now;
  return;                                   // versiunea „doar laptopul”
#endif
  unsigned long us = micros();
#if DEBUG_MIC
  if (dbgLastCallUs && us - dbgLastCallUs > dbgMaxGapUs) dbgMaxGapUs = us - dbgLastCallUs;
  dbgLastCallUs = us;
#endif
  if (us - lastSampleUs < 500) return;      // ~2 kHz
  lastSampleUs = us;

  // 2 citiri la rând (ADC la viteza normală, precis și când semnalul stă lângă 5 V)
  int r1 = analogRead(MIC_PIN);
  int r2 = analogRead(MIC_PIN);
  dcAcc += ((r1 + r2) >> 1) - (dcAcc >> 6);
  int dc = dcAcc >> 6;

  bool sequence = (state == ST_WAKING || state == ST_DYING || state == ST_BOW || state == ST_CALIB);
  // cât ursarul conduce din manetă, nu ascultăm toba (zgomotul motoarelor nu e bătaie)
  static unsigned long manualQuietUntil = 0;
  if (manualMove != M_STOP) manualQuietUntil = now + 250;
  // nici cât face propriul stânga-dreapta: vibrația lui nu e o lovitură de tobă
  if (shimmyActive && (long)(manualQuietUntil - (now + 60)) < 0) manualQuietUntil = now + 60;
  bool muted = !micEnabled || sequence || audioBusy() || (long)(now - micMuteUntil) < 0
               || (long)(now - manualQuietUntil) < 0;
  bool moving = (curMove != M_STOP && curMove < 7);
  unsigned long refr = beatMs * 45 / 100;
  if (state == ST_SLEEP || refr < 150) refr = 150;
  bool beat = false;

#if MIC_METODA == 2
  // ---- energia sunetului pe ferestre de 20 ms: un semnal slab, dar care durează,
  //      iese din zgomot chiar dacă vârful lui nu e mai mare decât al zgomotului ----
  static uint32_t eAcc = 0;
  static uint8_t  eCnt = 0;
  static unsigned long eStart = 0;
  static uint16_t nf10 = 15, prev10 = 0;    // zgomotul de fond și fereastra trecută (rms x10)
  int e1 = r1 - dc, e2 = r2 - dc;
  eAcc += (uint32_t)((long)e1 * e1) + (uint32_t)((long)e2 * e2);
  eCnt += 2;
  if (now - eStart >= 20 && eCnt) {
    eStart = now;
    uint16_t rms10 = isqrt32((uint32_t)((uint64_t)eAcc * 100 / eCnt));
    eAcc = 0; eCnt = 0;
    env = rms10;
    uint16_t marja = 5 + (9 - micSens) * 4;   // sens 9 -> zgomot + 0,5 (rms)
    if (moving) marja *= 2;
    micThr = nf10 + marja;
    if (!muted) {
      if (rms10 < nf10) nf10 -= (nf10 - rms10 + 3) / 4;               // coboară repede
      else if (rms10 < micThr) nf10 += (rms10 - nf10 + 31) / 32;      // urcă încet
      if (nf10 < 8) nf10 = 8;
      bool onset = rms10 > micThr && prev10 <= micThr;
      if (onset && (now - lastBeat) > refr) {
        beat = true;
        onBeat(now);
      }
    }
    prev10 = rms10;
  }
#else
  // ---- vârful semnalului (metoda veche) ----
  int d1 = abs(r1 - dc), d2 = abs(r2 - dc);
  uint16_t a = (uint16_t)(d1 > d2 ? d1 : d2);
  if (a > env) env = a;
  else if (env) env -= (env >> 5) + 1;
  slowAcc += (long)env - (slowAcc >> 8);
  uint16_t envSlow = slowAcc >> 8;

  uint16_t noise = noiseAcc >> 10;
  uint16_t k2 = 14 - micSens;
  uint16_t minDelta = 8 + (9 - micSens) * 12;   // 9 -> 8: reglat pe KY-037 (liniște ~7, tobă 25..80 vârf-vârf)
  micThr = (uint16_t)(((uint32_t)noise * k2) / 2) + minDelta;
  if (moving) micThr += micThr / 2;

  if (!muted) {
    uint16_t capped = env < micThr ? env : micThr;
    long target = (long)capped << 10;
    if (target < noiseAcc) noiseAcc -= (noiseAcc - target) >> 6;
    else                   noiseAcc += (target - noiseAcc) >> 13;
    bool onset = env > micThr && (uint32_t)env * 10 > (uint32_t)envSlow * 17;
    if (onset && (now - lastBeat) > refr) {
      beat = true;
      onBeat(now);
    }
  }
#endif

#if DEBUG_MIC
  static unsigned long lastPrint = 0;
  static bool beatFlag = false;
  if (beat) beatFlag = true;
  if (now - lastPrint >= 10) {
    lastPrint = now;
    Serial.print(F("env:")); Serial.print(env);
    Serial.print(F(" prag:")); Serial.print(micThr);
    Serial.print(F(" bataie:")); Serial.print(beatFlag ? 300 : 0);
    Serial.print(F(" mijloc:")); Serial.print(dc / 4);   // pe AO: între ~60 și ~190
    Serial.print(F(" sens:")); Serial.print(micSens * 10);
    Serial.print(F(" bucla_ms:")); Serial.println(dbgMaxGapUs / 1000);   // trebuie să fie mic (0..5)
    dbgMaxGapUs = 0;
    beatFlag = false;
  }
#else
  (void)beat;
#endif
}

// ======================= MANETA PS2 ========================================

unsigned long lastPs2 = 0;

void blinkEyes(uint8_t n, uint16_t ms);   // e definită mai jos

// ======================= URECHEA DIGITALĂ (laptopul, pe USB) =================
// Pagina urechea_digitala.html ascultă toba prin microfonul laptopului și trimite
// litera 'B' la fiecare lovitură. Pentru robot e la fel ca o bătaie auzită de el.
void handleLaptop(unsigned long now) {
#if USE_LAPTOP && !USE_DFPLAYER
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c != 'B') continue;
    bool ocupat = (state == ST_WAKING || state == ST_DYING || state == ST_BOW || state == ST_CALIB);
    if (ocupat || !micEnabled) continue;
    if (lastBeat != 0 && now - lastBeat < 150) continue;   // aceeași lovitură, auzită de ambele
    onBeat(now);
  }
#else
  (void)now;
#endif
}

void handlePs2(unsigned long now) {
  if (!ps2ok) {
    // Maneta pornită după robot (sau pe baterie, fără USB): o căutăm în continuare,
    // o dată pe secundă, fără să mai fie nevoie de Reset.
    static unsigned long lastTry = 0;
    if (now - lastTry < 1000) return;
    lastTry = now;
    if (ps2x.config_gamepad(PS2_CLK, PS2_CMD, PS2_ATT, PS2_DAT, true, true) == 0) {
      ps2ok = true;
      ps2x.setFastRead(true);
      rumbleUntil = now + 400;
      if (state == ST_SLEEP) blinkEyes(2, 150);   // 2 clipiri = maneta găsită
    }
    return;
  }
  if (now - lastPs2 < 20) return;
  lastPs2 = now;
  bool rumble = (long)(now - rumbleUntil) < 0;
  bool ok = ps2x.read_gamepad(rumble, rumble ? 200 : 0);   // rapid: nu blochează programul
  static unsigned long lastGood = 0, lastReconf = 0;
  if (!ok && !ps2x.dataValid()) {
    // o citire ratată nu oprește robotul; doar dacă maneta tace peste 150 ms
    if (now - lastGood > 150) {
      manualMove = M_STOP; calibHeld = false;
#if SERVO_360
      l3Tinut = false;
#endif
    }
    if (now - lastGood > 300 && now - lastReconf > 1000) { lastReconf = now; ps2x.reconfig_gamepad(); }
    return;
  }
  lastGood = now;

  if      (ps2x.Button(PSB_PAD_UP))    manualMove = M_FWD;
  else if (ps2x.Button(PSB_PAD_DOWN))  manualMove = M_BACK;
  else if (ps2x.Button(PSB_PAD_LEFT))  manualMove = M_ROT_L;
  else if (ps2x.Button(PSB_PAD_RIGHT)) manualMove = M_ROT_R;
  else if (ps2x.Button(PSB_L1))        manualMove = M_STRAFE_L;
  else if (ps2x.Button(PSB_R1))        manualMove = M_STRAFE_R;
  else                                 manualMove = M_STOP;

  if (ps2x.ButtonPressed(PSB_SQUARE) || ps2x.ButtonPressed(PSB_TRIANGLE)) onBeat(now);

  if (ps2x.ButtonPressed(PSB_START) && state == ST_SLEEP) startWake();

  if (ps2x.ButtonPressed(PSB_CROSS)) {
    if (state == ST_DANCE) startDeath();
    else if (state == ST_SLEEP) stopAudio();
  }

  if (ps2x.ButtonPressed(PSB_CIRCLE)) {
    if (state == ST_DANCE) startBow(now);
    else if (state == ST_SLEEP) {
      playTrack(storyIdx);
      micMuteUntil = now + 2500;
      lastSnore = now;
      storyIdx = (storyIdx >= TR_STORY_LAST) ? TR_STORY_FIRST : storyIdx + 1;
    }
  }

  if (ps2x.ButtonPressed(PSB_SELECT)) {
    micEnabled = !micEnabled;
    rumbleUntil = now + (micEnabled ? 150 : 500);
  }

#if MIC_ROBOT
  if (ps2x.ButtonPressed(PSB_R2) && micSens < 9) { micSens++; rumbleUntil = now + 100; saveSens(); }
  if (ps2x.ButtonPressed(PSB_L2) && micSens > 1) { micSens--; rumbleUntil = now + 100; saveSens(); }
#else
#if USE_US_FATA
  if (ps2x.ButtonPressed(PSB_L2)) {   // L2 = senzorul din piept oprit / pornit
    usFataPornit = !usFataPornit;
    frontBlocked = false;
    rumbleUntil = now + (usFataPornit ? 150 : 700);   // scurt = pornit, lung = oprit
  }
#endif
  calibHeld = ps2x.Button(PSB_R2);    // R2 ținut apăsat, cât ursul doarme = turul calibrat
  if (calibHeld && state == ST_SLEEP) startCalib(now);
#endif

#if SERVO_360
  l3Tinut = ps2x.Button(PSB_L3);     // L3 ținut = brațele se leagănă (vezi bratUpdate)
#endif
}

// ======================= TESTE =============================================

void blinkEyes(uint8_t n, uint16_t ms) {
  for (uint8_t i = 0; i < n; i++) { setEyes(255); delay(ms); setEyes(0); delay(ms); }
}

#if TEST_ROTI
void testRoti() {
  while (true) {
    for (uint8_t i = 0; i < 4; i++) {
      Serial.print(F("Acum se invarte DOAR motorul M")); Serial.println(i + 1);
      blinkEyes(i + 1, 200);
      M[i]->setSpeed(150); M[i]->run(FORWARD);
      delay(2000);
      M[i]->setSpeed(0); M[i]->run(RELEASE);
      delay(1500);
    }
    Serial.println(F("--- reiau testul ---"));
    delay(3000);
  }
}
#endif

#if TEST_BUTOANE
void testButoane() {
  if (!ps2ok) Serial.println(F("Maneta nu e gasita. Porniti maneta, apoi Reset pe UNO."));
  Serial.println(F("Apasati pe rand fiecare buton:"));
  while (true) {
    ps2x.read_gamepad(false, 0);
    if (ps2x.ButtonPressed(PSB_TRIANGLE)) Serial.println(F("cod TRIUNGHI"));
    if (ps2x.ButtonPressed(PSB_SQUARE))   Serial.println(F("cod PATRAT"));
    if (ps2x.ButtonPressed(PSB_CIRCLE))   Serial.println(F("cod CERC"));
    if (ps2x.ButtonPressed(PSB_CROSS))    Serial.println(F("cod X"));
    if (ps2x.ButtonPressed(PSB_START))    Serial.println(F("cod START"));
    if (ps2x.ButtonPressed(PSB_SELECT))   Serial.println(F("cod SELECT"));
    if (ps2x.ButtonPressed(PSB_L1))       Serial.println(F("cod L1"));
    if (ps2x.ButtonPressed(PSB_R1))       Serial.println(F("cod R1"));
    if (ps2x.ButtonPressed(PSB_L2))       Serial.println(F("cod L2"));
    if (ps2x.ButtonPressed(PSB_R2))       Serial.println(F("cod R2"));
    if (ps2x.ButtonPressed(PSB_L3))       Serial.println(F("cod L3"));
    if (ps2x.ButtonPressed(PSB_R3))       Serial.println(F("cod R3"));
    delay(30);
  }
}
#endif

#if TEST_SENZORI
// Citește direct toți cei 4 senzori, oricum ar fi USE_MARGINI / USE_US_FATA.
void printCm(const __FlashStringHelper *nume, uint16_t cm, bool jos) {
  Serial.print(nume); Serial.print(F(": "));
  if (cm >= 999) Serial.print(F("--")); else { Serial.print(cm); Serial.print(F(" cm")); }
  if (jos) Serial.print((cm >= 999 || cm > MASA_MAX_CM) ? F(" MARGINE") : F(" masa"));
  Serial.print(F("   "));
}

void testSenzori() {
  Serial.println(F("TEST_SENZORI: pe masa, fiecare 'jos' = 5..8 cm; ridicat = MARGINE."));
#if TIP_MARGINE == 2
  while (true) {
    { uint16_t f; uint8_t st = masoaraFata(f); printCm(F("fata"), f, false);
      if (st == US_MUT) Serial.print(F("(ECHO nu porneste) ")); else if (st == US_OCUPAT) Serial.print(F("(ECHO sta sus) "));
      else if (st == US_ZGOMOT) Serial.print(F("(ECHO zgomot) ")); }
    delay(15);
    printCm(F("jos FS"), readUs(JOS_FS_TRIG, JOS_FS_ECHO), true);   delay(15);
    printCm(F("jos FD"), readUs(JOS_FD_TRIG, JOS_FD_ECHO), true);   delay(15);
    printCm(F("jos spate"), readUs(JOS_S_TRIG, JOS_S_ECHO), true);
    Serial.println();
    delay(250);
  }
#else
  const char *nume[4] = {"FS", "FD", "SS", "SD"};
  while (true) {
    for (uint8_t c = 0; c < 4; c++) {
      bool e = digitalRead(MARGINE_PINS[c]) == (MARGINE_E_HIGH ? HIGH : LOW);
      Serial.print(nume[c]); Serial.print(':');
      Serial.print(e ? F("MARGINE ") : F("masa    "));
    }
    { uint16_t f; masoaraFata(f); printCm(F("| fata"), f, false); }
    Serial.println();
    delay(250);
  }
#endif
}
#endif

// ======================= SETUP / LOOP ======================================

void setup() {
#if SERIAL_DEBUG || (USE_LAPTOP && !USE_DFPLAYER)
  Serial.begin(115200);
#elif USE_DFPLAYER
  Serial.begin(9600);          // DFPlayer Mini
#endif
  pinMode(MIC_PIN, INPUT);
  analogRead(MIC_PIN);
  dcAcc = (long)analogRead(MIC_PIN) << 6;   // pornim de la nivelul real al microfonului
#if USE_DFPLAYER
  pinMode(DF_BUSY_PIN, INPUT_PULLUP);
#endif
#if USE_ISD
  pinMode(TON_PIN, OUTPUT); digitalWrite(TON_PIN, LOW);
#endif
#if TIP_MARGINE == 2
  for (uint8_t k = 0; k < 3; k++) { pinMode(JOS_TRIG[k], OUTPUT); pinMode(JOS_ECHO[k], INPUT); }
#else
  for (uint8_t c = 0; c < 4; c++) pinMode(MARGINE_PINS[c], INPUT_PULLUP);
#endif
  pinMode(US_FATA_TRIG, OUTPUT);  digitalWrite(US_FATA_TRIG, LOW);  pinMode(US_FATA_ECHO, INPUT);
#if USE_US_SPATE
  pinMode(US_SPATE_TRIG, OUTPUT); pinMode(US_SPATE_ECHO, INPUT);
#endif

  AFMS.begin(50);
  Wire.setClock(400000);
  for (uint8_t i = 0; i < 4; i++) { M[i] = AFMS.getMotor(i + 1); SV[i] = AFMS.getServo(i); }
  drive(M_STOP, 0);
  enterSleep();
#if SERVO_360
  for (uint8_t i = 0; i < 4; i++) servoOff(i);
#endif
  loadSpin();
  loadSens();

#if TEST_ROTI
  testRoti();
#endif
#if TEST_SENZORI
  testSenzori();
#endif

  for (uint8_t i = 0; i < 30 && !ps2ok; i++) {
    if (ps2x.config_gamepad(PS2_CLK, PS2_CMD, PS2_ATT, PS2_DAT, true, true) == 0) ps2ok = true;
    else delay(100);
  }
  ps2x.setFastRead(true);   // de aici încolo, citirile manetei nu mai blochează microfonul

#if TEST_BUTOANE
  testButoane();
#endif

  // 2 clipiri = maneta OK, 6 clipiri rapide = fără manetă
  if (ps2ok) blinkEyes(2, 250); else blinkEyes(6, 80);
  rumbleUntil = millis() + 400;   // maneta vibrează scurt la fiecare pornire a plăcii
                                  // (vibrează în timp ce conduceți = placa s-a resetat)

  dfCmd(0x06, DF_VOLUME);
  for (uint8_t i = 0; i < ROLL_BEATS; i++) rollTs[i] = 0;
  lastBeat = 0;
  lastSnore = millis();
#if SERVO_360
  servo360Ready = true;
#endif
}

void loop() {
  unsigned long now = millis();

  readEdges(now);
  updateUltrasonic(now);
#if RAPORT_PIEPT
  raportPiept(now);
#endif
  processMic(now);
  handlePs2(now);
  handleLaptop(now);
#if SERVO_360
  updateFlaps(now);
  bratUpdate(now);
#endif
#if USE_TON || USE_ISD
  updateSound(now);
#endif

  uint8_t autoMove = M_STOP, autoSpeed = 0;

  switch (state) {
    case ST_SLEEP:
      if (twitchUntil && (long)(now - twitchUntil) >= 0) { setPaws(P_DOWN); twitchUntil = 0; }
      if (hibernating) {
        // ochii „respiră" încet, din când în când sforăie
        uint16_t ph = (now / 16) % 512;
        setEyes(ph < 256 ? ph / 8 : (511 - ph) / 8);
#if SFORAIT
        if (now - lastSnore > SNORE_EVERY_MS && !audioBusy()) { lastSnore = now; playTrack(TR_SNORE); }
#endif
      }
      break;

    case ST_WAKING:
      autoMove = seqMove; autoSpeed = seqSpeedNow(now);
      if (updateSeq()) {
        state = ST_DANCE;
        beatsSinceWake = 0;
        lastBeat = now;
        orderIdx = 0; figStep = 0;
        for (uint8_t i = 0; i < 4; i++) ibi[i] = 600;
        beatMs = 600;
        eyesBase = 160;
      }
      break;

    case ST_DANCE:
      if (shimmyActive) {
        unsigned long t = now - shimmyStart;
        if (t < shimmyHalf)          { autoMove = shimmyA; autoSpeed = SHIMMY_SPEED; }
        else if (t < 2 * shimmyHalf) { autoMove = shimmyB; autoSpeed = SHIMMY_SPEED; }
        else shimmyActive = false;
      }
      if (beatsSinceWake >= BEATS_BEFORE_DEATH && now - lastBeat > SILENCE_TO_DIE_MS) { startDeath(); break; }
      // vizitatori (doar cât nu dansează)
      if (SALUT_VIZITATORI && beatsSinceWake == 0 && !shimmyActive) {
        bool aproape = distFata < VIZITATOR_CM;
        if (aproape && !vizitatorAproape && (lastSalut == 0 || now - lastSalut > SALUT_PAUZA_MS)) { startBow(now); vizitatorAproape = true; break; }
        if (distFata < PREA_APROAPE_CM && !preaAproape && escPhase == ESC_NONE) {
          preaAproape = true;
          if (moveAllowed(M_BACK)) startEscape(M_BACK, now, false); else warn(now);
        }
      }
      {
        static unsigned long lastFade = 0;
        if (now - lastFade >= 20) {
          lastFade = now;
          if (eyesNow > eyesBase) setEyes(eyesNow - min((uint8_t)10, (uint8_t)(eyesNow - eyesBase)));
          else if (eyesNow < eyesBase) setEyes(eyesBase);
        }
      }
      break;

    case ST_DYING:
      autoMove = seqMove; autoSpeed = seqSpeedNow(now);
      if (updateSeq()) enterSleep();
      break;

    case ST_BOW:
      autoMove = seqMove; autoSpeed = seqSpeedNow(now);
      if (updateSeq()) { state = ST_DANCE; lastBeat = now; beatsSinceWake = 0; }
      break;

    case ST_CALIB:
      autoMove = M_ROT_L;
      if (calibRelease == 0) {
        autoSpeed = rampSpeed(SPIN_SPEED, now - calibStart, 0xFFFFFFUL);
        if (!calibHeld) {
          calibRelease = now;
          unsigned long held = now - calibStart;
          unsigned long v = held > RAMP_MS / 2 + 400 ? held - RAMP_MS / 2 : 400;
          if (v > 20000) v = 20000;
          saveSpin((uint16_t)v);
          rumbleUntil = now + 400;
        }
      } else {
        unsigned long t = now - calibRelease;
        if (t >= RAMP_MS) { drive(M_STOP, 0); enterSleep(); autoMove = M_STOP; }
        else autoSpeed = rampSpeed(SPIN_SPEED, RAMP_MS + t, 2UL * RAMP_MS);
      }
      break;
  }

  // histerezis pentru vizitatori
  if (distFata > VIZITATOR_CM + 20) vizitatorAproape = false;
  if (distFata > PREA_APROAPE_CM + 10) preaAproape = false;

  // ---------- Ce mișcare se cere: ursarul are prioritate ----------
  uint8_t want = M_STOP, spd = 0;
  {
    static uint8_t lastManual = M_STOP;
    static unsigned long manualSince = 0;
    if (manualMove != lastManual) { lastManual = manualMove; manualSince = now; }
    if (manualMove != M_STOP) {
      want = manualMove; spd = MANUAL_SPEED;
      unsigned long t = (now - manualSince) / 20 * 20;   // pași de 20 ms
      if (MANUAL_SOFT_MS > 0 && t < MANUAL_SOFT_MS)
        spd = RAMP_MIN_SPEED + (uint16_t)(MANUAL_SPEED - RAMP_MIN_SPEED) * t / MANUAL_SOFT_MS;
    } else {
      want = autoMove; spd = autoSpeed;
    }
  }

  // ---------- SIGURANȚA are ultimul cuvânt ----------
  if (escPhase == ESC_BRAKE) {
    if ((long)(now - escUntil) >= 0) {
      if (escMove != M_STOP && moveAllowed(escMove)) { escPhase = ESC_MOVE; escUntil = now + 300; }
      else escPhase = ESC_NONE;
    }
    return;                          // frânează încă
  }
  if (escPhase == ESC_MOVE) {
    if ((long)(now - escUntil) >= 0 || !moveAllowed(escMove)) { escPhase = ESC_NONE; drive(M_STOP, 0); return; }
    drive(escMove, ESCAPE_SPEED);
    return;
  }
  if (want != M_STOP && want == lockMove && (long)(now - lockUntil) < 0) { drive(M_STOP, 0); return; }
  if (want != M_STOP && !moveAllowed(want)) {
    bool doarFata = (want == M_FWD && frontBlocked && !edgeNow[C_FS] && !edgeNow[C_FD]);
    if (curMove == want && !doarFata) startEscape(OPPOSITE[want], now, true);  // margine: se retrage
    else {
      if (curMove != M_STOP) brakeAll();      // obiect în față: doar se oprește, fără retragere
      drive(M_STOP, 0);
      if (manualMove != M_STOP) warn(now);
    }
    return;
  }
#if USE_US_FATA
  // Mersul înainte e lin; se oprește o clipă să se uite doar dacă pare ceva aproape
  // (și din mers, și cu roțile oprite o clipă) sau dacă din mers n-a aflat nimic sigur de mult.
  if (want == M_FWD && usFataPornit) {
    unsigned long pasMin = ultimaOprireCm < 999 ? 100 : PAS_MIN_MS;
    bool vrea = (cerePrivire && now - ultimaOprire > pasMin) || now - ultimaPrivire > PRIVIRE_LA_MS;
    if (vrea || privesteAcum) {
      if (!privesteAcum) { privesteAcum = true; privireStart = now; }
      if (cerePrivire || now - ultimaPrivire > PRIVIRE_LA_MS) {
        if (now - privireStart < PRIVIRE_MAX_MS) { drive(M_STOP, 0); return; }   // se uită
        ultimaPrivire = now; ultimaOprire = now; ultimaOprireCm = 0; cerePrivire = false;  // n-a văzut clar
      }
    }
    privesteAcum = false;
  } else privesteAcum = false;
#endif
  drive(want, spd);
}
