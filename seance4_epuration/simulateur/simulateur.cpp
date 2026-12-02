/*
 * =============================================================================
 *  simulateur.cpp — Banc de test PC du firmware Tumbller (SAÉ 3.2)
 * =============================================================================
 *  Le firmware (origine OU épuré) est compilé tel quel pour PC ; les
 *  bibliothèques Arduino sont remplacées par des versions simulées (dossier
 *  mock/). Le firmware est testé en BOÎTE NOIRE : le simulateur ne voit que
 *  les broches (sens, PWM, STBY, TRIG, LEDs, UART) et fournit les entrées
 *  (centrale inertielle, codeurs, écho ultrasons, bouton, tension batterie,
 *  caractères reçus sur la liaison série).
 *
 *  Modèle physique : pendule inverse sur deux roues (Lagrange), moteurs CC
 *  avec force contre-électromotrice, frein en court-circuit (pont en H),
 *  codeurs sur l'arbre moteur (rotation relative roue/châssis), lacet,
 *  contact au sol quand le robot est couché.
 *
 *  Usage : sim <scenario> <comparaison|realiste> <fichier.csv>
 *    comparaison : temps de boucle fixe, delayMicroseconds() sans durée ->
 *                  les deux firmwares voient exactement les mêmes instants,
 *                  leurs traces doivent être IDENTIQUES bit à bit.
 *    realiste    : delayMicroseconds() consomme du temps (comme sur la carte).
 * =============================================================================
 */
#include <Arduino.h>
#include <Wire.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <deque>
#include <random>
#include <algorithm>

void setup();
void loop();

// =============================================================================
// Paramètres physiques (hypothèses, à affiner avec vos relevés de séance 1-2)
// =============================================================================
namespace P {
const double g = 9.81;
const double M = 0.45;        // masse châssis + batterie (kg)
const double l = 0.060;       // hauteur du centre de gravité au-dessus de l'axe des roues (m)
const double Ib = 0.00105;    // inertie du châssis autour de son CdG (kg·m²)
const double mw = 0.030;      // masse d'une roue (kg)
const double r = 0.0335;      // rayon de roue (m)
const double Iw = 0.5 * mw * r * r;
const double W = 0.155;       // voie (m)
const double Iz = 0.0030;     // inertie de lacet du châssis (kg·m²)
double tauStall = 0.25; // couple de blocage par roue à 7,4 V (N·m, après réducteur)
const double w0 = 35.0;       // vitesse à vide roue à 7,4 V (rad/s ≈ 334 tr/min)
const double Vnom = 7.4;
const double frottSec = 0.004;// frottement sec réducteur par roue (N·m)
const double CPR = 780.0;     // fronts codeur (voie A, CHANGE) par tour de roue : 13 pôles × 2 × 1:30
double thetaSol = 75.0 * M_PI / 180.0; // angle quand le robot repose couché
const double hImu = 0.040;    // hauteur de la centrale au-dessus de l'axe (m)
const double frottSolCouche = 2.0; // frottement visqueux du châssis traîné au sol (N·s/m)
}

// =============================================================================
// État du monde simulé
// =============================================================================
static uint64_t t_us = 0;
static bool modeRealiste = false;
static double x = 0, xd = 0, th = 0, thd = 0, psi = 0, psid = 0;
static double xdd = 0, thdd = 0;
static double vbat = 8.0;
static double distanceObstacle = 200.0;   // cm devant le robot
static double forcePoussee = 0;           // N appliqués au CdG
static uint64_t finPoussee = 0;
static double encAccG = 0, encAccD = 0;   // fractions d'impulsions codeur
static std::mt19937 rng(12345);
static std::normal_distribution<double> gauss(0.0, 1.0);
static double gyroBiaisResidu = 15.0;
static double tLacheMain = 0;             // s : robot tenu droit à la main jusqu'à cet instant     // LSB, biais non compensé par l'offset 128.1 (le Kalman l'estime)

// broches
static uint8_t pinNiveau[32];
static int pinPwm[32];
struct Isr { void (*f)(void) = nullptr; int mode = 0; };
static Isr isrBroche[32];
static void (*isrTimer)() = nullptr;
static unsigned long periodeTimerMs = 0;
static bool timerActif = false;
static uint64_t prochainTimer = 0;
// ultrasons
static uint64_t echoMontee = UINT64_MAX, echoDescente = UINT64_MAX;
// bouton
static std::vector<uint64_t> appuisBouton;
// série
static std::deque<char> rxSerie;
static std::vector<std::string> txSerie;
// LEDs
static std::string ledsEtat = "eteint";
static std::vector<std::pair<double, std::string>> ledsJournal;
// scénario
struct Evt { double t; char type; double v; };
static std::vector<Evt> evts;
static size_t evtIdx = 0;

// broches du firmware (communes aux deux versions)
enum { B_SENS_G = 7, B_PWM_G = 5, B_SENS_D = 12, B_PWM_D = 6, B_STBY = 8, B_TRIG = 11, B_ECHO = 17, B_BOUTON = 10, B_ENC_G = 2, B_ENC_D = 4 };

// =============================================================================
// API Arduino simulée
// =============================================================================
SimSerial Serial;
TwoWireSim Wire;

static void appelerIsrBroche(uint8_t pin, int front) // front : RISING ou FALLING
{
  Isr &i = isrBroche[pin];
  if (i.f && (i.mode == CHANGE || i.mode == front)) i.f();
}

void pinMode(uint8_t pin, uint8_t mode) { if (mode == INPUT_PULLUP) pinNiveau[pin] = 1; }
void digitalWrite(uint8_t pin, uint8_t val)
{
  uint8_t avant = pinNiveau[pin];
  pinNiveau[pin] = val ? 1 : 0;
  // front descendant de TRIG = fin de l'impulsion -> le capteur répond
  if (pin == B_TRIG && avant == 1 && val == 0)
  {
    double d = distanceObstacle;
    if (d > 400) d = 650;                     // pas d'écho : impulsion longue (~38 ms)
    echoMontee = t_us + 450;                  // latence du capteur (8 salves à 40 kHz)
    echoDescente = echoMontee + (uint64_t)(d / 0.01715);
  }
}
int digitalRead(uint8_t pin) { return pinNiveau[pin]; }
void analogWrite(uint8_t pin, int val) { pinPwm[pin] = val < 0 ? 0 : (val > 255 ? 255 : val); }
int analogRead(uint8_t pin)
{
  if (pin == A2) { double n = vbat * 1.5 / 11.5 / 1.1 * 1024.0; return n > 1023 ? 1023 : (int)lround(n); }
  return 0;
}
void analogReference(uint8_t) {}
unsigned long millis(void) { return (unsigned long)(t_us / 1000); }
unsigned long micros(void) { return (unsigned long)t_us; }
void attachInterrupt(uint8_t num, void (*f)(void), int mode) { uint8_t pin = num == 0 ? 2 : 3; isrBroche[pin].f = f; isrBroche[pin].mode = mode; }
void sim_attachPCInt(uint8_t pin, void (*f)(void), int mode) { isrBroche[pin].f = f; isrBroche[pin].mode = mode; }
namespace MsTimer2 {
void set(unsigned long ms, void (*f)()) { periodeTimerMs = ms; isrTimer = f; }
void start() { timerActif = true; prochainTimer = t_us + periodeTimerMs * 1000; }
void stop() { timerActif = false; }
}
int SimSerial::available() { return (int)rxSerie.size(); }
int SimSerial::read() { if (rxSerie.empty()) return -1; char c = rxSerie.front(); rxSerie.pop_front(); return c; }
void SimSerial::println(double v, int dec) { char b[64]; snprintf(b, sizeof b, "%.*f", dec, v); txSerie.push_back(b); }
void SimSerial::println(const char *s) { txSerie.push_back(s); }
void SimSerial::print(double v, int dec) { println(v, dec); }
void SimSerial::print(const char *s) { println(s); }

void sim_ledsShow(const uint32_t *px, uint16_t n, uint8_t br)
{
  // résumé lisible : couleur dominante de chaque LED
  std::string s;
  bool toutNoir = true;
  for (int i = 0; i < n; i++)
  {
    uint32_t c = px[i] & 0xFFFFFF;
    uint8_t r = c >> 16, v = c >> 8, b = c;
    char ch = '.';
    if (c && br) { toutNoir = false; ch = r && v ? 'J' : r ? 'R' : v ? 'V' : b ? 'B' : '?'; }
    s += ch;
  }
  if (toutNoir) s = "....";
  if (s != ledsEtat) { ledsEtat = s; ledsJournal.push_back({t_us / 1e6, s}); }
}

// =============================================================================
// Centrale inertielle simulée (MPU6050, calibres ±2 g / ±250 °/s)
// =============================================================================
static int16_t sat16(double v) { if (v > 32767) v = 32767; if (v < -32768) v = -32768; return (int16_t)lround(v); }
void sim_imu(int16_t *ax, int16_t *ay, int16_t *az, int16_t *gx, int16_t *gy, int16_t *gz)
{
  using namespace P;
  // accélération du point de mesure (repère monde X avant, Z haut)
  double aX = xdd + hImu * (thdd * cos(th) - thd * thd * sin(th));
  double aZ = -hImu * (thdd * sin(th) + thd * thd * cos(th));
  // force spécifique projetée dans le repère capteur (convention : angle > 0 = penché vers l'avant)
  double fY = g * sin(th) - aX * cos(th) + aZ * sin(th);
  double fZ = aX * sin(th) + (aZ + g) * cos(th);
  const double LSB_G = 16384.0, LSB_DPS = 131.0;
  *ax = sat16(100 * gauss(rng));
  *ay = sat16(fY / g * LSB_G + 100 * gauss(rng));
  *az = sat16(fZ / g * LSB_G + 100 * gauss(rng));
  *gx = sat16(thd * 180 / M_PI * LSB_DPS + 128.1 + gyroBiaisResidu + 8 * gauss(rng));
  *gy = sat16(8 * gauss(rng));
  *gz = sat16(psid * 180 / M_PI * LSB_DPS + 8 * gauss(rng));
}

// =============================================================================
// Dynamique
// =============================================================================
static double couple(double u, double wRel, bool pontActif)
{
  using namespace P;
  if (!pontActif) return 0;                                  // STBY bas : roue libre
  double t = tauStall * (u * vbat / Vnom - wRel / w0);       // modèle moyen PWM + frein court-circuit
  if (fabs(wRel) > 1e-3) t -= frottSec * (wRel > 0 ? 1 : -1);
  return t;
}

static void pasPhysique(double h)
{
  using namespace P;
  bool actif = pinNiveau[B_STBY] == 1;
  double uG = (pinNiveau[B_SENS_G] ? -1 : 1) * pinPwm[B_PWM_G] / 255.0;
  double uD = (pinNiveau[B_SENS_D] ? -1 : 1) * pinPwm[B_PWM_D] / 255.0;
  double wG = (xd - psid * W / 2) / r - thd;   // vitesse roue / châssis (arbre moteur)
  double wD = (xd + psid * W / 2) / r - thd;
  double tG = couple(uG, wG, actif), tD = couple(uD, wD, actif);
  double tau = tG + tD;
  double F = (t_us < finPoussee) ? forcePoussee : 0;

  double Mt = M + 2 * mw + 2 * Iw / (r * r);
  double a11 = Mt, a12 = M * l * cos(th), a22 = Ib + M * l * l;
  double b1 = tau / r + M * l * sin(th) * thd * thd + F;
  double b2 = M * g * l * sin(th) - tau + F * l * cos(th);
  double det = a11 * a22 - a12 * a12;
  double xa = (b1 * a22 - a12 * b2) / det;
  double ta = (a11 * b2 - a12 * b1) / det;

  // contact au sol : le châssis repose sur sa butée à ±75°
  bool auSol = fabs(th) >= thetaSol - 1e-9 && ((th > 0 && ta >= 0) || (th < 0 && ta <= 0));
  if (auSol)
  {
    ta = 0; thd = 0;
    xa = (tau / r + F - frottSolCouche * xd) / Mt;
  }
  if (t_us < tLacheMain * 1e6) { xa = 0; ta = 0; xd = 0; thd = 0; }   // tenu à la main
  xdd = xa; thdd = ta;
  xd += xa * h; thd += ta * h;
  x += xd * h; th += thd * h;
  if (th > thetaSol) { th = thetaSol; if (thd > 0) thd = 0; }
  if (th < -thetaSol) { th = -thetaSol; if (thd < 0) thd = 0; }

  // lacet
  double Izeff = Iz + 2 * (mw + Iw / (r * r)) * (W / 2) * (W / 2);
  double psia = ((tD - tG) / r * W / 2 - 0.02 * psid) / Izeff;
  psid += psia * h; psi += psid * h;

  // codeurs (voie A, chaque front)
  double wG2 = (xd - psid * W / 2) / r - thd, wD2 = (xd + psid * W / 2) / r - thd;
  encAccG += fabs(wG2) * h / (2 * M_PI) * CPR;
  encAccD += fabs(wD2) * h / (2 * M_PI) * CPR;
  while (encAccG >= 1) { encAccG -= 1; appelerIsrBroche(B_ENC_G, CHANGE); }
  while (encAccD >= 1) { encAccD -= 1; appelerIsrBroche(B_ENC_D, CHANGE); }
}

// Trace (une ligne par tick de l'ISR 5 ms)
static FILE *fcsv = nullptr;
extern volatile float g_angle __attribute__((weak));          // firmware épuré
extern float kalmanfilter_angle __attribute__((weak));        // firmware d'origine
extern volatile double g_distanceCm __attribute__((weak));
extern double distance_value __attribute__((weak));
static double angleFirmware() { if (&g_angle) return g_angle; if (&kalmanfilter_angle) return kalmanfilter_angle; return NAN; }
static double distanceFirmware() { if (&g_distanceCm) return g_distanceCm; if (&distance_value) return distance_value; return NAN; }

static void tracer()
{
  if (!fcsv) return;
  int pwmG = (pinNiveau[B_SENS_G] ? -1 : 1) * pinPwm[B_PWM_G];
  int pwmD = (pinNiveau[B_SENS_D] ? -1 : 1) * pinPwm[B_PWM_D];
  fprintf(fcsv, "%.3f,%d,%d,%d,%d,%d,%d,%.6f,%.6f,%.5f,%.5f,%.5f,%.3f,%s\n", t_us / 1e6,
          pinNiveau[B_SENS_G], pinPwm[B_PWM_G], pinNiveau[B_SENS_D], pinPwm[B_PWM_D], pinNiveau[B_STBY],
          (pwmG + pwmD) / 2, th * 180 / M_PI, angleFirmware(), x, xd, psi * 180 / M_PI, distanceFirmware(), ledsEtat.c_str());
}

static void traiterEvenementsScenario()
{
  while (evtIdx < evts.size() && evts[evtIdx].t * 1e6 <= t_us)
  {
    Evt &e = evts[evtIdx++];
    switch (e.type)
    {
    case 'C': rxSerie.push_back((char)e.v); break;                                // caractère reçu (appli BLE)
    case 'P': forcePoussee = e.v; finPoussee = t_us + 100000; break;              // poussée de 100 ms
    case 'D': distanceObstacle = e.v; break;                                      // obstacle à e.v cm
    case 'V': vbat = e.v; break;                                                  // tension batterie
    case 'B': pinNiveau[B_BOUTON] = 0; appelerIsrBroche(B_BOUTON, FALLING); pinNiveau[B_BOUTON] = 1; break;
    }
  }
}

// Fait avancer le monde jusqu'à t_us + duree, en déclenchant les événements à l'heure exacte
static const uint64_t PAS_PHYS_US = 50;
static uint64_t prochainPas = 0;
static void avancer(uint64_t duree)
{
  uint64_t cible = t_us + duree;
  while (t_us < cible)
  {
    uint64_t suivant = std::min({cible, prochainPas, timerActif ? prochainTimer : UINT64_MAX, echoMontee, echoDescente});
    t_us = suivant;
    if (t_us == prochainPas) { pasPhysique(PAS_PHYS_US * 1e-6); prochainPas += PAS_PHYS_US; traiterEvenementsScenario(); }
    if (t_us == echoMontee) { echoMontee = UINT64_MAX; pinNiveau[B_ECHO] = 1; appelerIsrBroche(B_ECHO, RISING); }
    if (t_us == echoDescente) { echoDescente = UINT64_MAX; pinNiveau[B_ECHO] = 0; appelerIsrBroche(B_ECHO, FALLING); }
    if (timerActif && t_us == prochainTimer)
    {
      prochainTimer += periodeTimerMs * 1000;
      if (isrTimer) isrTimer();
      tracer();
    }
  }
}
void delay(unsigned long ms) { avancer((uint64_t)ms * 1000); }
void delayMicroseconds(unsigned int us) { if (modeRealiste) avancer(us); }

// =============================================================================
// Scénarios
// =============================================================================
static double dureeScenario = 30;
static double theta0Deg = 2.0;
// Par défaut : robot tenu droit (θ = 2°) et lâché à 2,5 s, après l'ordre de démarrage automatique de t = 2 s
static void definirScenario(const std::string &s)
{
  auto C = [](double t, char c) { evts.push_back({t, 'C', (double)c}); };
  tLacheMain = 2.5;
  if (s == "equilibre")         { dureeScenario = 70; theta0Deg = 2; }
  else if (s == "poussee")      { dureeScenario = 20; theta0Deg = 2; evts.push_back({6, 'P', 4.0}); evts.push_back({12, 'P', -6.0}); }
  else if (s == "deplacements") { dureeScenario = 26; theta0Deg = 2; C(5, 'f'); C(8, 's'); C(10, 'b'); C(13, 's'); C(15, 'l'); C(17, 's'); C(19, 'i'); C(21, 's'); }
  else if (s == "rebond")       { dureeScenario = 20; theta0Deg = 2; C(5, '4'); C(9, '5'); }
  else if (s == "demarrage_couche") { dureeScenario = 10; theta0Deg = 75; tLacheMain = 0; }
  else if (s == "couche_arriere")   { dureeScenario = 10; theta0Deg = -75; tLacheMain = 0; }
  else if (s == "batterie_faible")  { dureeScenario = 12; theta0Deg = 2; evts.push_back({5, 'V', 6.8}); }
  else if (s == "ultrasons")    { dureeScenario = 6; theta0Deg = 2; evts.push_back({0, 'D', 120}); evts.push_back({3, 'D', 25}); evts.push_back({4.5, 'D', 8}); }
  else if (s == "virage_puis_avance") { dureeScenario = 14; theta0Deg = 2; C(5, 'l'); C(7, 'f'); C(10, 's'); }
  else if (s == "bouton")       { dureeScenario = 14; theta0Deg = 2; C(4, '4'); evts.push_back({8, 'B', 0}); }
  else { fprintf(stderr, "scenario inconnu : %s\n", s.c_str()); exit(2); }
  std::sort(evts.begin(), evts.end(), [](const Evt &a, const Evt &b) { return a.t < b.t; });
}

int main(int argc, char **argv)
{
  if (argc < 4) { fprintf(stderr, "usage : %s scenario comparaison|realiste sortie.csv\n", argv[0]); return 2; }
  definirScenario(argv[1]);
  // surcharges facultatives des hypothèses physiques (étude de sensibilité)
  if (getenv("SIM_COUPLE")) P::tauStall = atof(getenv("SIM_COUPLE"));
  if (getenv("SIM_ANGLE_SOL")) { P::thetaSol = atof(getenv("SIM_ANGLE_SOL")) * M_PI / 180; if (fabs(theta0Deg) > 30) theta0Deg = theta0Deg > 0 ? atof(getenv("SIM_ANGLE_SOL")) : -atof(getenv("SIM_ANGLE_SOL")); }
  modeRealiste = std::string(argv[2]) == "realiste";
  fcsv = fopen(argv[3], "w");
  fprintf(fcsv, "t,sensG,pwmG,sensD,pwmD,stby,pwm_moy,theta_reel,angle_firmware,x,v,lacet,distance_fw,leds\n");
  th = theta0Deg * M_PI / 180; pinNiveau[B_BOUTON] = 1;
  setup();
  const uint64_t COUT_BOUCLE_US = 200;   // durée d'un tour de loop() hors attentes
  uint64_t nbBoucles = 0, dureeMax = 0, dureeTot = 0;
  while (t_us < (uint64_t)(dureeScenario * 1e6))
  {
    uint64_t t0 = t_us;
    loop();
    avancer(COUT_BOUCLE_US);
    uint64_t dt = t_us - t0;
    nbBoucles++; dureeTot += dt; if (dt > dureeMax && t0 > 3000000) dureeMax = dt;
  }
  fprintf(stderr, "boucles=%llu duree_moy_us=%.0f duree_max_us=%llu\n", (unsigned long long)nbBoucles, (double)dureeTot / nbBoucles, (unsigned long long)dureeMax);
  fclose(fcsv);
  // journal LEDs et série
  std::string base = argv[3];
  FILE *fl = fopen((base + ".leds.txt").c_str(), "w");
  for (auto &e : ledsJournal) fprintf(fl, "%.3f %s\n", e.first, e.second.c_str());
  fclose(fl);
  FILE *fs = fopen((base + ".serie.txt").c_str(), "w");
  for (auto &l : txSerie) fprintf(fs, "%s\n", l.c_str());
  fclose(fs);
  return 0;
}
