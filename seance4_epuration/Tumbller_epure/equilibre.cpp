/*
 * equilibre.cpp — voir equilibre.h. Calcul repris À L'IDENTIQUE de
 * BalanceCar.h::balanceCar() (seuls les noms et les constantes nommées changent).
 */
#include "equilibre.h"
#include "config.h"
#include "etat.h"
#include "moteurs.h"
#include "filtre_kalman.h"
#include "MsTimer2.h"
#include "MPU6050.h"
#include "Wire.h"

volatile float  g_angle = 0;
volatile int    g_consigneVitesse = 0;
volatile int    g_consigneRotation = 0;
volatile double g_integraleVitesse = 0;
volatile bool   g_inhiberArretISR = false;

static MPU6050 s_mpu;                  // centrale inertielle (I2C, adresse 0x68)
static FiltreKalman s_kalman;

static int    s_impulsionsCumulGauche = 0;  // impulsions signées cumulées sur 40 ms
static int    s_impulsionsCumulDroite = 0;
static int    s_compteurBoucleLente = 0;    // 0..7
static double s_vitesseFiltree = 0;
static double s_vitesseFiltreePrec = 0;
static double s_sortieVitesse = 0;          // sortie du PI de vitesse
static double s_sortieRotation = 0;         // sortie du D de rotation
static double s_pwmGauche = 0;              // commande moteur, −255..+255
static double s_pwmDroite = 0;

// ---------------------------------------------------------------------------
// ISR 5 ms
// ---------------------------------------------------------------------------
static void equilibreISR()
{
  // Réautorise les interruptions : l'I2C (Wire) et les codeurs en ont besoin
  // pendant ce calcul (~2 ms).
  sei();

  // 1) Codeurs : sens déduit du signe de la dernière commande
  s_impulsionsCumulGauche += s_pwmGauche < 0 ? -g_impulsionsGauche : g_impulsionsGauche;
  s_impulsionsCumulDroite += s_pwmDroite < 0 ? -g_impulsionsDroite : g_impulsionsDroite;
  g_impulsionsGauche = 0;
  g_impulsionsDroite = 0;

  // 2) Centrale inertielle + Kalman
  int16_t ax, ay, az, gx, gy, gz;
  s_mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  s_kalman.mettreAJour(ax, ay, az, gx, gz);
  float angle = s_kalman.angle;
  g_angle = angle;

  // 3) PD d'angle
  double sortieEquilibre = KP_EQUILIBRE * (angle - ANGLE_ZERO) + KD_EQUILIBRE * (s_kalman.gyroX - GYRO_X_ZERO);

  // 4) PI de vitesse et D de rotation, toutes les 40 ms
  s_compteurBoucleLente++;
  if (s_compteurBoucleLente >= DIVISEUR_BOUCLE_VITESSE)
  {
    s_compteurBoucleLente = 0;
    double vitesseRoues = (s_impulsionsCumulGauche + s_impulsionsCumulDroite) * DEMI;
    s_impulsionsCumulGauche = 0;
    s_impulsionsCumulDroite = 0;
    s_vitesseFiltree = s_vitesseFiltreePrec * FILTRE_VITESSE_ANCIEN + vitesseRoues * FILTRE_VITESSE_NOUVEAU;
    s_vitesseFiltreePrec = s_vitesseFiltree;
    g_integraleVitesse += s_vitesseFiltree;
    g_integraleVitesse += -g_consigneVitesse;
    g_integraleVitesse = constrain(g_integraleVitesse, -INTEGRALE_VITESSE_MAX, INTEGRALE_VITESSE_MAX);
    s_sortieVitesse = -KP_VITESSE * s_vitesseFiltree - KI_VITESSE * g_integraleVitesse;
    s_sortieRotation = g_consigneRotation + KD_ROTATION * s_kalman.gyroZ;
  }

  // 5) Mélange (rotation en différentiel) et saturation
  s_pwmGauche = sortieEquilibre - s_sortieVitesse - s_sortieRotation;
  s_pwmDroite = sortieEquilibre - s_sortieVitesse + s_sortieRotation;
  s_pwmGauche = constrain(s_pwmGauche, -PWM_MAX, PWM_MAX);
  s_pwmDroite = constrain(s_pwmDroite, -PWM_MAX, PWM_MAX);

  // 6) Sécurité chute (sauf pendant DEMARRAGE, où l'on veut justement relever le robot)
  if (g_mouvement != DEMARRAGE && g_mouvement != ARRET && (angle < ANGLE_CHUTE_MIN || ANGLE_CHUTE_MAX < angle))
  {
    g_mouvement = ARRET;
    moteursArreter();
  }

  // 7) Application
  if (g_mouvement == ARRET)
  {
    g_integraleVitesse = 0;
    g_consigneVitesse = 0;
    s_pwmGauche = 0;
    s_pwmDroite = 0;
    if (!g_inhiberArretISR)
    {
      moteursArreter();
    }
  }
  else
  {
    moteursAppliquer(s_pwmGauche, s_pwmDroite);
  }
}

void equilibreInit()
{
  moteursInit();
  Wire.begin();
  s_mpu.initialize();          // calibres par défaut : ±2 g, ±250 °/s
  moteursCodeursDemarrer();
  MsTimer2::set(PERIODE_EQUILIBRE_MS, equilibreISR);
  MsTimer2::start();           // à partir d'ici l'ISR tourne en permanence
}
