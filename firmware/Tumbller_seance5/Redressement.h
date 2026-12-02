/*
 * =============================================================================
 *  Redressement.h — SÉANCE 5 / JALON 2 : redressement autonome du Tumbller
 * =============================================================================
 *  Exigence EX2 : posé couché sur le dos, le robot se met debout seul après un
 *  simple ordre (bouton ou message), en 15 s au plus et en 3 tentatives au plus,
 *  puis repasse en mode équilibre. Aucune intervention pendant la manœuvre.
 *
 *  PRINCIPE
 *  Couché d'un côté (angle > 0 = vers l'avant, angle < 0 = vers l'arrière), une
 *  poussée des roues VERS ce côté crée sur le châssis un couple de réaction qui
 *  le relève (c'est ce que fait déjà le PD d'équilibre). Seule, elle ne suffit
 *  pas toujours. On fait donc un BALANCIER : aller-retours des roues
 *  synchronisés sur l'inclinaison mesurée.
 *   - ÉLAN    : on roule dans le sens opposé (le châssis reste plaqué au sol),
 *               le robot prend de la vitesse.
 *   - POUSSÉE : inversion brutale, pleine puissance vers le côté couché. Le
 *               moteur passe d'une rotation inverse à la poussée : couple maximal
 *               et énergie cinétique récupérée -> le châssis se soulève.
 *   - Quand le châssis repart vers le sol (sommet de l'oscillation, détecté sur
 *     le gyroscope), on reprend un élan, plus fort à chaque oscillation :
 *     l'amplitude croît jusqu'à ce que l'angle entre dans la fenêtre de
 *     verrouillage, où le PD d'équilibre reprend la main.
 *
 *  MACHINE À ÉTATS (exécutée DANS l'interruption 5 ms, quelques µs par appel,
 *  aucune attente, aucun Serial : l'ISR n'est jamais bloquée)
 *
 *   ordre 'r' ou bouton (robot couché)
 *        │
 *        ▼
 *     COUCHÉ ── immobile 0,4 s et |angle| ≥ 30° ──► BALANCIER
 *        ▲                                        ┌──────────────────────────┐
 *        │                                        │ ÉLAN (recul, côté opposé)│◄─┐
 *        │ tentative ratée                        │  ≥ 250 ms ET châssis     │  │ sommet :
 *        │ (3 au plus, sinon ÉCHEC)               │  revenu au sol           │  │ le châssis
 *        │                                        │        ▼                 │  │ redescend
 *        │                                        │ POUSSÉE (255 vers le     │──┘
 *        │                                        │  côté couché)            │
 *        │                                        └────────────┬─────────────┘
 *        │                                     |angle| ≤ 25° (verrouillage)
 *        │                                                     ▼
 *        └──── |angle| > 40° ou > 3 s ──────────── TRANSITION : PD d'équilibre,
 *                                                  consigne d'angle ramenée à 0,
 *                                                  boucle de vitesse réactivée
 *                                                  progressivement
 *                                                     │ |angle| ≤ 22°
 *                                                     ▼
 *                                                  ÉQUILIBRE (motion_mode = STANDBY)
 *   Repli : 6 oscillations sans verrouillage, transition ratée ou robot jamais
 *   immobile = tentative ratée. Après 3 tentatives ratées ou 15 s : ÉCHEC,
 *   moteurs coupés, LEDs rouges, on attend un nouvel ordre.
 *
 *  ORDRES
 *   'r' (moniteur série, terminal BLE) ou BOUTON quand le robot est couché
 *        -> lancer le redressement (au jalon 3 : trame radio STANDUP)
 *   'x' ou BOUTON pendant la manœuvre -> annuler (moteurs coupés)
 *   Tout autre ordre de mouvement ('s', 'f'...) ou une batterie faible annule aussi.
 *
 *  LEDs : jaune fixe = couché, en attente d'immobilité ; jaune clignotant
 *  arrière/avant = élan/poussée ; vert = transition ; éteintes = équilibre
 *  retrouvé ; rouge = échec.
 *
 *  JOURNAL SÉRIE (9600 bauds)
 *   - lignes « # ... » : événements (changements d'état, sommets, réussite, échec) ;
 *   - lignes « J;t_ms;etat;angle_deg;gyro_dps;pwm » toutes les 50 ms, depuis
 *     l'ordre jusqu'à 1 s après la fin de la manœuvre.
 *   Copier les lignes « J; » dans un tableur (séparateur « ; ») pour tracer le
 *   chronogramme d'angle d'un relevage réussi et d'un relevage échoué.
 *
 *  RÉGLAGE EXPÉRIMENTAL (paramètres ci-dessous, à ajuster avec le journal)
 *   1. Détection : relever dans le journal l'angle du robot couché (ex. 70°) ;
 *      RED_ANGLE_COUCHE_MIN doit rester nettement en dessous.
 *   2. Amplitude : si le sommet des oscillations ne progresse pas, augmenter
 *      RED_PWM_ELAN_DEBUT / RED_PWM_ELAN_PAS ; si le robot passe par-dessus
 *      et retombe de l'autre côté, les diminuer.
 *   3. Fréquence : RED_DUREE_ELAN_MS (élan plus long = plus de vitesse acquise)
 *      et RED_DUREE_POUSSEE_MAX_MS.
 *   4. Verrouillage : RED_ANGLE_VERROUILLAGE (plus grand = capture plus tôt mais
 *      plus brutale), RED_DUREE_RAMPE_CONSIGNE_MS (0 = PD brut, comme le '5'
 *      d'origine), RED_DUREE_RAMPE_VITESSE_MS.
 *   5. Si la colonne gyro reste bloquée vers ±250 °/s, le gyroscope sature
 *      (calibre ±250 °/s) : l'angle estimé devient faux, réduire la poussée.
 *
 *  MODIFICATIONS DU CODE D'ORIGINE (repérées « ★ SÉANCE 5 ») :
 *   mode.h        : état REDRESSEMENT ajouté à MOTION_MODE
 *   BalanceCar.h  : consigne d'angle et poids de la boucle de vitesse modulables
 *                   par le séquenceur, appel du séquenceur dans l'ISR, pas de
 *                   coupure à ±22° pendant le REDRESSEMENT
 *   Command.h     : bouton = redressement quand le robot est couché ; 'r'/'x'
 *   Tumbller_seance5.ino : #include "Redressement.h", ordres 'r'/'x',
 *                   appel de redressementBoucle() dans loop()
 *  Hors manœuvre, le calcul d'équilibre reste identique à l'original
 *  (consigne d'angle = 0, poids de la boucle de vitesse = 1).
 * =============================================================================
 */
#ifndef REDRESSEMENT_H
#define REDRESSEMENT_H

#include <util/atomic.h>

// =============================================================================
// PARAMÈTRES DE RÉGLAGE
// =============================================================================
#define RED_PERIODE_ISR_MS 5                         // période de balanceCar() (MsTimer2)
#define RED_TICKS(ms) ((uint16_t)((ms) / RED_PERIODE_ISR_MS))

// --- Détection de la position couchée ---
const float    RED_ANGLE_COUCHE_MIN        = 30.0;  // |angle| à partir duquel le robot est couché (°)
const float    RED_GYRO_IMMOBILE           = 15.0;  // |vitesse angulaire| max pour « immobile » (°/s)
const uint16_t RED_DUREE_IMMOBILE_MS       = 400;   // immobilité exigée avant le balancier
const uint16_t RED_ATTENTE_COUCHE_MAX_MS   = 5000;  // jamais immobile -> tentative ratée

// --- Balancier : amplitude ---
const int      RED_PWM_ELAN_DEBUT          = 140;   // PWM de l'élan à la 1re oscillation
const int      RED_PWM_ELAN_PAS            = 30;    // + à chaque oscillation (amplitude croissante)
const int      RED_PWM_POUSSEE             = 255;   // PWM de la poussée
// --- Balancier : fréquence (durées des demi-périodes) ---
const uint16_t RED_DUREE_ELAN_MS           = 250;   // durée minimale de l'élan
const uint16_t RED_DUREE_ELAN_MAX_MS       = 600;   // durée maximale de l'élan
const uint16_t RED_DUREE_POUSSEE_MIN_MS    = 60;    // durée minimale de la poussée
const uint16_t RED_DUREE_POUSSEE_MAX_MS    = 400;   // durée maximale de la poussée
// --- Balancier : seuils de synchronisation sur l'inclinaison ---
const float    RED_MARGE_RETOMBEE          = 10.0;  // « revenu au sol » si |angle| ≥ angle au sol − marge (°)
const float    RED_GYRO_SOMMET             = 10.0;  // le châssis redescend vers le sol : fin de poussée (°/s)
const uint8_t  RED_NB_OSCILLATIONS_MAX     = 6;     // poussées par tentative

// --- Verrouillage et transition vers l'équilibre ---
const float    RED_ANGLE_VERROUILLAGE      = 25.0;  // |angle| sous lequel le PD d'équilibre reprend la main (°)
const uint16_t RED_DUREE_RAMPE_CONSIGNE_MS = 150;   // consigne d'angle : de l'angle de capture à 0
const float    RED_ANGLE_STABLE            = 8.0;   // |angle| sous lequel on réactive la boucle de vitesse (°)
const uint16_t RED_DUREE_RAMPE_VITESSE_MS  = 800;   // réactivation progressive de la boucle de vitesse
const float    RED_ANGLE_ECHEC_TRANSITION  = 40.0;  // dépassé pendant la transition : tentative ratée (°)
const uint16_t RED_DUREE_TRANSITION_MAX_MS = 3000;

// --- Repli (EX2) ---
const uint8_t  RED_NB_TENTATIVES_MAX       = 3;
const uint16_t RED_DUREE_MAX_MS            = 15000; // au-delà : échec

// --- Journal série ---
const uint16_t RED_JOURNAL_PERIODE_MS      = 50;    // une mesure toutes les 50 ms (tient dans 9600 bauds)
const uint16_t RED_JOURNAL_PROLONGATION_MS = 1000;  // mesures encore 1 s après la fin

// =============================================================================
// ÉTAT DU SÉQUENCEUR (écrit dans l'ISR, lu par loop())
// =============================================================================
enum EtatRedressement : uint8_t
{
  RED_INACTIF,     // pas de manœuvre
  RED_COUCHE,      // couché : moteurs à l'arrêt, attente de l'immobilité
  RED_ELAN,        // BALANCIER, demi-période 1 : recul (côté opposé)
  RED_POUSSEE,     // BALANCIER, demi-période 2 : poussée vers le côté couché
  RED_TRANSITION,  // PD d'équilibre, consigne et boucle de vitesse modulées
  RED_ECHEC,       // tentatives épuisées : moteurs coupés, attente d'un ordre
  RED_ARRET_JOURNAL // (journal seulement) manœuvre annulée, robot à l'arrêt
};

// Causes de tentative ratée / d'échec (journal)
enum CauseRedressement : uint8_t
{
  RED_CAUSE_OSCILLATIONS = 1,  // pas de verrouillage après RED_NB_OSCILLATIONS_MAX poussées
  RED_CAUSE_RETOMBE,           // |angle| > RED_ANGLE_ECHEC_TRANSITION pendant la transition
  RED_CAUSE_TRANSITION_LONGUE, // transition non stabilisée
  RED_CAUSE_DUREE,             // durée totale > RED_DUREE_MAX_MS
  RED_CAUSE_PAS_IMMOBILE       // robot jamais immobile en position couchée
};

volatile EtatRedressement red_etat = RED_INACTIF;
volatile bool    red_demande = false;       // ordre de redressement (loop -> ISR)
volatile bool    red_annulation = false;    // ordre d'annulation (loop -> ISR)
volatile uint8_t red_tentative = 0;         // tentative en cours (1..3)
volatile uint8_t red_oscillation = 0;       // poussée en cours dans la tentative

static int8_t   red_cote = 1;               // +1 couché vers l'avant (angle > 0), -1 vers l'arrière
static float    red_angle_sol = 0;          // |angle| mesuré au repos couché
static float    red_sommet = 0;             // plus petit |angle| atteint pendant la poussée
static float    red_angle_capture = 0;      // angle à l'entrée en transition
static uint16_t red_ticks_etat = 0;         // temps passé dans l'état (ticks de 5 ms)
static uint16_t red_ticks_total = 0;        // temps depuis l'ordre (ticks de 5 ms)
static uint16_t red_ticks_immobile = 0;
static uint16_t red_ticks_rampe_vitesse = 0;
static bool     red_rampe_vitesse_active = false;
static uint16_t red_ticks_journal = 0;
static uint16_t red_prolongation = 0;       // ticks de journal restants après la fin

// =============================================================================
// JOURNAL : file circulaire remplie par l'ISR, vidée vers Serial par loop()
// =============================================================================
enum TypeJournal : uint8_t { JR_MESURE, JR_DEBUT, JR_ETAT, JR_SOMMET, JR_RATEE, JR_REUSSITE, JR_ECHEC, JR_ANNULE };

struct EntreeJournal
{
  uint16_t tick;     // instant (ticks de 5 ms depuis l'ordre)
  uint8_t  type;     // TypeJournal
  uint8_t  etat;     // EtatRedressement
  uint8_t  info;     // n° d'oscillation / de tentative / cause
  int16_t  angle10;  // angle en dixièmes de degré
  int16_t  gyro;     // vitesse angulaire (°/s)
  int16_t  pwm;      // commande moteur moyenne (-255..255)
};

#define RED_JOURNAL_TAILLE 8               // puissance de 2 (RAM limitée : 11 octets par ligne)
static EntreeJournal red_journal[RED_JOURNAL_TAILLE];
static volatile uint8_t red_journal_tete = 0;      // écrit par l'ISR
static volatile uint8_t red_journal_queue = 0;     // écrit par loop()
static volatile uint8_t red_journal_perdues = 0;

// Appelé dans l'ISR uniquement
static void redJournaliser(uint8_t type, uint8_t info, float angle)
{
  uint8_t suivant = (red_journal_tete + 1) & (RED_JOURNAL_TAILLE - 1);
  if (suivant == red_journal_queue)          // file pleine : on perd la ligne (signalé)
  {
    if (red_journal_perdues < 255)
      red_journal_perdues++;
    return;
  }
  EntreeJournal &e = red_journal[red_journal_tete];
  e.tick = red_ticks_total;
  e.type = type;
  e.etat = (red_etat == RED_INACTIF && motion_mode == STOP) ? (uint8_t)RED_ARRET_JOURNAL : (uint8_t)red_etat;
  e.info = info;
  e.angle10 = (int16_t)(angle * 10);
  e.gyro = (int16_t)kalmanfilter.Gyro_x;
  e.pwm = (motion_mode == STOP) ? 0 : (int16_t)((pwm_left + pwm_right) / 2);
  __asm__ __volatile__("" ::: "memory");     // la ligne est écrite AVANT d'être publiée
  red_journal_tete = suivant;
}

// =============================================================================
// FONCTIONS INTERNES DU SÉQUENCEUR (contexte ISR)
// =============================================================================
static void redChangerEtat(EtatRedressement nouvel, uint8_t info)
{
  red_etat = nouvel;
  red_ticks_etat = 0;
  redJournaliser(JR_ETAT, info, kalmanfilter_angle);
}

// Remet à zéro la boucle de vitesse (évite qu'elle « se souvienne » du balancier)
static void redReinitialiserBoucleVitesse()
{
  car_speed_integeral = 0;
  speed_filter = 0;
  speed_filter_old = 0;
  speed_control_output = 0;
  rotation_control_output = 0;
  encoder_left_pulse_num_speed = 0;
  encoder_right_pulse_num_speed = 0;
  setting_car_speed = 0;
  setting_turn_speed = 0;
}

// Rend à la boucle d'asservissement ses réglages normaux
static void redRestaurerAsservissement()
{
  redressement_consigne_angle = 0;
  redressement_facteur_vitesse = 1;
}

static void redEntrerCouche()
{
  red_ticks_immobile = 0;
  pwm_left = 0;
  pwm_right = 0;
  redChangerEtat(RED_COUCHE, red_tentative);
}

static void redEntrerTransition()
{
  red_angle_capture = kalmanfilter_angle;
  // le PD part de l'angle de capture (si une rampe de consigne est réglée)...
  redressement_consigne_angle = (RED_DUREE_RAMPE_CONSIGNE_MS > 0) ? red_angle_capture : 0;
  redressement_facteur_vitesse = 0;                  // ... sans boucle de vitesse pour l'instant
  red_rampe_vitesse_active = false;
  red_ticks_rampe_vitesse = 0;
  redReinitialiserBoucleVitesse();
  redChangerEtat(RED_TRANSITION, red_oscillation);
}

static void redEchec(uint8_t cause)
{
  redRestaurerAsservissement();
  motion_mode = STOP;                 // la branche STOP d'origine coupe les moteurs
  red_etat = RED_ECHEC;
  red_prolongation = RED_TICKS(RED_JOURNAL_PROLONGATION_MS);
  redJournaliser(JR_ECHEC, cause, kalmanfilter_angle);
}

static void redTentativeRatee(uint8_t cause)
{
  redJournaliser(JR_RATEE, cause, kalmanfilter_angle);
  redRestaurerAsservissement();
  if (red_tentative >= RED_NB_TENTATIVES_MAX)
  {
    redEchec(cause);
    return;
  }
  red_tentative++;
  redEntrerCouche();
}

static void redReussite()
{
  redRestaurerAsservissement();
  setting_car_speed = 0;
  setting_turn_speed = 0;
  motion_mode = STANDBY;              // retour au mode équilibre normal
  red_etat = RED_INACTIF;
  red_prolongation = RED_TICKS(RED_JOURNAL_PROLONGATION_MS);
  redJournaliser(JR_REUSSITE, red_oscillation, kalmanfilter_angle);
}

// =============================================================================
// SÉQUENCEUR — appelé par balanceCar() toutes les 5 ms, APRÈS le calcul du PID
// et AVANT l'application aux moteurs. En BALANCIER il impose pwm_left/pwm_right ;
// en TRANSITION il laisse le PD piloter et module sa consigne d'angle et le poids
// de la boucle de vitesse.
// =============================================================================
void redressementSequenceur()
{
  float a = kalmanfilter_angle;
  float g = kalmanfilter.Gyro_x;

  // --- Annulation demandée par loop() ('x' ou bouton) ---
  if (red_annulation)
  {
    red_annulation = false;
    if (red_etat != RED_INACTIF && red_etat != RED_ECHEC)
    {
      redRestaurerAsservissement();
      motion_mode = STOP;
      red_prolongation = RED_TICKS(RED_JOURNAL_PROLONGATION_MS);
      redJournaliser(JR_ANNULE, 0, a);
    }
    red_etat = RED_INACTIF;
  }

  // --- Nouvel ordre de redressement (ignoré si une manœuvre est déjà en cours) ---
  if (red_demande && (red_etat == RED_INACTIF || red_etat == RED_ECHEC))
  {
    red_demande = false;
    red_tentative = 1;
    red_oscillation = 0;
    red_ticks_total = 0;
    red_ticks_journal = 0;
    red_prolongation = 0;
    redRestaurerAsservissement();
    redReinitialiserBoucleVitesse();
    motion_mode = REDRESSEMENT;
    red_etat = RED_COUCHE;
    redJournaliser(JR_DEBUT, 0, a);
    if (fabs(a) <= RED_ANGLE_VERROUILLAGE)
      redEntrerTransition();          // déjà presque debout (tenu à la main) : capture directe
    else
      redEntrerCouche();
  }

  red_demande = false;

  // --- Manœuvre interrompue de l'extérieur (autre ordre, batterie faible...) ---
  if (red_etat != RED_INACTIF && red_etat != RED_ECHEC && motion_mode != REDRESSEMENT)
  {
    redRestaurerAsservissement();
    red_etat = RED_INACTIF;
    red_prolongation = RED_TICKS(RED_JOURNAL_PROLONGATION_MS);
    redJournaliser(JR_ANNULE, 0, a);
  }

  // --- Pas de manœuvre : seulement la fin du journal ---
  if (red_etat == RED_INACTIF || red_etat == RED_ECHEC)
  {
    if (red_prolongation > 0)
    {
      red_prolongation--;
      red_ticks_total++;
      if (++red_ticks_journal >= RED_TICKS(RED_JOURNAL_PERIODE_MS))
      {
        red_ticks_journal = 0;
        redJournaliser(JR_MESURE, 0, a);
      }
    }
    return;
  }

  red_ticks_total++;
  red_ticks_etat++;

  // --- EX2 : 15 s au plus ---
  if (red_ticks_total > RED_TICKS(RED_DUREE_MAX_MS))
  {
    redEchec(RED_CAUSE_DUREE);
    return;
  }

  switch (red_etat)
  {
  // ---------------------------------------------------------------------------
  case RED_COUCHE:   // moteurs à l'arrêt, on attend que le robot soit immobile au sol
    pwm_left = 0;
    pwm_right = 0;
    if (fabs(a) <= RED_ANGLE_VERROUILLAGE)
    {
      redEntrerTransition();
      break;
    }
    if (fabs(a) >= RED_ANGLE_COUCHE_MIN && fabs(g) < RED_GYRO_IMMOBILE)
      red_ticks_immobile++;
    else
      red_ticks_immobile = 0;

    if (red_ticks_immobile >= RED_TICKS(RED_DUREE_IMMOBILE_MS))
    {
      red_cote = (a > 0) ? 1 : -1;        // de quel côté est-il couché ?
      red_angle_sol = fabs(a);            // angle de repos, référence du « retour au sol »
      red_oscillation = 0;
      redChangerEtat(RED_ELAN, 0);
    }
    else if (red_ticks_etat >= RED_TICKS(RED_ATTENTE_COUCHE_MAX_MS))
    {
      redTentativeRatee(RED_CAUSE_PAS_IMMOBILE);
    }
    break;

  // ---------------------------------------------------------------------------
  case RED_ELAN:     // BALANCIER 1/2 : on roule à l'opposé du côté couché (élan croissant)
  {
    int pwm = RED_PWM_ELAN_DEBUT + RED_PWM_ELAN_PAS * red_oscillation;
    if (pwm > 255)
      pwm = 255;
    pwm_left = -red_cote * pwm;
    pwm_right = -red_cote * pwm;

    bool auSol = red_cote * a >= red_angle_sol - RED_MARGE_RETOMBEE;
    if ((red_ticks_etat >= RED_TICKS(RED_DUREE_ELAN_MS) && auSol) ||
        red_ticks_etat >= RED_TICKS(RED_DUREE_ELAN_MAX_MS))
    {
      if (red_oscillation >= RED_NB_OSCILLATIONS_MAX)
      {
        redTentativeRatee(RED_CAUSE_OSCILLATIONS);
        break;
      }
      red_oscillation++;
      red_sommet = red_cote * a;
      redChangerEtat(RED_POUSSEE, red_oscillation);
    }
    break;
  }

  // ---------------------------------------------------------------------------
  case RED_POUSSEE:  // BALANCIER 2/2 : pleine puissance vers le côté couché, le châssis monte
    pwm_left = red_cote * RED_PWM_POUSSEE;
    pwm_right = red_cote * RED_PWM_POUSSEE;
    if (red_cote * a < red_sommet)
      red_sommet = red_cote * a;

    if (red_cote * a <= RED_ANGLE_VERROUILLAGE)            // assez haut : verrouillage
    {
      redJournaliser(JR_SOMMET, red_oscillation, red_sommet);
      redEntrerTransition();
    }
    else if ((red_ticks_etat >= RED_TICKS(RED_DUREE_POUSSEE_MIN_MS) && red_cote * g > RED_GYRO_SOMMET) ||
             red_ticks_etat >= RED_TICKS(RED_DUREE_POUSSEE_MAX_MS))
    {
      // sommet passé (le châssis redescend) : nouvel élan, plus fort
      redJournaliser(JR_SOMMET, red_oscillation, red_sommet);
      redChangerEtat(RED_ELAN, red_oscillation);
    }
    break;

  // ---------------------------------------------------------------------------
  case RED_TRANSITION: // le PD d'équilibre pilote (pwm calculés par balanceCar)
  {
    if (fabs(a) > RED_ANGLE_ECHEC_TRANSITION)
    {
      redTentativeRatee(RED_CAUSE_RETOMBE);
      break;
    }
    if (red_ticks_etat > RED_TICKS(RED_DUREE_TRANSITION_MAX_MS))
    {
      redTentativeRatee(RED_CAUSE_TRANSITION_LONGUE);
      break;
    }

    // 1) consigne d'angle ramenée linéairement de l'angle de capture à 0
    uint16_t nRampe = RED_TICKS(RED_DUREE_RAMPE_CONSIGNE_MS);
    if (red_ticks_etat < nRampe)
      redressement_consigne_angle = red_angle_capture * (1.0 - (double)red_ticks_etat / nRampe);
    else
      redressement_consigne_angle = 0;

    // 2) une fois stabilisé près de la verticale : boucle de vitesse réactivée progressivement
    if (!red_rampe_vitesse_active)
    {
      if (red_ticks_etat >= nRampe && fabs(a) <= RED_ANGLE_STABLE)
      {
        red_rampe_vitesse_active = true;
        red_ticks_rampe_vitesse = 0;
        redReinitialiserBoucleVitesse();    // la boucle de vitesse repart de zéro
      }
    }
    else
    {
      uint16_t nVitesse = RED_TICKS(RED_DUREE_RAMPE_VITESSE_MS);
      red_ticks_rampe_vitesse++;
      if (red_ticks_rampe_vitesse < nVitesse)
      {
        redressement_facteur_vitesse = (double)red_ticks_rampe_vitesse / nVitesse;
      }
      else if (balance_angle_min <= a && a <= balance_angle_max)
      {
        redReussite();                      // 3) équilibre verrouillé
      }
    }
    break;
  }

  default:
    break;
  }

  // --- Mesure périodique pour le journal ---
  if (++red_ticks_journal >= RED_TICKS(RED_JOURNAL_PERIODE_MS))
  {
    red_ticks_journal = 0;
    redJournaliser(JR_MESURE, 0, a);
  }
}

// =============================================================================
// INTERFACE AVEC LA BOUCLE PRINCIPALE (contexte loop())
// =============================================================================
void redressementDemander() { red_demande = true; }
void redressementAnnuler()  { red_annulation = true; }

bool redressementActif()
{
  uint8_t e = red_etat;
  return e == RED_COUCHE || e == RED_ELAN || e == RED_POUSSEE || e == RED_TRANSITION;
}

bool redressementRobotCouche()
{
  return fabs(kalmanfilter_angle) >= RED_ANGLE_COUCHE_MIN;
}

// Vrai tant que le journal de redressement occupe la liaison série
bool redressementJournalEnCours()
{
  return redressementActif() || red_prolongation > 0 || red_journal_queue != red_journal_tete;
}

static const __FlashStringHelper *redNomEtat(uint8_t e)
{
  switch (e)
  {
  case RED_COUCHE:     return F("COUCHE");
  case RED_ELAN:       return F("ELAN");
  case RED_POUSSEE:    return F("POUSSEE");
  case RED_TRANSITION: return F("TRANSITION");
  case RED_ECHEC:      return F("ECHEC");
  case RED_ARRET_JOURNAL: return F("ARRET");
  default:             return F("EQUILIBRE");
  }
}

static const __FlashStringHelper *redNomCause(uint8_t c)
{
  switch (c)
  {
  case RED_CAUSE_OSCILLATIONS:      return F("pas de verrouillage apres les oscillations");
  case RED_CAUSE_RETOMBE:           return F("retombe pendant la transition");
  case RED_CAUSE_TRANSITION_LONGUE: return F("transition trop longue");
  case RED_CAUSE_DUREE:             return F("duree maximale depassee");
  case RED_CAUSE_PAS_IMMOBILE:      return F("robot jamais immobile");
  default:                          return F("?");
  }
}

static void redImprimerDixiemes(int16_t v)
{
  if (v < 0)
  {
    Serial.print('-');
    v = -v;
  }
  Serial.print(v / 10);
  Serial.print('.');
  Serial.print(v % 10);
}

static void redImprimerTemps(uint16_t tick)
{
  Serial.print(F("# "));
  Serial.print((unsigned long)tick * RED_PERIODE_ISR_MS);
  Serial.print(F(" ms : "));
}

static void redImprimerBatterie();   // défini plus bas

static void redImprimer(const EntreeJournal &e)
{
  switch (e.type)
  {
  case JR_MESURE:
    Serial.print(F("J;"));
    Serial.print((unsigned long)e.tick * RED_PERIODE_ISR_MS);
    Serial.print(';');
    Serial.print(redNomEtat(e.etat));
    Serial.print(';');
    redImprimerDixiemes(e.angle10);
    Serial.print(';');
    Serial.print(e.gyro);
    Serial.print(';');
    Serial.println(e.pwm);
    break;
  case JR_DEBUT:
    Serial.println();
    Serial.print(F("# ===== REDRESSEMENT : ordre recu, angle "));
    redImprimerDixiemes(e.angle10);
    Serial.println(F(" deg ====="));
    redImprimerBatterie();
    Serial.println(F("J;t_ms;etat;angle_deg;gyro_dps;pwm"));
    break;
  case JR_ETAT:
    redImprimerTemps(e.tick);
    Serial.print(F("-> "));
    Serial.print(redNomEtat(e.etat));
    if (e.etat == RED_COUCHE)
    {
      Serial.print(F(" (tentative "));
      Serial.print(e.info);
      Serial.print('/');
      Serial.print(RED_NB_TENTATIVES_MAX);
      Serial.print(')');
    }
    else if (e.etat == RED_POUSSEE)
    {
      Serial.print(F(" (oscillation "));
      Serial.print(e.info);
      Serial.print(')');
    }
    else if (e.etat == RED_TRANSITION)
    {
      Serial.print(F(" (capture a "));
      redImprimerDixiemes(e.angle10);
      Serial.print(F(" deg)"));
    }
    Serial.println();
    break;
  case JR_SOMMET:
    redImprimerTemps(e.tick);
    Serial.print(F("sommet de l'oscillation "));
    Serial.print(e.info);
    Serial.print(F(" = "));
    redImprimerDixiemes(e.angle10);
    Serial.println(F(" deg"));
    break;
  case JR_RATEE:
    redImprimerTemps(e.tick);
    Serial.print(F("tentative ratee : "));
    Serial.println(redNomCause(e.info));
    break;
  case JR_REUSSITE:
    redImprimerTemps(e.tick);
    Serial.print(F("REUSSITE, equilibre retrouve (tentative "));
    Serial.print(red_tentative);
    Serial.print(F(", "));
    Serial.print(e.info);
    Serial.println(F(" oscillations)"));
    rgb.lightOff();
    break;
  case JR_ECHEC:
    redImprimerTemps(e.tick);
    Serial.print(F("ECHEC : "));
    Serial.print(redNomCause(e.info));
    Serial.println(F(" -> moteurs coupes, nouvel ordre attendu"));
    rgb.brightRedColor();
    break;
  case JR_ANNULE:
    redImprimerTemps(e.tick);
    Serial.println(F("ANNULE (autre ordre, bouton ou batterie faible)"));
    break;
  }

  // LEDs selon l'état
  if (e.type == JR_ETAT)
  {
    switch (e.etat)
    {
    case RED_COUCHE:     rgb.brightYellowColor(); break;
    case RED_ELAN:       rgb.flashYellowColorback(); break;
    case RED_POUSSEE:    rgb.flashYellowColorFront(); break;
    case RED_TRANSITION: rgb.brightGreenColor(); break;
    default: break;
    }
  }
}

// Tension batterie (même calcul que voltage.h : pont 10 k / 1,5 k, référence 1,1 V)
static double redTensionBatterie()
{
  return (analogRead(VOL_MEASURE_PIN) * 1.1 / 1024) * ((10 + 1.5) / 1.5);
}

static void redImprimerBatterie()
{
  double v = redTensionBatterie();
  Serial.print(F("# batterie "));
  Serial.print(v);
  if (v < 7.0)
    Serial.println(F(" V : TROP FAIBLE -> moteurs coupes par le code d'origine, RECHARGER"));
  else if (v < 7.8)
    Serial.println(F(" V : faible (LEDs rouges), redressement difficile"));
  else
    Serial.println(F(" V : OK"));
}

// À appeler à chaque tour de loop() : vide le journal vers la liaison série
// et met à jour les LEDs. Ne touche pas aux moteurs.
void redressementBoucle()
{
  // Diagnostic : tension batterie toutes les 5 s (hors manœuvre)
  static unsigned long derniereTension = 0;
  if (millis() > 1500 && millis() - derniereTension > 5000 && !redressementJournalEnCours())
  {
    derniereTension = millis();
    redImprimerBatterie();
  }

  while (red_journal_queue != red_journal_tete)
  {
    EntreeJournal e;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)       // copie atomique (l'ISR écrit dans la file)
    {
      e = red_journal[red_journal_queue];
      red_journal_queue = (red_journal_queue + 1) & (RED_JOURNAL_TAILLE - 1);
    }
    redImprimer(e);
  }
  if (red_journal_perdues)
  {
    Serial.print(F("# "));
    Serial.print(red_journal_perdues);
    Serial.println(F(" ligne(s) de journal perdue(s)"));
    red_journal_perdues = 0;
  }
}

#endif
