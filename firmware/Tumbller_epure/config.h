/*
 * =============================================================================
 *  config.h — Brochage et constantes nommées du firmware Tumbller épuré
 * =============================================================================
 *  SAÉ 3.2 — Jalon 1. Toutes les valeurs numériques du firmware d'origine
 *  (ELEGOO, 2019-10-12) sont regroupées ici, AVEC LEUR VALEUR D'ORIGINE.
 *  Les types (double / float / int) sont ceux du code d'origine : ne pas les
 *  changer, ils conditionnent l'identité bit à bit du calcul d'équilibre (EX1).
 *  Sur Arduino Nano, double = float (32 bits).
 * =============================================================================
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// --------------------------------------------------------------------------
// Brochage (Arduino Nano + carte d'extension ELEGOO)
// --------------------------------------------------------------------------
// D0/D1 : UART matérielle (USB + module Bluetooth BT16, puis ESP32 au jalon 3)
#define PIN_ENCODEUR_GAUCHE   2    // codeur moteur gauche, voie A (INT0)
#define PIN_LEDS              3    // 4 LEDs RVB WS2812
#define PIN_ENCODEUR_DROIT    4    // codeur moteur droit, voie A (PinChange)
#define PIN_PWM_GAUCHE        5    // pont en H voie A : PWM moteur gauche
#define PIN_PWM_DROIT         6    // pont en H voie B : PWM moteur droit
#define PIN_SENS_GAUCHE       7    // pont en H voie A : sens (AIN1)
#define PIN_PONT_ACTIF        8    // pont en H : STBY (HIGH = actif)
#define PIN_BOUTON            10   // bouton poussoir (actif à l'état bas)
#define PIN_US_TRIG           11   // ultrasons : déclenchement
#define PIN_SENS_DROIT        12   // pont en H voie B : sens (BIN1)
#define PIN_TENSION_BATTERIE  A2   // pont diviseur batterie
#define PIN_US_ECHO           A3   // ultrasons : écho
// A4/A5 : bus I2C de la centrale inertielle MPU6050
// Broches libérées par l'épuration : 9 (émetteur IR), A0/A1 (récepteurs IR)

// --------------------------------------------------------------------------
// Asservissement d'équilibre — NE PAS MODIFIER (non-régression EX1)
// --------------------------------------------------------------------------
#define PERIODE_EQUILIBRE_MS  5             // interruption Timer2 : 200 Hz
const float  DT_ECHANTILLON   = 0.005;      // période d'échantillonnage (s)

const double KP_EQUILIBRE     = 55;         // PD d'angle
const double KD_EQUILIBRE     = 0.75;
const double KP_VITESSE       = 10;         // PI de vitesse
const double KI_VITESSE       = 0.26;
const double KD_ROTATION      = 0.5;        // D de rotation (amortissement lacet)
const double ANGLE_ZERO       = 0;          // angle d'équilibre mécanique (°)
const double GYRO_X_ZERO      = 0;          // offset résiduel gyro X (°/s)

const int    DIVISEUR_BOUCLE_VITESSE = 8;   // boucles vitesse/rotation 1 fois sur 8 -> 40 ms
const double FILTRE_VITESSE_ANCIEN   = 0.7; // passe-bas 1er ordre sur la vitesse roues
const double FILTRE_VITESSE_NOUVEAU  = 0.3;
const double DEMI                    = 0.5; // moyenne des deux roues
const int    INTEGRALE_VITESSE_MAX   = 3000;// saturation du terme intégral (anti-emballement)
const int    PWM_MAX                 = 255; // PWM 8 bits

const int    ANGLE_CHUTE_MIN  = -22;        // au-delà : robot considéré tombé (°)
const int    ANGLE_CHUTE_MAX  = 22;

// --------------------------------------------------------------------------
// Centrale inertielle et filtre de Kalman — NE PAS MODIFIER
// --------------------------------------------------------------------------
const float  KALMAN_Q_ANGLE   = 0.001;      // bruit de processus sur l'angle
const float  KALMAN_Q_GYRO    = 0.005;      // bruit de processus sur le biais gyro
const float  KALMAN_R_ANGLE   = 0.5;        // bruit de mesure de l'accéléromètre
const float  KALMAN_C_0       = 1;
const double RAD_VERS_DEG     = 57.3;       // 180/π arrondi (valeur d'origine)
const double GYRO_X_OFFSET_BRUT = 128.1;    // offset gyro X mesuré par ELEGOO (LSB) — à recalibrer par robot
const int    GYRO_LSB_PAR_DEG_S = 131;      // sensibilité MPU6050 en calibre ±250 °/s

// --------------------------------------------------------------------------
// Consignes de déplacement (unité : impulsions codeur par 40 ms)
// Valeurs du pilotage par l'application BLE d'origine.
// --------------------------------------------------------------------------
const int VITESSE_AVANCE   = 80;
const int VITESSE_ROTATION = 80;

// --------------------------------------------------------------------------
// Supervision (démarrage, chute, rebond)
// --------------------------------------------------------------------------
const unsigned long DUREE_DEMARRAGE_MS     = 2000;  // durée de la phase DEMARRAGE (relevage) puis vérification de l'angle
const unsigned long DUREE_ARRET_MIN_MS     = 1000;  // en ARRET : délai avant reprise auto si le robot est remis droit
const unsigned long ANTI_REPETITION_DEMARRAGE_MS = 500;
const unsigned long INSTANT_DEMARRAGE_AUTO_MS    = 2000; // ordre de démarrage automatique après mise sous tension
const unsigned long DUREE_ARRET_INITIAL_MS       = 10;   // moteurs forcés à l'arrêt à la mise sous tension
const uint8_t REBOND_PWM            = 110;  // mode rebond : recul en boucle ouverte
const int     REBOND_ANGLE_REF      = 30;   // durée du recul (ms) = (angle − 30)² / 8
const int     REBOND_DIVISEUR       = 8;

// --------------------------------------------------------------------------
// Capteurs et interfaces
// --------------------------------------------------------------------------
const unsigned long PERIODE_ULTRASONS_MS = 50;    // une mesure de distance toutes les 50 ms
const double US_CM_PAR_MICROSECONDE      = 0.017; // 340 m/s, aller-retour

const unsigned long PERIODE_BATTERIE_MS  = 1000;
const double ADC_REFERENCE_V   = 1.1;            // référence interne
const int    ADC_PLEINE_ECHELLE = 1024;
const double PONT_R_HAUT_KOHM  = 10;             // pont diviseur batterie
const double PONT_R_BAS_KOHM   = 1.5;
const double BATTERIE_OK_V     = 7.8;            // au-dessus : batterie correcte
const double BATTERIE_VIDE_V   = 7.0;            // en dessous : moteurs coupés

const unsigned long ANTI_REBOND_BOUTON_MS = 500;

#define NB_LEDS                4
const int LUMINOSITE_LEDS      = 50;
const unsigned long DEMI_PERIODE_CLIGNOTEMENT_MS = 100;

const long DEBIT_SERIE         = 9600;   // module BT16 d'origine (à revoir pour l'ESP32)
#define TRACE_ANGLE_SERIE      1         // 1 : envoie l'angle sur la liaison série toutes les 100 ms
                                         // ⚠ mettre à 0 quand l'ESP32 occupe l'UART (jalon 3)
const unsigned long PERIODE_TRACE_MS = 100;

#endif
