/*
 * =============================================================================
 *  equilibre.h — Asservissement d'équilibre (interruption 5 ms)   ★ INTOUCHABLE ★
 * =============================================================================
 *  Toutes les 5 ms (MsTimer2) :
 *    centrale inertielle -> Kalman -> PD d'angle
 *    + PI de vitesse et D de rotation (1 fois sur 8 = 40 ms)
 *    -> PWM des deux moteurs, avec arrêt si |angle| > 22°.
 *  Calcul identique bit à bit au firmware d'origine (vérifié en simulation).
 *
 *  Le reste du programme n'agit sur l'équilibre QUE par :
 *    g_mouvement, g_consigneVitesse, g_consigneRotation,
 *    g_integraleVitesse (remise à 0) et g_inhiberArretISR.
 *  Ne jamais ajouter dans l'ISR : Serial, delay, calcul de trame, attente.
 * =============================================================================
 */
#ifndef EQUILIBRE_H
#define EQUILIBRE_H

#include <Arduino.h>

extern volatile float  g_angle;            // angle filtré (°), mis à jour toutes les 5 ms
extern volatile int    g_consigneVitesse;  // consigne d'avance (>0 avant), impulsions / 40 ms
extern volatile int    g_consigneRotation; // consigne de rotation (>0 gauche)
extern volatile double g_integraleVitesse; // terme intégral du PI de vitesse
// Vrai quand le dernier ordre est le mode rebond : l'ISR ne force pas alors
// l'arrêt des moteurs en ARRET (la supervision pilote le recul en boucle ouverte).
// Remplace l'ancien test caché « key_flag != '4' ».
extern volatile bool   g_inhiberArretISR;

void equilibreInit();   // moteurs, I2C, MPU6050, codeurs, puis démarrage de l'ISR 5 ms

#endif
