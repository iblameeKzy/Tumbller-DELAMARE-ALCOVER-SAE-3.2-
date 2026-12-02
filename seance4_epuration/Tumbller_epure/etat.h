/*
 * =============================================================================
 *  etat.h — État de mouvement partagé entre la supervision (loop) et l'ISR
 * =============================================================================
 *  Correspondance avec le code d'origine (enum MOTION_MODE de mode.h) :
 *    EQUILIBRE = STANDBY      AVANCER = FORWARD      RECULER = BACKWARD
 *    TOURNER_GAUCHE = TURNLEFT  TOURNER_DROITE = TURNRIGHT
 *    ARRET = STOP             DEMARRAGE = START
 *  L'enum FUNCTION_MODE (suivi, évitement...) a disparu avec ces modes.
 * =============================================================================
 */
#ifndef ETAT_H
#define ETAT_H

#include <Arduino.h>

enum Mouvement : uint8_t
{
  EQUILIBRE,        // équilibre sur place
  AVANCER,
  RECULER,
  TOURNER_GAUCHE,
  TOURNER_DROITE,
  ARRET,            // moteurs coupés (chute, batterie vide, rebond)
  DEMARRAGE,        // relevage : régulation appliquée même hors ±22° pendant 2 s
};

// Écrit par la supervision ET par l'ISR (chute détectée) -> volatile.
extern volatile Mouvement g_mouvement;

#endif
