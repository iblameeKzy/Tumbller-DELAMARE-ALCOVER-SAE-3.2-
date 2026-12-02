/*
 * =============================================================================
 *  ultrasons.h — Capteur de distance à ultrasons (face avant)
 * =============================================================================
 *  Mesure non bloquante : une impulsion TRIG de 10 µs toutes les 50 ms, la
 *  durée de l'écho est mesurée par interruption (front montant puis descendant).
 *  Capteur du robot MAÎTRE (détection d'obstacle, jalon 3).
 *  Limite connue (A9) : pas de timeout ; sans écho, g_distanceCm garde l'ancienne
 *  valeur. À traiter dans l'analyse des limites (capteur masqué).
 * =============================================================================
 */
#ifndef ULTRASONS_H
#define ULTRASONS_H

#include <Arduino.h>

extern volatile double g_distanceCm;   // dernière distance mesurée (cm)

void ultrasonsInit();
void ultrasonsDeclencher();   // à appeler à chaque tour de loop() ; ne déclenche que toutes les 50 ms

#endif
