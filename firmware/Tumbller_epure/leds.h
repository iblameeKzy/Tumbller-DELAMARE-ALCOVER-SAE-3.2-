/*
 * =============================================================================
 *  leds.h — Signalisation d'état par les 4 LEDs RVB (WS2812)
 * =============================================================================
 *  Clignotement NON bloquant : ledsClignoter() est appelée à chaque tour de
 *  loop() et alterne deux jeux de couleurs (« allumé » / « éteint »).
 *  Les 6 animations bloquantes d'origine et la table gamma ont été supprimées.
 *
 *  Code couleur conservé :
 *    éteint          : équilibre normal
 *    rouge fixe      : robot tombé / arrêt (rebond)
 *    rouge clignotant: batterie faible
 *    bleu clignotant : ordre de déplacement en cours (côté = direction)
 *  Disposition : LEDs 0-1 arrière, 2-3 avant, 1-2 gauche, 0-3 droite.
 * =============================================================================
 */
#ifndef LEDS_H
#define LEDS_H

#include <Arduino.h>

void ledsInit();
void ledsClignoter(unsigned long demiPeriodeMs);
void ledsEteindre();
void ledsRougeFixe();
void ledsRougeClignotant();
void ledsBleuAvant();
void ledsBleuArriere();
void ledsBleuGauche();
void ledsBleuDroite();

#endif
