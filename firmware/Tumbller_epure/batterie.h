/*
 * =============================================================================
 *  batterie.h — Surveillance de la tension batterie (sûreté)
 * =============================================================================
 *  Une mesure par seconde : Vbat = N × 1,1 / 1024 × (10 + 1,5) / 1,5
 *  > 7,8 V : OK   |  7,0..7,8 V : alerte (LED rouge clignotante à l'arrêt)
 *  < 7,0 V : ARRET + pont en H désactivé (STBY = LOW)
 *  ⚠ Seuils d'un pack 2S (2 × 18650, 7,4 V) — à confirmer par mesure (séance 2).
 *  ⚠ Anomalie d'origine conservée : en ARRET, l'ISR rappelle moteursArreter()
 *    qui remet STBY à HIGH ; la coupure du pont n'est donc effective que
 *    jusqu'à la tick suivante (les PWM restent à 0, donc sans danger).
 * =============================================================================
 */
#ifndef BATTERIE_H
#define BATTERIE_H

void batterieInit();         // référence ADC interne 1,1 V
void batterieSurveiller();   // à appeler à chaque tour de loop()
double batterieTension();    // dernière tension mesurée (V)

#endif
