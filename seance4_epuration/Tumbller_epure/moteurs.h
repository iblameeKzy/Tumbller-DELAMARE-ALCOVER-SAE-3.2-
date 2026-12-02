/*
 * =============================================================================
 *  moteurs.h — Pont en H (2 moteurs CC) et codeurs incrémentaux
 * =============================================================================
 *  Pont en H piloté par : 1 broche de sens + 1 PWM par moteur, + STBY commun.
 *  PWM sur D5/D6 = Timer0 (~980 Hz). Signe de la commande = sens de rotation.
 *  Codeurs : seule la voie A est lue (chaque front) ; le sens n'est PAS mesuré,
 *  il est déduit du signe de la commande (cf. equilibre.cpp).
 * =============================================================================
 */
#ifndef MOTEURS_H
#define MOTEURS_H

#include <Arduino.h>

// Impulsions codeurs depuis la dernière lecture (incrémentées sous interruption)
extern volatile unsigned long g_impulsionsGauche;
extern volatile unsigned long g_impulsionsDroite;

void moteursInit();                       // broches du pont en H, moteurs arrêtés
void moteursCodeursDemarrer();            // active les interruptions des codeurs
void moteursArreter();                    // PWM = 0, pont actif (ex carStop)
void moteursAvancerBoucleOuverte(uint8_t pwm); // sans équilibre (ex carForward) — réservé au redressement (jalon 2)
void moteursReculerBoucleOuverte(uint8_t pwm); // sans équilibre (ex carBack) — mode rebond
void moteursAppliquer(double pwmGauche, double pwmDroite); // commande signée −255..+255
void pontActiver(bool actif);             // STBY : HIGH = pont actif

#endif
