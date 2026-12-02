/*
 * =============================================================================
 *  interruptions.h — Interruptions « PinChange » sur n'importe quelle broche
 * =============================================================================
 *  La bibliothèque PinChangeInt.h est « tout en en-tête » : elle définit des
 *  variables et des vecteurs d'interruption. Elle ne peut donc être incluse
 *  que dans UN SEUL fichier .cpp (interruptions.cpp). Les autres modules
 *  passent par cette fonction.
 *  Utilisée pour : codeur droit (D4), bouton (D10), écho ultrasons (A3).
 * =============================================================================
 */
#ifndef INTERRUPTIONS_H
#define INTERRUPTIONS_H

#include <Arduino.h>

// mode : RISING, FALLING ou CHANGE
void interruptionBrocheAttacher(uint8_t broche, void (*fonction)(void), int mode);

#endif
