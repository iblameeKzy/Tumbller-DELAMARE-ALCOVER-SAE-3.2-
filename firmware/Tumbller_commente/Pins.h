/*
 * =============================================================================
 *  Pins.h — Affectation des broches de l'Arduino Nano (carte d'extension ELEGOO)
 * =============================================================================
 *  Rôle : table unique de toutes les broches utilisées par le firmware.
 *  Légende épuration :  [GARDER]  utile à la mission SAÉ 3.2
 *                       [SUPPRIMER] fonction non retenue
 *                       [ADAPTER]  à conserver mais à modifier
 *
 *  ATTENTION UART : D0 (RX) / D1 (TX) ne figurent pas ici mais sont utilisées
 *  par le module Bluetooth BT16 ET par l'USB du Nano (même UART matérielle).
 *  Au jalon 3, c'est l'ESP32 qui prendra cette UART -> débrancher le BT16.
 * =============================================================================
 */
#ifndef Pins_h
#define Pins_h

#define VOL_MEASURE_PIN A2       // [GARDER] entrée analogique : tension batterie via pont diviseur 10k / 1,5k
#define ECHO_PIN A3              // [GARDER] ultrasons : retour d'écho (mesuré par interruption PinChange)
#define TRIG_PIN 11              // [GARDER] ultrasons : impulsion de déclenchement 10 µs
#define RECV_PIN 9               // [SUPPRIMER] récepteur télécommande IR — jamais utilisé dans ce code (et même broche que IR_SEND_PIN !)
#define NUMPIXELS 4              // [GARDER] nombre de LEDs RVB adressables (WS2812 / NeoPixel)
#define RGB_PIN 3                // [GARDER] donnée série des LEDs RVB
#define AIN1 7                   // [GARDER] pont en H voie A (moteur GAUCHE) : sens de rotation
#define PWMA_LEFT 5              // [GARDER] pont en H voie A : PWM moteur gauche (Timer0, ~980 Hz)
#define BIN1 12                  // [GARDER] pont en H voie B (moteur DROIT) : sens de rotation
#define PWMB_RIGHT 6             // [GARDER] pont en H voie B : PWM moteur droit (Timer0, ~980 Hz)
#define STBY_PIN 8               // [GARDER] validation du pont en H (HIGH = actif, LOW = moteurs coupés)
#define ENCODER_LEFT_A_PIN 2     // [GARDER] codeur moteur gauche, voie A -> INT0 (interruption externe)
#define ENCODER_RIGHT_A_PIN 4    // [GARDER] codeur moteur droit, voie A -> interruption PinChange
#define IR_SEND_PIN 9            // [SUPPRIMER] émetteur IR 38 kHz des capteurs d'obstacles latéraux
#define LEFT_RECEIVE_PIN A0      // [SUPPRIMER] récepteur IR latéral gauche (évitement / suivi)
#define RIGHT_RECEIVE_PIN A1     // [SUPPRIMER] récepteur IR latéral droit (évitement / suivi)
#define KEY_MODE 10              // [GARDER] bouton poussoir (servira d'ordre de démarrage / redressement)
#endif
