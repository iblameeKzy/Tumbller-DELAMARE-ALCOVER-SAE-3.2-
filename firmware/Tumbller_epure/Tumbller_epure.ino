/*
 * =============================================================================
 *  Tumbller_epure.ino — Firmware épuré du robot ELEGOO Tumbller (SAÉ 3.2, jalon 1)
 * =============================================================================
 *  Base : firmware ELEGOO Tumbller V1.1 du 2019-10-12.
 *  Conservé  : équilibre (ISR 5 ms, Kalman, PD/PI/D — calcul identique bit à bit),
 *              ultrasons, batterie, bouton, LEDs d'état, démarrage/relevage
 *              (START), rebond ('4'), ordres s/f/b/l/i/4/5 par liaison série.
 *  Supprimé  : capteurs IR latéraux, modes suivi / suivi inversé / évitement,
 *              animations LED, réglage de luminosité, code mort.
 *  Corrigé   : A2 (démarrage auto « == 2000 »), A3 (consignes de rotation non
 *              remises à 0), A5 (variables partagées avec les ISR en volatile).
 *
 *  Modules :
 *    config.h        brochage + constantes nommées
 *    etat.h          état de mouvement partagé
 *    equilibre.*     ISR 5 ms d'équilibre       ★ intouchable ★
 *    filtre_kalman.* estimation de l'angle
 *    moteurs.*       pont en H + codeurs
 *    ultrasons.*     distance frontale
 *    batterie.*      surveillance tension
 *    leds.*          signalisation d'état
 *    commandes.*     bouton + liaison série (-> trames ESP32 au jalon 3)
 *    supervision.*   exécution des ordres, états ARRET/DEMARRAGE/EQUILIBRE...
 *    interruptions.* accès unique à la bibliothèque PinChangeInt
 *  Bibliothèques embarquées (non modifiées) : MPU6050, I2Cdev, MsTimer2,
 *    PinChangeInt, Adafruit_NeoPixel.
 *
 *  Compilation : Arduino IDE, carte « Arduino Nano », processeur ATmega328P
 *  (Old Bootloader selon le Nano). Ouvrir CE dossier (le nom du dossier doit
 *  être celui du .ino).
 * =============================================================================
 */
#include "config.h"
#include "etat.h"
#include "equilibre.h"
#include "ultrasons.h"
#include "batterie.h"
#include "leds.h"
#include "commandes.h"
#include "supervision.h"

void setup()
{
  Serial.begin(DEBIT_SERIE);
  ultrasonsInit();
  commandesInit();
  ledsInit();
  batterieInit();
  supervisionInit();
  equilibreInit();          // EN DERNIER : lance l'interruption 5 ms
}

void loop()
{
  // 1) Entrées : ordre interne (démarrage auto), bouton, liaison série
  char ordre = supervisionOrdreEnAttente();
  char recu = commandesLire();
  if (recu != '\0')
  {
    ordre = recu;
  }

  // 2) Décision
  supervisionExecuter(ordre);

  // 3) Capteurs lents et sûreté
  ultrasonsDeclencher();
  batterieSurveiller();

  // 4) Consignes pour l'asservissement
  supervisionMettreAJour();

  // 5) Sorties
  ledsClignoter(DEMI_PERIODE_CLIGNOTEMENT_MS);

#if TRACE_ANGLE_SERIE
  static unsigned long derniereTraceMs = 0;
  if (millis() - derniereTraceMs > PERIODE_TRACE_MS)
  {
    derniereTraceMs = millis();
    Serial.println(g_angle);
  }
#endif

  // 6) Séquence de mise sous tension
  supervisionSequenceDemarrage();
}
