/*
 * =============================================================================
 *  commandes.h — Sources d'ordres : bouton poussoir + liaison série
 * =============================================================================
 *  Un ordre = un caractère (protocole de l'application ELEGOO BLE Tool, conservé
 *  pour pouvoir rejouer les essais d'origine avec l'application) :
 *    's' équilibre sur place   'f' avancer   'b' reculer
 *    'l' tourner à gauche      'i' tourner à droite
 *    '4' rebond (se coucher)   '5' démarrage / relevage
 *  Tous les autres caractères sont IGNORÉS (suivi, évitement, LEDs supprimés).
 *  Bouton : un appui = ordre '5' (démarrage / relevage).
 *
 *  Jalon 3 : ce module sera remplacé par la réception des trames de l'ESP32
 *  (octet de synchro + commande + vitesse + CRC8). Le reste du programme ne
 *  verra pas la différence : il reçoit toujours un ordre via commandesLire().
 * =============================================================================
 */
#ifndef COMMANDES_H
#define COMMANDES_H

void commandesInit();
char commandesLire();   // renvoie l'ordre reçu, ou '\0' s'il n'y en a pas

#endif
