/*
 * =============================================================================
 *  supervision.h — Exécution des ordres et machine d'états de mouvement
 * =============================================================================
 *  Tourne dans loop() (jamais dans l'ISR). Traduit les ordres en état de
 *  mouvement et en consignes pour l'asservissement.
 *
 *         ordre '5' / mise sous tension          |angle| ≤ 22° après 2 s
 *   ARRET ───────────────────────────► DEMARRAGE ─────────────────────► EQUILIBRE
 *     ▲  ◄──────────── sinon ───────────────┘                         │  ▲
 *     │                                                     'f','b',  │  │ 's'
 *     │  |angle| > 22° (ISR) ou batterie vide               'l','i'   ▼  │
 *     └──────────────────────────────────────────── AVANCER / RECULER / TOURNER
 *   En ARRET depuis plus de 1 s : si le robot est remis droit -> EQUILIBRE.
 *   Ordre '4' (rebond) : recul bref en boucle ouverte pour se coucher, puis ARRET.
 *
 *  C'est ici que s'ajouteront le redressement autonome (jalon 2) et la
 *  mission maître / suiveur avec son arrêt sécurisé (jalon 3).
 * =============================================================================
 */
#ifndef SUPERVISION_H
#define SUPERVISION_H

void supervisionInit();
void supervisionExecuter(char ordre);   // '\0' = aucun ordre
void supervisionMettreAJour();          // à appeler à chaque tour de loop()
void supervisionSequenceDemarrage();    // arrêt forcé au boot puis ordre '5' automatique à t = 2 s
char supervisionOrdreEnAttente();       // ordre interne en attente (démarrage auto), consommé à la lecture

#endif
