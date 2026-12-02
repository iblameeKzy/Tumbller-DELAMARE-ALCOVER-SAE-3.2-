<div align="center">

# 🤖 Tumbller — SAÉ 3.2

**Remettre en service un robot auto-équilibré, lui apprendre à se relever seul, puis le faire rouler en convoi avec un second robot.**

BUT GEII · IUT de Rouen · Groupe A — **Amaury ALCOVER** & **Mathieu DELAMARE**

![Arduino Nano](https://img.shields.io/badge/Arduino-Nano-00979D?logo=arduino&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-ESP--NOW-E7352C?logo=espressif&logoColor=white)
![Statut](https://img.shields.io/badge/statut-jalon%202%20en%20cours-yellow)

<!-- 📸 Photo ou GIF du robot à ajouter ici : ![Tumbller](docs/images/tumbller.jpg) -->

</div>

## Le projet en bref

On nous a confié un robot **ELEGOO Tumbller** « sorti du placard » : il a son code d'origine, mais aucune documentation. Notre travail ressemble à celui d'un technicien de maintenance. On commence par vérifier que le robot fonctionne et comprendre comment il marche. Ensuite, on nettoie son programme. Enfin, on lui ajoute de nouvelles fonctions.

Le projet suit trois étapes :

1. **Jalon 1 – Remise en service.** On mesure la partie puissance, on analyse le code d'origine, puis on l'épure sans changer la façon dont le robot tient debout.
2. **Jalon 2 – Redressement autonome.** Posé sur le dos, le robot doit se relever seul en moins de 15 s, après un simple ordre.
3. **Jalon 3 – Maître / suiveur.** On ajoute un module ESP32 sur deux robots. Le maître détecte les obstacles et transmet ses ordres au suiveur par radio. Si la liaison est coupée, le suiveur s'arrête en sécurité.

## Comment le robot tient debout

Le Tumbller fonctionne comme un balai qu'on tient en équilibre sur le doigt : c'est un **pendule inversé**. Dès qu'il penche vers l'avant, il avance ses roues pour revenir sous son centre de gravité. Quand il penche vers l'arrière, il recule.

Pour y arriver, l'Arduino Nano exécute la même boucle **toutes les 5 ms** (200 fois par seconde) :

1. **Mesurer.** La centrale inertielle MPU6050 donne l'accélération et la vitesse de rotation du châssis.
2. **Estimer l'angle.** L'accéléromètre donne la bonne inclinaison sur la durée, mais il est très bruité. Le gyroscope est précis à court terme, mais il dérive. Un **filtre de Kalman** combine les deux pour obtenir un angle fiable.
3. **Corriger.** Trois régulateurs se partagent le travail :
   - un **PD d'angle**, qui garde le robot vertical. C'est le plus important.
   - un **PI de vitesse** (toutes les 40 ms), qui lit les codeurs des roues pour empêcher le robot de dériver. Il permet aussi d'avancer ou de reculer.
   - un **D de rotation**, qui amortit les rotations parasites et sert à tourner.
4. **Agir.** La somme des trois corrections devient un signal PWM envoyé aux deux moteurs à travers le pont en H.

Si l'angle dépasse ±22°, le robot est considéré comme tombé et les moteurs sont coupés. En parallèle, la boucle principale (`loop()`) s'occupe du reste : lire les ordres, surveiller la batterie, mesurer les distances aux ultrasons et piloter les LEDs.

## Jalon 1 : épurer sans rien casser

Le code d'ELEGOO fonctionne, mais tout est dans un seul fichier. Il contient aussi beaucoup de choses inutiles pour notre mission : modes suivi et évitement, capteurs infrarouges, animations de LEDs qui bloquent le programme…

Nous l'avons d'abord **commenté et cartographié** fonction par fonction, en notant pour chacune s'il fallait la garder, la modifier ou la supprimer. Cet **audit** a aussi relevé 14 défauts. Par exemple, la protection batterie était annulée par une autre partie du code, et des pauses `delay()` empêchaient de lire les ordres. Nous avons ensuite **réécrit le code en modules** (`moteurs`, `equilibre`, `batterie`, `supervision`…), avec toutes les constantes nommées dans un seul fichier, `config.h`.

Résultat : le programme prend **28 % de mémoire flash et 46 % de RAM en moins**, et la boucle principale est **4 fois plus réactive**. C'est important pour la suite, parce que la radio devra réagir en moins de 200 ms.

**Comment être sûrs de n'avoir rien cassé ?** Nous avons écrit un **simulateur** qui compile les deux versions du code (d'origine et épurée) sur PC. Il les fait tourner sur un modèle physique du robot. Sur 10 scénarios (équilibre de 70 s, poussée, déplacements, batterie faible…), il compare leurs sorties toutes les 5 ms. Les deux versions sont **identiques**, sauf aux deux endroits que nous avons modifiés volontairement.

<p align="center">
  <img src="simulateur/figures/fig1_EX1_equilibre_statique.png" width="80%" alt="Équilibre statique : courbes origine et épurée superposées">
  <br><em>67 s d'équilibre en simulation : les courbes du code d'origine (bleu) et du code épuré (orange) se superposent parfaitement.</em>
</p>

## Jalon 2 : se relever tout seul

Le code d'origine sait déjà « tenter » un relevage : il donne un seul grand coup de roues pendant 2 s. En simulation, ça ne suffit pas quand le robot est trop couché.

Notre solution s'inspire d'un enfant sur une balançoire : on prend de l'élan en plusieurs fois. Le robot fait des **allers-retours de roues synchronisés avec son inclinaison**. D'abord, il recule pour prendre de la vitesse (élan). Ensuite, il inverse brusquement à pleine puissance (poussée), ce qui soulève le châssis. Chaque oscillation monte un peu plus haut. Quand l'angle passe sous 25°, le régulateur d'équilibre reprend la main.

```mermaid
stateDiagram-v2
    state "Couché" as Couche
    state Balancier {
        state "Élan" as Elan
        state "Poussée" as Poussee
        Elan --> Poussee: châssis revenu au sol
        Poussee --> Elan: sommet de l'oscillation
    }
    state "Équilibre" as Equilibre
    state "Échec : moteurs coupés" as Echec
    [*] --> Couche: bouton ou ordre r
    Couche --> Balancier: robot immobile
    Balancier --> Equilibre: angle ≤ 25°
    Balancier --> Couche: tentative ratée
    Couche --> Echec: 3 tentatives ou 15 s
```

Tout ça tourne dans l'interruption de 5 ms, sans jamais bloquer le programme. Le nombre de tentatives est limité, et le robot peut être arrêté à tout moment (bouton ou ordre `x`).

## Où on en est

- [x] Audit et cartographie du code d'origine
- [x] Firmware épuré et modulaire, validé en simulation
- [x] Code du redressement autonome écrit
- [ ] Essais sur le vrai robot : la batterie était vide à la séance 5 et elle est en recharge
- [ ] Partie puissance : protocole de test, mesures du bus 5 V, autonomie
- [ ] Schémas fonctionnel et structurel détaillés, procès-verbal de réception *(en cours)*
- [ ] Jalon 3 : liaison ESP32 maître/suiveur

## Contenu du dépôt

```
firmware/
  Tumbller_origine/    code ELEGOO d'origine, gardé comme référence
  Tumbller_commente/   le même code commenté + notre plan d'épuration
  Tumbller_epure/      ★ jalon 1 : version épurée et modulaire
  Tumbller_seance5/    ★ jalon 2 : redressement autonome (Redressement.h)
simulateur/            simulateur physique, tests de non-régression, courbes
outils/                compilation AVR en ligne de commande
docs/                  audit du firmware, comptes rendus de séance
```

## Essayer le code

Ouvrir `firmware/Tumbller_epure/Tumbller_epure.ino` dans l'IDE Arduino et choisir la carte **Arduino Nano (ATmega328P)**. Toutes les bibliothèques sont déjà dans le dossier. Si le téléversement échoue, débranchez le module Bluetooth. Au premier essai, **tenez le robot hors sol**, car les roues démarrent tout de suite.

On le pilote depuis le moniteur série (9600 bauds) ou l'appli ELEGOO BLE : `f`/`b` pour avancer ou reculer, `l`/`i` pour tourner, `s` pour rester sur place, `5` ou le bouton pour démarrer. Pour la version séance 5, couchez le robot et envoyez `r` (ou appuyez sur le bouton) pour qu'il se relève.

> ⚠️ **Sécurité** : débranchez la batterie 18650 avant de toucher au câblage et ne la chargez qu'avec le chargeur fourni. L'ESP32 fonctionne en 3,3 V et le Nano en 5 V : un adaptateur de niveau est obligatoire entre les deux.

## Pour aller plus loin

- [Audit du firmware](docs/audit/Audit_firmware_3.2.md) : la cartographie complète et les 14 défauts relevés
- [LISEZMOI du firmware épuré](firmware/Tumbller_epure/LISEZMOI.md) : ce qui a été supprimé, modifié ou gardé, et pourquoi
- [Rapport de tests](simulateur/RAPPORT_TESTS.md) : la méthode de simulation, tous les résultats et la marche à suivre pour les rejouer
- Comptes rendus : [séance 4](docs/comptes-rendus/seance4_2026-11-26_etat_avancement.pdf) · [séance 5](docs/comptes-rendus/seance5_2026-12-01_etat_avancement.pdf)
- **Code et tutoriel officiels ELEGOO** : <https://github.com/elegooofficial/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial>

<sub>Projet pédagogique, BUT GEII, IUT de Rouen. Le code d'origine et les bibliothèques incluses restent la propriété de leurs auteurs respectifs.</sub>
