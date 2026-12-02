# Firmware Tumbller épuré — SAÉ 3.2, jalon 1

Base : firmware ELEGOO Tumbller V1.1 (2019-10-12). Calcul d'équilibre **identique bit à bit** (vérifié en simulation, voir `../../simulateur/RAPPORT_TESTS.md`).

## Compiler et téléverser

1. Ouvrir `Tumbller_epure.ino` dans l'IDE Arduino (le dossier doit garder le nom `Tumbller_epure`).
2. Carte : **Arduino Nano**, processeur : **ATmega328P** (ou « Old Bootloader » selon votre Nano).
3. **Débrancher le module Bluetooth** s'il gêne le téléversement (même UART que l'USB).
4. Téléverser, **robot tenu hors sol** pour le premier essai.

Taille (avr-gcc 7.3, options de l'IDE) : **16 280 octets de flash (53 %)** et **734 octets de RAM (36 %)**, contre 22 508 octets (73 %) et 1 371 octets (67 %) pour l'original.

## Utilisation

| Ordre | Source | Effet |
|---|---|---|
| mise sous tension | — | moteurs coupés, puis démarrage auto à t = 2 s (relevage/équilibre) |
| `s` | appli BLE / moniteur série 9600 bauds | équilibre sur place |
| `f` `b` `l` `i` | idem | avancer, reculer, tourner à gauche, à droite |
| `4` | idem | mode rebond : le robot se couche |
| `5` ou **bouton** | idem | démarrage / relevage (2 s de régulation sans coupure) |

LEDs : éteintes = équilibre ; rouge fixe = arrêt/tombé ; rouge clignotant = batterie faible ; bleu clignotant = déplacement en cours.

## Organisation

| Fichier | Rôle | Origine |
|---|---|---|
| `Tumbller_epure.ino` | `setup()` / `loop()` | Tumbller.ino |
| `config.h` | brochage + **toutes** les constantes nommées | valeurs dispersées dans tous les fichiers |
| `etat.h` | état de mouvement partagé | mode.h (MOTION_MODE) |
| `equilibre.*` | ISR 5 ms : Kalman + PD/PI/D + PWM ★ ne pas modifier ★ | BalanceCar.h |
| `filtre_kalman.*` | estimation de l'angle | KalmanFilter.* |
| `moteurs.*` | pont en H + codeurs | BalanceCar.h |
| `ultrasons.*` | distance frontale | Ultrasonic.h (partie ultrasons) |
| `batterie.*` | surveillance tension | voltage.h |
| `leds.*` | signalisation d'état | Rgb.h (partie signalisation) |
| `commandes.*` | bouton + liaison série | Command.h |
| `supervision.*` | ordres, états ARRET / DEMARRAGE / EQUILIBRE, rebond | Tumbller.ino (keyEventHandle, setMotionState) |
| `interruptions.*` | seul accès à PinChangeInt (bibliothèque tout-en-en-tête) | — |
| `MPU6050.*` `I2Cdev.*` `MsTimer2.*` `PinChangeInt.h` `Adafruit_NeoPixel.*` | bibliothèques d'origine, **non modifiées** | — |

## Ce qui a été supprimé

- capteurs infrarouges latéraux (émetteur 38 kHz bloquant, 2 récepteurs, filtres) — broches 9, A0, A1 libérées ;
- modes suivi, suivi inversé, évitement d'obstacles (`functionMode`, enum `FUNCTION_MODE`) ;
- 6 animations LED bloquantes, table gamma (256 octets de RAM), réglages de luminosité `6`–`9`, ordres `0 1 2 3 * #` ;
- code mort : `Yiorderfilter`, `angle6`, `Gyro_y`, `accelz`, `angle_dot`, `kp_turn`, `K1`, `carInitialize_en`, `pulseWhite`, couleurs jamais utilisées, `helper_3dmath.h`, `RECV_PIN`, `.vscode/`.

## Ce qui a changé volontairement (écarts justifiés)

| Réf. | Changement | Effet |
|---|---|---|
| A2 | démarrage auto : `millis() == 2000` remplacé par `>= 2000` + drapeau | ne peut plus être raté |
| A3 | en avance/recul la consigne de rotation est remise à 0 (et inversement) | après un virage, `f` va tout droit (l'origine continuait de tourner) |
| A5 | variables partagées avec les ISR déclarées `volatile` | lecture fiable |
| — | bouton : 1 appui = `5` (démarrage/relevage) au lieu du menu des modes supprimés | prépare l'ordre de redressement du jalon 2 |
| — | `key_flag != '4'` caché dans l'ISR remplacé par `g_inhiberArretISR` | même comportement, couplage explicite |

## Conservé volontairement (à traiter plus tard, documenté)

- A4 : `gyroZ = -gz / 131` en division entière (le corriger modifie le réglage de rotation) ;
- `delay()` bloquant du mode rebond (sera remplacé par la machine d'états du jalon 2) ;
- coupure batterie : l'ISR remet STBY à HIGH à la tick suivante (PWM à 0, sans danger) ;
- ultrasons sans timeout (capteur masqué = ancienne valeur) ;
- `TRACE_ANGLE_SERIE` à 1 : **à mettre à 0** quand l'ESP32 occupera l'UART (jalon 3).

## Où brancher la suite

- **Jalon 2** (redressement) : nouveaux états dans `supervision.cpp` ; `moteursAvancerBoucleOuverte()` / `moteursReculerBoucleOuverte()` pour le balancier ; critère de verrouillage sur `g_angle`.
- **Jalon 3** (ESP32) : remplacer `commandesLire()` par la réception de trames (synchro + commande + vitesse + CRC8) ; arrêt sécurisé du suiveur dans la supervision (`millis() - dernierOrdreValide > 500` → `EQUILIBRE` consignes nulles).
