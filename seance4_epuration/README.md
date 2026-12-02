# Séance 4 - Épuration du code (jalon 1)

L'objectif est de rendre le code d'origine plus clair et plus léger en enlevant tout ce qui ne sert pas à la mission, sans modifier la façon dont le robot tient en équilibre.

## Contenu

| Dossier | Contenu |
|---|---|
| `Tumbller_commente` | Code d'origine avec des commentaires sur chaque fonction, et `EPURATION.md` qui indique pour chaque fonction s'il faut la garder, l'adapter ou la supprimer |
| `Tumbller_epure` | Code épuré et découpé en modules. Son fonctionnement est détaillé dans `LISEZMOI.md` |
| `simulateur` | Simulateur qui compare le code d'origine et le code épuré, avec son rapport `RAPPORT_TESTS.md` |
| `outils` | Script de compilation en ligne de commande pour connaître la taille du programme |

Note : le fichier `.ino` du code commenté n'a pas été mis dans le dépôt, car il était vide.

## Démarche

1. Nous avons commenté le code d'origine et vérifié nous-mêmes les explications.
2. Nous avons repéré les fonctions inutiles : capteurs infrarouges, modes suivi et évitement, animations de LEDs, code jamais appelé.
3. Nous avons réécrit le code en modules et regroupé toutes les valeurs numériques dans `config.h`.
4. Nous avons vérifié en simulation que l'équilibre reste identique.

## Organisation du code épuré

| Fichier | Rôle |
|---|---|
| `Tumbller_epure.ino` | `setup()` et `loop()` |
| `config.h` | Brochage et toutes les constantes (gains des régulateurs, seuils, vitesses) |
| `equilibre.*` | Interruption 5 ms : angle, régulateurs, commande des moteurs. Calcul identique à l'origine |
| `filtre_kalman.*` | Calcul de l'angle |
| `moteurs.*` | Pont en H et codeurs |
| `supervision.*` | Ordres reçus et états du robot (arrêt, démarrage, équilibre) |
| `commandes.*` | Bouton et liaison série |
| `ultrasons.*`, `batterie.*`, `leds.*` | Mesure de distance, surveillance de la batterie, LEDs d'état |

Le programme épuré occupe 16 280 octets de flash au lieu de 22 508, et 734 octets de RAM au lieu de 1 371.

## Utilisation

Ouvrir `Tumbller_epure/Tumbller_epure.ino` dans l'IDE Arduino, carte Arduino Nano (ATmega328P). Débrancher le module Bluetooth si le téléversement échoue. Tenir le robot hors sol au premier essai.

Ordres à envoyer (moniteur série à 9600 bauds ou application ELEGOO BLE) :

| Ordre | Effet |
|---|---|
| `s` | Équilibre sur place |
| `f` / `b` | Avancer / reculer |
| `l` / `i` | Tourner à gauche / à droite |
| `4` | Le robot se couche |
| `5` ou bouton | Démarrage / relevage |

## Simulation

Le simulateur compile le code d'origine et le code épuré pour un PC, et les fait tourner sur un modèle physique du robot. Sur 10 scénarios, il compare leurs sorties toutes les 5 ms. Les résultats sont identiques, sauf pour deux corrections faites volontairement :
- après un virage, l'ordre `f` va bien tout droit ;
- le bouton sert maintenant uniquement à démarrer.

La méthode et la façon de relancer les tests sont décrites dans `simulateur/RAPPORT_TESTS.md`. Ces tests ne remplacent pas l'essai sur le vrai robot, qui reste à faire.
