# Code d'origine

Code fourni par ELEGOO pour le Tumbller V1.1 (version du 12/10/2019). On le garde sans modification pour pouvoir comparer avec nos versions et revenir en arrière.

Le seul changement est le nom du fichier principal : `Tumbller.ino` est devenu `Tumbller_origine.ino` pour que l'IDE Arduino ouvre le dossier sans erreur (le fichier .ino doit porter le même nom que son dossier).

## Fonctionnement

Le programme se divise en deux parties.

L'interruption `balanceCar()` (dans `BalanceCar.h`) s'exécute toutes les 5 ms. Elle lit la centrale inertielle MPU6050, calcule l'angle du robot avec un filtre de Kalman, puis calcule la commande des moteurs à partir de trois régulateurs :
- un PD sur l'angle, qui garde le robot droit ;
- un PI sur la vitesse des roues (mesurée par les codeurs), qui l'empêche de partir et permet d'avancer ou de reculer ;
- un correcteur sur la rotation, pour tourner.

Si l'angle dépasse ±22°, le robot est considéré comme tombé et les moteurs sont coupés.

La boucle `loop()` (dans `Tumbller_origine.ino`) gère tout le reste : le bouton, les ordres Bluetooth, les ultrasons, les capteurs infrarouges, la tension batterie, les LEDs et les modes automatiques (suivi, évitement d'obstacles, rebond).

## Fichiers principaux

| Fichier | Rôle |
|---|---|
| `Tumbller_origine.ino` | `setup()`, `loop()`, traitement des ordres |
| `BalanceCar.h` | Équilibre (interruption 5 ms), moteurs, codeurs |
| `KalmanFilter.*` | Calcul de l'angle |
| `Command.h` | Bouton et lecture des ordres |
| `Ultrasonic.h` | Ultrasons, infrarouges, modes suivi et évitement |
| `Rgb.h` | LEDs |
| `voltage.h` | Surveillance de la batterie |
| `Pins.h`, `mode.h` | Brochage et modes |

Les fichiers `MPU6050`, `I2Cdev`, `MsTimer2`, `PinChangeInt`, `Adafruit_NeoPixel` et `helper_3dmath.h` sont des bibliothèques externes.
