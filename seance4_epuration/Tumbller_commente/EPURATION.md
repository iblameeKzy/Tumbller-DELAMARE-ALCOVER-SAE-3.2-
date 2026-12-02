# SAÉ 3.2 — Audit du firmware Tumbller et plan d'épuration

Firmware analysé : `Tumbller_Code_20191012` (ELEGOO, V1.1), version commentée dans ce dossier.
Les fichiers commentés sont **strictement identiques** à l'original une fois les commentaires retirés (vérifié fichier par fichier).
Chaque fonction / variable porte un repère : **[GARDER]**, **[SUPPRIMER]** ou **[ADAPTER]**.

---

## 1. Ce qu'il faut comprendre avant de toucher au code

| Niveau | Où | Cadence | Contenu |
|---|---|---|---|
| ISR Timer2 (MsTimer2) | `balanceCar()` — BalanceCar.h | 5 ms (200 Hz) | IMU → Kalman → PD angle + PI vitesse (1 fois sur 8 = 40 ms) + PD rotation → PWM |
| ISR courtes | codeurs D2/D4, bouton D10, écho A3, IR A0/A1 | sur fronts | comptage / horodatage |
| `loop()` | Tumbller.ino | « aussi vite que possible » | commandes, capteurs, décision, LEDs |

**Interface décision ↔ régulation** : `loop()` n'agit sur l'équilibre QUE par 3 variables :
`motion_mode`, `setting_car_speed`, `setting_turn_speed`. C'est par là que passeront le redressement (jalon 2) et les ordres radio (jalon 3).

**Découverte importante pour le jalon 2** : en état `START`, l'ISR ne coupe pas les moteurs même si |angle| > 22°. Le PD saturé (±255) donne un coup de roues qui peut relever le robot. Le relevage d'origine = commande `'5'` → 2 s de `START` → `STANDBY` si debout, sinon `STOP`. Il ne fonctionne que si l'angle ≥ −22° (un seul côté).

---

## 2. Cartographie du code (fonction → rôle → statut)

### Tumbller.ino
| Fonction | Rôle | Statut |
|---|---|---|
| `setup()` | init UART, capteurs, LEDs, ADC, puis moteurs + ISR 5 ms | GARDER (retirer init IR) |
| `loop()` | ordonnancement de la tâche de fond | ADAPTER |
| `functionMode()` | aiguillage suivi / évitement / suivi inversé | SUPPRIMER → machine à états mission |
| `setMotionState()` | `motion_mode` → consignes vitesse/rotation ; gère STOP et START | ADAPTER (1 seul jeu de vitesses, garder STOP/START) |
| `keyEventHandle()` | exécution des commandes caractère | ADAPTER (garder s/f/b/l/i/4/5, supprimer 0-3, 6-9, *, #) |
| démarrage auto `millis()==2000` | lance `'5'` au boot | ADAPTER (test `==` fragile) |
| `Serial.println(angle)` | trace angle 10 Hz | ADAPTER (conflit avec l'UART ESP32) |
| `carInitialize_en` | — | SUPPRIMER (inutilisée) |

### BalanceCar.h — **cœur, ne pas modifier le calcul**
| Élément | Rôle | Statut |
|---|---|---|
| gains `kp/kd_balance`, `kp/ki_speed`, `kd_turn` | réglage des 3 régulateurs | GARDER (`kp_turn` inutilisé → supprimer) |
| `dt, Q_angle, Q_gyro, R_angle, C_0` | réglage Kalman | GARDER (`K1` inutile) |
| `balanceCar()` | ISR 5 ms : codeurs, IMU, Kalman, PID, sécurité chute, PWM | GARDER |
| `carStop()` / `carBack()` | commande moteurs boucle ouverte | GARDER |
| `carForward()` | jamais appelée | GARDER pour le balancier (jalon 2) |
| `encoderCountLeftA/RightA()` | comptage codeurs | GARDER |
| `carInitialize()` | config pont en H, I2C, MPU, codeurs, MsTimer2 | GARDER |

### KalmanFilter.h / .cpp
| Élément | Statut |
|---|---|
| `Angle()`, `Kalman_Filter()`, `angle`, `Gyro_x`, `Gyro_z` | GARDER |
| `Yiorderfilter()`, `angle6`, `Gyro_y`, `accelz`, `angle_dot` | SUPPRIMER (jamais utilisés) |

### Command.h
| Fonction | Statut |
|---|---|
| `keyInit()`, `keyValue()` (ISR bouton) | GARDER |
| `getKeyValue()` (menu 5 modes) | ADAPTER → 1 appui = ordre STANDUP / démarrage |
| `getBluetoothData()` | SUPPRIMER → réception trame ESP32 (sync + cmd + speed + CRC8) |

### Ultrasonic.h
| Fonction | Statut |
|---|---|
| `getDistance()`, `measureDistance()`, `distance_value` | GARDER (capteur du maître) |
| `ultrasonicInit()` | ADAPTER (garder ECHO/TRIG seulement) |
| `send38K()`, `leftReceive()`, `rightReceive()`, `checkObstacle()`, `leftFilter()`, `rightFilter()` | SUPPRIMER (IR latéraux) |
| `obstacleAvoidanceMode()`, `followMode()`, `followMode2()` | SUPPRIMER |

### Rgb.h
| Élément | Statut |
|---|---|
| `initialize()`, `blink()`, `setColorNew/Old()`, `lightOff()`, `brightRedColor()`, `flashRedColor()` | GARDER |
| `flashBlueColor*()` | ADAPTER (signalisation des ordres) |
| `theaterChase*`, `rainbow*`, `whiteOverRainbow`, `pulseWhite`, `Wheel`, `red/green/blue`, `rgbDelay`, `gamma[256]`, `flag` | SUPPRIMER (animations bloquantes) |
| couleurs jaunes / vertes | SUPPRIMER ou réaffecter (obstacle, équilibre OK…) |

### voltage.h — GARDER (sûreté), constantes à nommer.
### Pins.h — GARDER sauf `RECV_PIN`, `IR_SEND_PIN`, `LEFT/RIGHT_RECEIVE_PIN`.
### mode.h — supprimer `IRREMOTE`, `OBSTACLE`, `FOLLOW`, `FOLLOW2` ; `BLUETOOTH` → `RADIO`.

### Bibliothèques embarquées (ne pas commenter ligne à ligne, ne pas modifier)
| Fichier | Utilisé ? | Statut |
|---|---|---|
| `MPU6050.*`, `I2Cdev.*` | oui (`initialize`, `getMotion6`) | GARDER |
| `MsTimer2.*` | oui (ISR 5 ms) | GARDER |
| `PinChangeInt.h` | oui (codeur droit, bouton, écho) | GARDER |
| `Adafruit_NeoPixel.*` | oui (LEDs) | GARDER |
| `helper_3dmath.h` | **inclus nulle part** | SUPPRIMER |
| `.vscode/` | config locale (port COM13) | SUPPRIMER du dépôt (ou `.gitignore`) |

---

## 3. Anomalies relevées pendant l'audit (à mettre dans le rapport)

| # | Fichier | Constat | Conséquence | Action |
|---|---|---|---|---|
| A1 | Ultrasonic.h | `distance_max <= distance_max` toujours vrai | test de distance inopérant (évitement) | disparaît avec la suppression |
| A2 | Tumbller.ino | `millis() - start_time == 2000` | démarrage auto peut être raté | `>=` + drapeau « fait » |
| A3 | Tumbller.ino | vitesses BLUETOOTH : la consigne de rotation n'est pas remise à 0 en avant/arrière | le robot continue de tourner | consignes complètes à chaque ordre |
| A4 | KalmanFilter.cpp | `-gz / 131` division entière | Gyro_z résolution 1 °/s | ne corriger qu'après NR, documenter |
| A5 | Command.h / BalanceCar.h | `key_mode`, `kalmanfilter_angle`, `distance_value` partagés avec des ISR sans `volatile` | lecture incohérente possible | `volatile` + lecture atomique |
| A6 | Tumbller.ino | `'4'` utilise `delay()` + astuce `key_flag != '4'` dans l'ISR | blocage de `loop()`, couplage caché | état explicite dans la machine de redressement |
| A7 | Rgb.h | animations bloquantes jusqu'à plusieurs minutes | radio et ultrasons non traités | suppression |
| A8 | Ultrasonic.h | `send38K()` bloque ~0,7 ms toutes les 15 ms | gigue sur `loop()` | suppression |
| A9 | Ultrasonic.h | pas de timeout écho | « capteur masqué » = ancienne distance conservée | timeout + valeur invalide → STOP (limites S8) |
| A10 | voltage.h | seuils 7,0 / 7,8 V = pack 2S (7,4 V), le CDC parle de 3,7 V | incohérence documentaire | vérifier à la mesure (séance 2) |
| A11 | Pins.h | `RECV_PIN` et `IR_SEND_PIN` sur la même broche D9 | télécommande IR jamais implémentée | suppression |
| A12 | Tumbller.ino | `Serial.println` debug sur l'UART du BT/ESP32 | texte mélangé aux trames | supprimer ou tracer via trame |
| A13 | tout | variables définies dans des `.h`, ordre d'include imposé | non modulaire | refonte `.h` (extern) + `.cpp` |

---

## 4. Valeurs « magiques » à transformer en constantes nommées

`5` (période ISR ms), `8` (diviseur boucle vitesse → 40 ms), `0.7/0.3` (filtre vitesse), `±3000` (saturation intégrale), `±255` (PWM), `±22` (angle de chute), `128.1` (offset gyro), `131` (LSB/°/s), `57.3` (rad→°), `0.017` (µs→cm), `50` ms (cadence ultrasons), `1.1`, `10`, `1.5`, `7.0`, `7.8` (batterie), `110` et `(angle−30)²/8` (rebond), `1000` / `2000` ms (tempo STOP / START), `±40/±50/±80` (vitesses de consigne), `500` ms (anti-rebond bouton).

---

## 5. Plan d'épuration (une étape = un commit Git + tests NR)

**Tests de non-régression à rejouer après CHAQUE étape** (CDC §6.3) :
- NR1 : équilibre statique ≥ 60 s sans chute (EX1)
- NR2 : tenue après une petite poussée
- NR3 : relevage d'origine (`'4'` pour se coucher, puis `'5'`)
- NR4 : compilation sans warning + relevé flash/RAM (doit baisser)

| Étape | Action | Risque pour l'équilibre |
|---|---|---|
| 0 | Commit du code d'origine tel quel + tag `origine` ; mesurer flash/RAM | — |
| 1 | Supprimer les animations LED (`'3'`, `rgbDelay`, `gamma`…) et les touches `6-9`, `*`, `#` | nul |
| 2 | Supprimer suivi / suivi inversé / évitement (`functionMode`, `follow*`, `obstacleAvoidance*`, touches `0 1 2`, enums) | nul |
| 3 | Supprimer les IR latéraux (`send38K`, `checkObstacle`, ISR A0/A1, broches) | faible (libère du temps CPU) |
| 4 | Nettoyer le code mort (`Yiorderfilter`, `kp_turn`, `K1`, `carInitialize_en`, `helper_3dmath.h`, `.vscode`) | nul |
| 5 | Constantes nommées (section 4), **valeurs inchangées** | nul si valeurs identiques |
| 6 | Simplifier `setMotionState()` : un seul jeu de vitesses (garder ±40 / ±50 ou ±80 à décider), corriger A3 | faible |
| 7 | Corriger A2 (démarrage auto) et A5 (`volatile`) | faible |
| 8 | Refonte en modules `.h/.cpp` (voir §6) — aucune modif de calcul | moyen (ordre d'init) → NR complet |
| 9 | Remplacer `getBluetoothData()` par la réception de trame (préparation ESP32), retirer le `Serial.println` | nul sur l'équilibre |

Ne corriger A4 (`Gyro_z`) qu'en dernier, séparément, avec un essai de rotation documenté.

---

## 6. Architecture cible proposée

```
Tumbller/
├── Tumbller.ino        setup() + loop() uniquement
├── config.h            brochage + toutes les constantes nommées
├── imu.h/.cpp          MPU6050 + Kalman (angle, gyro X/Z)
├── balance.h/.cpp      ISR 5 ms, PID, sécurité chute   ← intouchable
├── motors.h/.cpp       pont en H, codeurs, carStop/Forward/Back
├── ultrasonic.h/.cpp   mesure distance + timeout
├── leds.h/.cpp         signalisation d'état (non bloquante)
├── battery.h/.cpp      surveillance tension
├── comm.h/.cpp         trames UART <-> ESP32, CRC8, journal (EX6, EX7)
├── supervisor.h/.cpp   états : START/STOP/STANDBY, redressement (J2), mission maître/suiveur + failsafe 500 ms (J3)
└── libs/               MPU6050, I2Cdev, MsTimer2, PinChangeInt, NeoPixel
```

Rôle maître / suiveur : même firmware, choisi par un `#define ROLE_MAITRE` ou une broche de configuration.
