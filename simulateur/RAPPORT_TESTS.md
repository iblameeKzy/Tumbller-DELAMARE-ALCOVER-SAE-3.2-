# Vérification du firmware épuré par simulation — SAÉ 3.2, jalon 1

## 1. Principe

Le firmware (d'origine **et** épuré) est compilé **sans modification** pour PC. Les bibliothèques matérielles (Arduino, MPU6050, MsTimer2, PinChangeInt, NeoPixel, Wire) sont remplacées par des versions simulées (`mock/`). Le simulateur teste le firmware **en boîte noire**, uniquement par ses broches, comme sur la carte :

| Le simulateur lit (sorties du firmware) | Le simulateur fournit (entrées du firmware) |
|---|---|
| sens AIN1/BIN1, PWM D5/D6, STBY D8 | mesures MPU6050 (accéléro + gyro, bruit, biais) |
| TRIG ultrasons, LEDs WS2812, UART TX | impulsions des codeurs D2/D4, écho A3 |
| | bouton D10, tension batterie A2, caractères reçus sur l'UART |
| | interruption Timer2 toutes les 5 ms |

**Modèle physique** (`simulateur.cpp`) : pendule inverse sur deux roues (équations de Lagrange), moteurs CC (couple ∝ tension PWM − force contre-électromotrice, frein en court-circuit, frottement sec), codeurs sur l'arbre moteur (rotation roue/châssis), lacet, contact au sol quand le robot est couché.

Hypothèses (à remplacer par vos relevés de séances 1 et 2) : châssis 0,45 kg, centre de gravité à 6 cm de l'axe, roues de 67 mm, voie de 15,5 cm, couple de blocage de 0,25 N·m par roue à 7,4 V, vitesse à vide de 334 tr/min, 780 fronts codeur par tour de roue, repos couché à 75°, batterie à 8,0 V.

## 2. Test de non-régression bit à bit

Mode `comparaison` : même bruit capteur (même graine), mêmes instants d'exécution pour les deux firmwares. Toutes les colonnes de la trace sont comparées à chaque tick de 5 ms : commandes moteur, état physique, angle calculé par le firmware, distance mesurée, LEDs.

| Scénario | Ticks de 5 ms | Différences | Conclusion |
|---|---|---|---|
| equilibre (70 s) | 14 000 | 0 | identique |
| poussee (4 N puis 6 N) | 4 000 | 0 | identique |
| deplacements (f, b, l, i) | 5 200 | 0 | identique |
| rebond (`4` puis `5`) | 4 000 | 0 | identique |
| demarrage_couche (75°) | 2 000 | 0 | identique |
| couche_arriere (−75°) | 2 000 | 0 | identique |
| batterie_faible (6,8 V) | 2 400 | 0 | identique |
| ultrasons (120, 25, 8 cm) | 1 200 | 0 | identique |
| virage_puis_avance | 2 800 | dès 7,04 s | **écart voulu** : correction A3 |
| bouton | 2 800 | dès 8,005 s | **écart voulu** : nouveau rôle du bouton |

**Conclusion : le comportement d'équilibre est strictement conservé.** Les seuls écarts sont les deux modifications volontaires, et ils commencent exactement à l'instant de l'action concernée.

## 3. Résultats par exigence

| Essai | Résultat (firmware épuré = origine) |
|---|---|
| **EX1** équilibre statique ≥ 60 s | 67 s sans chute, inclinaison max 0,42°, dérive de position < 2,2 cm (fig. 1) |
| Tenue après un choc | poussée de 4 N pendant 100 ms rattrapée (18,9° max, déplacement de 39 cm) ; 6 N → chute, moteurs coupés (fig. 2) |
| Déplacements | 0,45 m/s en avant, 0,42 m/s en arrière, demi-tour en ≈ 2 s, inclinaison < 5° (fig. 3) |
| Rebond `4` | le robot se couche (vers l'avant) en ≈ 0,2 s, LEDs rouges (fig. 4) |
| Relevage `5` | **échoue** avec les hypothèses (remonte à 62°), roule ≈ 2 m à PWM 255 pendant 2 s (fig. 4) — voir §4 |
| Batterie < 7,0 V | moteurs coupés, LED rouge clignotante ; le robot tombe (comportement d'origine) |
| Ultrasons | 118,9 / 24,8 / 7,9 cm mesurés pour 120 / 25 / 8 cm |
| Correction A3 | `l` puis `f` : l'origine tourne encore de 282° en « avançant », l'épuré de 3° (fig. 5) |
| Filtre de Kalman | erreur moyenne de 0,5° pendant les déplacements, 2,2° au maximum lors des accélérations (fig. 6) |

**Mode `realiste`** (les attentes actives `delayMicroseconds()` consomment du temps) : la plus longue itération de `loop()` passe de **914 µs** (origine, à cause de l'émission IR 38 kHz) à **212 µs** (épuré), hors `delay()` du mode rebond. EX1 est tenu dans les deux cas.

## 4. Sensibilité du relevage d'origine (préparation du jalon 2)

Le relevage d'origine (`5`) consiste en un unique coup de roues de 2 s, sans balancier. Dans le modèle, le résultat dépend fortement de deux grandeurs physiques :

| Couple de blocage / roue | repos à 75° | repos à 60° | repos à 50° |
|---|---|---|---|
| 0,25 N·m | échec | échec | debout |
| 0,35 N·m | échec | debout | debout |
| 0,45 N·m | échec | debout | debout |

→ À mesurer en séance 1 : **l'angle réel du robot couché** et le comportement réel de `4` puis `5`. Cela justifie la stratégie de balancier demandée au jalon 2. Point de sûreté : en cas d'échec, le robot roule à pleine puissance pendant 2 s ; il faudra borner cette manœuvre.

## 5. Limites de la simulation

- Les paramètres physiques sont estimés, pas mesurés. Les valeurs absolues (vitesses, angles) sont indicatives. En revanche, **l'identité origine/épuré ne dépend pas du modèle** : c'est le résultat principal.
- Ne sont pas modélisés : le jeu des réducteurs, les glissements des roues, le temps d'exécution réel de l'ISR (~2 ms sur l'AVR), la saturation du bus I2C, la compliance des pneus.
- Le test sur le vrai robot reste obligatoire (EX1 en séance 4), robot d'abord tenu hors sol.

## 6. Rejouer les tests

```bash
cd simulateur
./construire.sh ../firmware/Tumbller_origine sim_origine # firmware d'origine
./construire.sh ../firmware/Tumbller_epure   sim_epure   # firmware épuré
mkdir -p res && python3 comparer.py                   # non-régression (10 scénarios)
python3 tracer.py                                     # figures dans figures/
./sim_epure equilibre realiste res/r.csv              # un scénario en mode réaliste
SIM_COUPLE=0.35 SIM_ANGLE_SOL=60 ./sim_epure demarrage_couche comparaison res/s.csv   # sensibilité
```

Prérequis : `g++`, Python 3 avec pandas et matplotlib. Compilation AVR (taille flash/RAM) : `outils/build_avr.sh` avec `gcc-avr`, `avr-libc` et le dépôt `arduino/ArduinoCore-avr`.

Traces CSV : `t, sensG, pwmG, sensD, pwmD, stby, pwm_moy, theta_reel, angle_firmware, x, v, lacet, distance_fw, leds`.
