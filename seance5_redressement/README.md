# Séance 5 - Redressement autonome (jalon 2)

Le robot est posé couché sur le dos. Il doit se relever seul après un ordre, puis repasser en équilibre. D'après le cahier des charges, il doit y arriver en 15 s au plus et en 3 tentatives au plus.

Cette version part du code d'origine ELEGOO. Tous les ajouts sont repérés par le commentaire `★ SÉANCE 5`, et le principal est le fichier `Redressement.h`. Elle n'a pas encore été testée sur le robot : à la séance 5, la batterie était vide.

## Principe

Le code d'origine tente de relever le robot avec un seul coup de roues de 2 s, ce qui ne suffit pas quand il est trop couché. Nous utilisons à la place un mouvement de balancier :

1. **Élan** : les roues tournent dans le sens opposé au côté où le robot est couché, pour prendre de la vitesse.
2. **Poussée** : le sens est inversé d'un coup à pleine puissance, ce qui soulève le châssis.
3. Quand le châssis retombe, le robot reprend de l'élan, un peu plus fort à chaque fois.
4. Quand l'angle passe sous 25°, la régulation d'équilibre reprend la main. La boucle de vitesse est réactivée progressivement.

Si le robot n'y arrive pas après 6 oscillations, la tentative est ratée et il recommence. Après 3 tentatives ratées ou 15 s, il s'arrête : moteurs coupés et LEDs rouges.

La séquence s'exécute dans l'interruption de 5 ms, sans aucune attente, pour ne pas perturber l'équilibre.

## Utilisation

Ouvrir `Tumbller_seance5/Tumbller_seance5.ino` dans l'IDE Arduino, carte Arduino Nano (ATmega328P).

| Ordre | Effet |
|---|---|
| `r` ou bouton (robot couché) | Lancer le redressement |
| `x` ou bouton (pendant la manœuvre) | Annuler, moteurs coupés |

Pendant la manœuvre, l'angle est envoyé sur le moniteur série pour pouvoir tracer la courbe.

LEDs : jaune fixe = robot couché, en attente ; jaune clignotant = élan ou poussée ; vert = retour à l'équilibre ; éteintes = équilibre.

## Réglages

Les paramètres se trouvent au début de `Redressement.h` :

| Paramètre | Valeur | Rôle |
|---|---|---|
| `RED_PWM_ELAN_DEBUT` | 140 | Puissance de l'élan à la première oscillation |
| `RED_PWM_ELAN_PAS` | 30 | Puissance ajoutée à chaque oscillation |
| `RED_PWM_POUSSEE` | 255 | Puissance de la poussée |
| `RED_ANGLE_VERROUILLAGE` | 25° | Angle à partir duquel l'équilibre reprend la main |
| `RED_NB_OSCILLATIONS_MAX` | 6 | Oscillations par tentative |
| `RED_NB_TENTATIVES_MAX` | 3 | Nombre de tentatives |
| `RED_DUREE_MAX_MS` | 15 000 ms | Durée maximale |

Ces valeurs devront être ajustées pendant les essais sur le robot.
