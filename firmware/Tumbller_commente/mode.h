/*
 * =============================================================================
 *  mode.h — Les deux variables d'état globales du robot
 * =============================================================================
 *  Le firmware d'origine pilote le robot avec DEUX états superposés :
 *   - function_mode : le « comportement » choisi (télécommande, suivi, évitement…)
 *   - motion_mode   : le mouvement demandé à l'asservissement (avancer, tourner…)
 *  Le comportement écrit motion_mode, puis setMotionState() traduit motion_mode
 *  en consignes de vitesse (setting_car_speed / setting_turn_speed) lues par
 *  l'interruption 5 ms.
 *
 *  Remarque : les variables sont DÉFINIES dans un .h (pas de « extern ») : ça ne
 *  marche que parce que tout est inclus dans un seul .ino. À corriger lors de
 *  la refonte modulaire (déclaration extern dans le .h, définition dans un .cpp).
 * =============================================================================
 */
enum FUNCTION_MODE
{
  IDLE,       // [GARDER]    aucun comportement autonome
  IRREMOTE,   // [SUPPRIMER] télécommande IR — case vide, jamais implémentée ici
  OBSTACLE,   // [SUPPRIMER] évitement d'obstacles (IR + ultrasons)
  FOLLOW,     // [SUPPRIMER] suivi d'objet (avance vers la main)
  BLUETOOTH,  // [ADAPTER]   pilotage par l'appli BLE -> deviendra « RADIO » (ordres ESP32)
  FOLLOW2,    // [SUPPRIMER] suivi inversé (recule devant la main)
} function_mode = IDLE;

enum MOTION_MODE
{
  STANDBY,    // [GARDER] équilibre sur place (consignes vitesse et rotation = 0)
  FORWARD,    // [GARDER] avancer          -> ordre MOVE_F
  BACKWARD,   // [GARDER] reculer          -> ordre MOVE_B
  TURNLEFT,   // [GARDER] tourner à gauche -> ordre TURN_L
  TURNRIGHT,  // [GARDER] tourner à droite -> ordre TURN_R
  STOP,       // [GARDER] moteurs coupés (robot tombé, batterie faible, rebond) -> base de l'ARRET_SECURISE
  START,      // [GARDER] phase de démarrage : attend que l'angle soit dans ±22° pour passer en STANDBY
} motion_mode = START;
