/*
 * =============================================================================
 *  Command.h — Entrées de commande : bouton poussoir + liaison série Bluetooth
 * =============================================================================
 *  Principe d'origine : toute commande (bouton OU appli BLE) est traduite en UN
 *  caractère stocké dans key_value. keyEventHandle() (dans le .ino) exécute
 *  ensuite ce caractère.
 *
 *  Table des caractères (protocole de l'appli ELEGOO BLE Tool) :
 *   'f' avancer  'b' reculer  'l' gauche  'i' droite  's' stop/équilibre
 *   '1' suivi    '2' évitement '0' suivi inversé  '3' animations LED
 *   '4' rebond (se coucher)   '5' (re)démarrage équilibre
 *   '6' '7' '8' '9' luminosité LEDs     '*' '#' rien
 *
 *  Épuration :
 *   - bouton       [ADAPTER] : garder l'interruption, mais un appui = ordre de
 *                              démarrage / redressement (jalon 2), pas un menu à 5 modes.
 *   - Bluetooth    [SUPPRIMER/ADAPTER] : le protocole « 1 caractère sans contrôle »
 *                              est remplacé par la trame sync/cmd/speed/CRC8 venant
 *                              de l'ESP32 (même UART matérielle, Serial).
 * =============================================================================
 */
char key_value = '\0';            // commande en attente d'exécution ('\0' = aucune)
char key_flag = '\0';             // dernière commande exécutée (lue par l'ISR pour le mode rebond '4')
char key_mode = 0;                // compteur d'appuis bouton (0..4), modifié sous interruption
char prev_key_mode = 0;           // valeur précédente, pour détecter un nouvel appui
unsigned long key_mode_time = 0;  // anti-rebond logiciel du bouton

// --- ISR du bouton (PinChange, front descendant) -----------------------------
// [ADAPTER] Anti-rebond 500 ms, puis fait tourner key_mode 0->1->2->3->4->0.
// ⚠ key_mode est modifié sous interruption mais n'est pas déclaré volatile.
void keyValue()
{
  if (millis() - key_mode_time > 500)
  {
    key_mode_time = millis();

    key_mode++;

    if (key_mode >= 5)
    {
      key_mode = 0;
    }
  }
}

// --- Traduction appui bouton -> caractère de commande ------------------------
// [ADAPTER] Chaque appui sélectionne le mode suivant :
//   0 : 's' équilibre seul   1 : '1' suivi   2 : '2' évitement
//   3 : '0' suivi inversé    4 : '3' animations LED
// Pour la mission : un appui -> ordre STANDUP (redressement) / démarrage.
bool getKeyValue()
{
  if (prev_key_mode != key_mode)
  {
    prev_key_mode = key_mode;
    switch (key_mode)
    {
    case 0:
      key_value = 's';
      function_mode = IDLE;
      break;
    case 1:
      key_value = '1';     // [SUPPRIMER] suivi
      break;
    case 2:
      key_value = '2';     // [SUPPRIMER] évitement
      break;
    case 3:
      key_value = '0';     // [SUPPRIMER] suivi inversé
      break;
    case 4:
      key_value = '3';     // [SUPPRIMER] animations LED
      break;
    default:
      break;
    }
    return true;           // true = une nouvelle commande est arrivée (sert à interrompre les animations LED)
  }
  return false;
}

// [GARDER] Configuration du bouton : entrée avec pull-up interne, interruption sur appui (front descendant).
void keyInit()
{
  pinMode(KEY_MODE, INPUT_PULLUP);
  attachPinChangeInterrupt(KEY_MODE, keyValue, FALLING);
}

// --- Réception Bluetooth (UART matérielle, 9600 bauds) -----------------------
// [SUPPRIMER -> REMPLACER par la réception de trames ESP32]
// Lit UN caractère par appel de loop(). Aucun contrôle d'intégrité : un octet
// parasite est exécuté tel quel (contraire à EX6). Aucune trace (contraire à EX7).
// ⚠ La même UART sert aussi à Serial.println(angle) dans loop() : les messages de
//   debug partent vers le module BT (et demain vers l'ESP32) -> conflit à traiter.
bool getBluetoothData()
{
  if (Serial.available())
  {
    char c = Serial.read();
    if (c != '\0' && c != '\n')
    {
      key_value = c;
      if (c == 'f' || c == 'b' || c == 'l' || c == 'i')
      {
        function_mode = BLUETOOTH;   // un ordre de mouvement fait passer en mode « pilotage »
      }
      if (c == 's')
      {
        function_mode = IDLE;
      }
      // Ce test ne filtre rien (key_value est déjà affecté au-dessus) : il ne
      // sert qu'à la valeur de retour.
      if (key_value == 'f' || key_value == 'b' || key_value == 'l' || key_value == 'i' || key_value == 's' ||
          key_value == '0' || key_value == '1' || key_value == '2' || key_value == '3' || key_value == '4' ||
          key_value == '5' || key_value == '6' || key_value == '7' || key_value == '8' || key_value == '9' ||
          key_value == '*' || key_value == '#')
      {
        return true;
      }
    }
  }
  return false;
}
