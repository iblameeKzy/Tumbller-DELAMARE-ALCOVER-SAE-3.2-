/*
 * =============================================================================
 *  Ultrasonic.h — Capteurs d'obstacles + comportements autonomes
 * =============================================================================
 *  Malgré son nom, ce fichier mélange TROIS choses :
 *   A) capteurs infrarouges latéraux (émetteur 38 kHz + 2 récepteurs) [SUPPRIMER]
 *   B) capteur à ultrasons frontal (mesure de distance)               [GARDER — maître]
 *   C) comportements : évitement, suivi, suivi inversé                [SUPPRIMER]
 *  À l'épuration : n'en garder qu'un module « ultrasons » (B) ; la logique
 *  d'obstacle du maître sera réécrite dans la machine à états de mission.
 * =============================================================================
 */

// ---------------- A) Variables des capteurs IR latéraux  [SUPPRIMER] --------
bool left_flag[10] = {false};       // fenêtre glissante des 10 dernières détections gauche
unsigned char left_count_flag = 0;  // nombre de « vrai » dans cette fenêtre
unsigned char left_index = 0;       // position courante dans la fenêtre
bool right_flag[10] = {false};      // idem côté droit
unsigned char right_count_flag = 0;
unsigned char right_index = 0;

// ---------------- B) Variables ultrasons  [GARDER] --------------------------
char measure_flag = 0;                   // machine à états de la mesure : 0 attente front montant, 1 attente front descendant, 2 mesure prête
double distance_value = 0;               // ► DISTANCE mesurée en cm (lue par le futur maître). ⚠ écrite sous IT, non volatile
unsigned long measure_prev_time = 0;     // instant (µs) du front montant de l'écho
unsigned long get_distance_prev_time = 0;// cadence de déclenchement (une mesure toutes les 50 ms)

// ---------------- C) Variables des comportements  [SUPPRIMER] ---------------
char obstacle_avoidance_flag = 0;            // état de l'évitement
unsigned long obstacle_avoidance_prev_time = 0;
int follow_flag = 0;                         // état du suivi
unsigned long follow_prev_time = 0;
long int turn_count = 0;                     // mémorise le sens de rotation préféré pour l'évitement

// ---------------- A) suite : variables IR  [SUPPRIMER] ----------------------
unsigned long ir_send_time = 0;      // cadence d'émission des salves 38 kHz (15 ms)
unsigned long left_receive_time = 0; // horodatage µs d'un front reçu
unsigned char left_receive_flag = 0; // 0 attente front descendant, 1 attente front montant
unsigned int left_count = 0;         // nombre d'impulsions IR reçues sur 50 ms
unsigned long left_count_time = 0;
unsigned long left_test_time = 0;    // durée de la dernière impulsion reçue (calculée, jamais utilisée)
bool left_test_flag = false;         // jamais utilisé
bool left_is_obstacle = false;       // ► résultat : obstacle à gauche

unsigned long right_receive_time = 0;
unsigned char right_receive_flag = 0;
unsigned int right_count = 0;
unsigned long right_count_time = 0;
unsigned long right_test_time = 0;
bool right_test_flag = false;
bool right_is_obstacle = false;      // ► résultat : obstacle à droite

// [SUPPRIMER] Filtre « vote majoritaire » sur 10 échantillons (côté droit)
void rightFilter(bool value)
{
  if (right_flag[right_index])
    right_count_flag--;
  if (value)
    right_count_flag++;
  right_flag[right_index] = value;
  right_index++;
  if (right_index >= 10)
    right_index = 0;
}
// [SUPPRIMER] Idem côté gauche (duplication de code)
void leftFilter(bool value)
{
  if (left_flag[left_index])
    left_count_flag--;
  if (value)
    left_count_flag++;
  left_flag[left_index] = value;
  left_index++;
  if (left_index >= 10)
    left_index = 0;
}
/**
 * @brief 发送40个38KHz的脉冲  (= envoie ~40 impulsions à 38 kHz)
 * [SUPPRIMER] Génération logicielle BLOQUANTE : 39 × 18 µs ≈ 0,7 ms perdues dans
 * loop() toutes les 15 ms.
 * @param pin 产生脉冲的引脚 (= broche qui génère les impulsions)
 */
void send38K(int pin)
{
  for (int i = 0; i < 39; i++)
  {
    digitalWrite(pin, LOW);
    delayMicroseconds(9);
    digitalWrite(pin, HIGH);
    delayMicroseconds(9);
  }
}

/**
 * @brief 接收引脚中断服务函数 (= ISR des broches de réception IR)
 * [SUPPRIMER] Compte les impulsions IR réfléchies en alternant front descendant /
 * montant. Ré-attacher l'interruption à chaque front coûte cher en temps d'ISR.
 */
void leftReceive()
{
  if (left_receive_flag == 0)
  {
    left_receive_time = micros();
    left_receive_flag = 1;
    attachPinChangeInterrupt(LEFT_RECEIVE_PIN, leftReceive, RISING);
  }
  else if (left_receive_flag == 1)
  {
    left_test_time = micros() - left_receive_time;
    left_count++;
    left_receive_flag = 0;
    attachPinChangeInterrupt(LEFT_RECEIVE_PIN, leftReceive, FALLING);
  }
}
void rightReceive()   // [SUPPRIMER] idem côté droit
{
  if (right_receive_flag == 0)
  {
    right_receive_time = micros();
    right_receive_flag = 1;
    attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, RISING);
  }
  else if (right_receive_flag == 1)
  {
    right_test_time = micros() - right_receive_time;
    right_count++;
    right_receive_flag = 0;
    attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, FALLING);
  }
}

// [ADAPTER] Initialisation : ne garder que les 2 lignes ultrasons (ECHO, TRIG).
void ultrasonicInit()
{
  pinMode(ECHO_PIN, INPUT);              // [GARDER]
  pinMode(TRIG_PIN, OUTPUT);             // [GARDER]
  pinMode(IR_SEND_PIN, OUTPUT);          // [SUPPRIMER]
  pinMode(LEFT_RECEIVE_PIN, INPUT_PULLUP);   // [SUPPRIMER]
  pinMode(RIGHT_RECEIVE_PIN, INPUT_PULLUP);  // [SUPPRIMER]
  attachPinChangeInterrupt(LEFT_RECEIVE_PIN, leftReceive, FALLING);   // [SUPPRIMER]
  attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, FALLING); // [SUPPRIMER]
}

// [SUPPRIMER] Gestion des capteurs IR latéraux, appelée à chaque tour de loop().
// Émet une salve toutes les 15 ms ; toutes les 50 ms : obstacle si ≥ 3 impulsions
// reçues, puis confirmation si ≥ 5 « vrais » sur les 10 dernières fenêtres.
void checkObstacle()
{
  if (millis() - ir_send_time > 15)
  {
    send38K(IR_SEND_PIN);
    ir_send_time = millis();
  }

  if (millis() - left_count_time > 50)
  {
    // Serial.print(left_count);
    if (left_count >= 3)
    {
      // Serial.print("\tLeft");
      left_is_obstacle = true;   // (écrasé juste après par le vote majoritaire : ligne inutile)
      leftFilter(true);
    }
    else
    {
      left_is_obstacle = false;
      leftFilter(false);
    }

    // Serial.print(left_count_flag);
    if (left_count_flag >= 5)
    {
      // Serial.print("\tLeft");
      left_is_obstacle = true;
    }
    else
    {
      left_is_obstacle = false;
    }

    // Serial.println();
    left_count = 0;
    left_count_time = millis();
  }

  if (millis() - right_count_time > 50)
  {
    // Serial.print("\t\t\t");
    // Serial.print(right_count);
    if (right_count >= 3)
    {
      // Serial.print("\tRight");
      rightFilter(true);
    }
    else
    {
      rightFilter(false);
    }

    // Serial.print("\t\t\t");
    // Serial.print(right_count_flag);
    if (right_count_flag >= 5)
    {
      // Serial.print("\tRight");
      right_is_obstacle = true;
    }
    else
    {
      right_is_obstacle = false;
    }
    // Serial.println();

    right_count = 0;
    right_count_time = millis();
  }
}

// [SUPPRIMER] Mode évitement d'obstacles (touche '2').
// Idée réutilisable pour le maître : hystérésis sur la distance (s'arrêter sous
// distance_max, ne repartir qu'au-dessus) — mais la mission demande juste
// « obstacle -> STOP + ordre STOP au suiveur », pas de contournement.
void obstacleAvoidanceMode()
{
  unsigned int super_min = 3;     // en dessous : mesure non fiable (zone aveugle)
  unsigned int distance_min = 10; // trop près -> reculer
  unsigned int distance_max = 45; // en dessous : obstacle
  unsigned int super_max = 400;   // au-dessus : pas d'écho (hors portée)

  if (left_is_obstacle && right_is_obstacle)
  {
    // ⚠ BUG d'origine : « distance_max <= distance_max » est toujours vrai.
    //   Il fallait sans doute « distance_value <= distance_max ».
    if (distance_value >= distance_min && distance_max <= distance_max)
    {
      if (turn_count >= 0)
      {
        motion_mode = TURNRIGHT;
        rgb.flashYellowColorRight();
        turn_count++;
      }
      else
      {
        motion_mode = TURNLEFT;
        rgb.flashYellowColorLeft();
        turn_count--;
      }
    }
    else
    {
      motion_mode = BACKWARD;
      rgb.flashYellowColorback();
    }
  }
  else if (left_is_obstacle && !right_is_obstacle)
  {
    motion_mode = TURNRIGHT;
    rgb.flashYellowColorRight();
    turn_count++;
  }
  else if (!left_is_obstacle && right_is_obstacle)
  {
    motion_mode = TURNLEFT;
    rgb.flashYellowColorLeft();
    turn_count--;
  }
  else
  {
    switch (obstacle_avoidance_flag)
    {
    case 0:   // en marche : obstacle frontal détecté par ultrasons ?
      if (distance_value < distance_max || distance_value > super_max)
      {
        obstacle_avoidance_flag = 1;
        motion_mode = STANDBY;
        rgb.brightYellowColor();
      }
      else
      {
        motion_mode = FORWARD;
        rgb.flashYellowColorFront();
      }
      break;
    case 1:   // bloqué : attendre que la voie se libère, reculer ou tourner
      if (distance_value >= distance_max && distance_value <= super_max)
      {
        obstacle_avoidance_flag = 0;
        motion_mode = FORWARD;
        rgb.flashYellowColorFront();
      }
      else if (distance_value >= super_min && distance_value <= distance_min)
      {
        motion_mode = BACKWARD;
        rgb.flashYellowColorback();
      }
      else
      {
        if (turn_count >= 0)
        {
          motion_mode = TURNRIGHT;
          rgb.flashYellowColorRight();
          turn_count++;
        }
        else
        {
          motion_mode = TURNLEFT;
          rgb.flashYellowColorLeft();
          turn_count--;
        }
      }
      break;
    default:
      break;
    }
  }
}

// [SUPPRIMER] Mode suivi (touche '1') : avance vers un objet détecté entre 3 et 35 cm,
// tourne vers le côté où l'IR voit quelque chose.
void followMode()
{
  unsigned int distance_min = 3;
  unsigned int distance_max = 35;

  switch (follow_flag)
  {
  case 0:   // attente 500 ms, puis recherche d'une cible
    if (millis() - follow_prev_time < 500)
    {
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    else if (millis() - follow_prev_time >= 500)
    {
      if (left_is_obstacle || right_is_obstacle)
      {
        follow_flag = 1;
      }
      else
      {
        if (distance_value > distance_min && distance_value < distance_max)
        {
          follow_flag = 2;
        }
        else
        {
          follow_prev_time = millis();
        }
      }
    }
    break;
  case 1:   // cible vue par l'IR : tourner vers elle
    if (left_is_obstacle && !right_is_obstacle)
    {
      rgb.flashGreenColorLeft();
      motion_mode = TURNLEFT;
    }
    else if (!left_is_obstacle && right_is_obstacle)
    {
      rgb.flashGreenColorRight();
      motion_mode = TURNRIGHT;
    }
    else if (left_is_obstacle && right_is_obstacle)
    {
      rgb.flashGreenColorFront();
      motion_mode = FORWARD;
    }
    else
    {
      follow_flag = 0;
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    break;
  case 2:   // cible vue par l'ultrason : avancer
    if (distance_value > distance_min && distance_value < distance_max)
    {
      rgb.flashGreenColorFront();
      motion_mode = FORWARD;
    }
    else
    {
      follow_flag = 0;
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    break;
  default:
    break;
  }
}

// [SUPPRIMER] Mode suivi inversé (touche '0') : copie quasi identique de followMode()
// où FORWARD devient BACKWARD (duplication de code).
void followMode2()
{
  unsigned int distance_min = 5;
  unsigned int distance_max = 35;

  switch (follow_flag)
  {
  case 0:
    if (millis() - follow_prev_time < 500)
    {
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    else if (millis() - follow_prev_time >= 500)
    {
      if (left_is_obstacle || right_is_obstacle)
      {
        follow_flag = 1;
      }
      else
      {
        if (distance_value > distance_min && distance_value < distance_max)
        {
          follow_flag = 2;
        }
        else
        {
          follow_prev_time = millis();
        }
      }
    }
    break;
  case 1:
    if (left_is_obstacle && !right_is_obstacle)
    {
      rgb.flashGreenColorLeft();
      motion_mode = TURNLEFT;
    }
    else if (!left_is_obstacle && right_is_obstacle)
    {
      rgb.flashGreenColorRight();
      motion_mode = TURNRIGHT;
    }
    else if (left_is_obstacle && right_is_obstacle)
    {
      rgb.flashGreenColorFront();
      motion_mode = BACKWARD;
    }
    else
    {
      follow_flag = 0;
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    break;
  case 2:
    if (distance_value > distance_min && distance_value < distance_max)
    {
      rgb.flashGreenColorFront();
      motion_mode = BACKWARD;
    }
    else
    {
      follow_flag = 0;
      motion_mode = STANDBY;
      rgb.brightGreenColor();
    }
    break;
  default:
    break;
  }
}

// [GARDER] ISR de l'écho ultrasons (PinChange sur A3).
// 1er appel (front montant) : on note l'heure et on se ré-attache sur le front descendant.
// 2e appel (front descendant) : durée aller-retour -> distance.
void measureDistance()
{
  if (measure_flag == 0)
  {
    measure_prev_time = micros();
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, FALLING);
    measure_flag = 1;
  }
  else if (measure_flag == 1)
  {
    // d(cm) = t(µs) × 0,017 : vitesse du son 340 m/s, divisée par 2 (aller-retour)
    distance_value = (micros() - measure_prev_time) * 0.017; //340.29 m/s / 2 -> (340.29*100 cm) /(1000*1000 us) / 2 = 0.0170145
    measure_flag = 2;
  }
}

// [GARDER] Déclenchement non bloquant d'une mesure toutes les 50 ms (20 Hz) :
// impulsion de 10 µs sur TRIG, la réponse arrive par interruption.
// Pas de timeout : si aucun écho ne revient, distance_value garde l'ancienne
// valeur -> à traiter pour le cas « capteur masqué » (analyse des limites, S8).
void getDistance()
{
  if (millis() - get_distance_prev_time > 50)
  {
    get_distance_prev_time = millis();
    measure_flag = 0;
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, RISING);
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
  }
}
