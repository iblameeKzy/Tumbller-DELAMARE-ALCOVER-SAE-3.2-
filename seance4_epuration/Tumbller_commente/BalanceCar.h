/*
 * =============================================================================
 *  BalanceCar.h — ASSERVISSEMENT D'ÉQUILIBRE (cœur du robot)     [GARDER — EX1]
 * =============================================================================
 *  Contenu :
 *   - réglages PID et du filtre de Kalman
 *   - commandes moteurs de base (carStop / carForward / carBack)
 *   - balanceCar() : routine appelée toutes les 5 ms (200 Hz) par MsTimer2
 *   - comptage des codeurs (interruptions)
 *   - carInitialize() : configuration matérielle + lancement du timer
 *
 *  Structure de la commande (3 boucles additionnées) :
 *
 *   angle (Kalman) ──► PD équilibre ──────────────┐   (toutes les 5 ms)
 *   vitesse codeurs ─► PI vitesse   ── − ─────────┼──► pwm_left / pwm_right ──► pont en H
 *   gyro Z, consigne ► PD rotation  ── ∓ ─────────┘   (vitesse & rotation : toutes les 40 ms)
 *
 *  RÈGLE D'OR de la SAÉ : rien de lent ne doit entrer dans balanceCar()
 *  (pas de Serial, pas de delay, pas de calcul de trame). Les ordres extérieurs
 *  passent uniquement par setting_car_speed / setting_turn_speed / motion_mode.
 *
 *  Pont en H : brochage AIN1 / PWMA / BIN1 / PWMB / STBY typique d'un TB6612FNG
 *  (référence À RELEVER sur la carte en séance 1 ; AIN2/BIN2 semblent câblés
 *  en dur, un seul fil de sens par moteur).
 * =============================================================================
 */
#include "MsTimer2.h"       // [GARDER] interruption périodique sur Timer2 (5 ms)
#include "KalmanFilter.h"   // [GARDER]
#include "I2Cdev.h"         // [GARDER] accès I2C utilisé par la librairie MPU6050
//#include "MPU6050_6Axis_MotionApps20.h"   // [SUPPRIMER] reste du mode DMP, déjà commenté

#include "MPU6050.h"        // [GARDER] centrale inertielle GY-521
#include "Wire.h"           // [GARDER] bus I2C matériel (A4 = SDA, A5 = SCL)
MPU6050 mpu;                // objet capteur (adresse I2C par défaut 0x68)
KalmanFilter kalmanfilter;  // objet filtre

//Setting PID parameters  (= gains des régulateurs — NE PAS TOUCHER pendant l'épuration)

double kp_balance = 55, kd_balance = 0.75;   // PD d'équilibre : proportionnel à l'angle, dérivé = gyro X
double kp_speed = 10, ki_speed = 0.26;       // PI de vitesse : ramène la vitesse des roues vers la consigne
double kp_turn = 2.5, kd_turn = 0.5;         // PD de rotation (⚠ kp_turn n'est JAMAIS utilisé)

//Setting MPU6050 calibration parameters
double angle_zero = 0;            //x axle angle calibration  (= angle d'équilibre réel ; 0 si le centre de gravité est bien centré)
double angular_velocity_zero = 0; //x axle angular velocity calibration (= offset gyro résiduel)

volatile unsigned long encoder_count_right_a = 0;  // impulsions codeur droit depuis le dernier cycle de 5 ms (écrit sous IT)
volatile unsigned long encoder_count_left_a = 0;   // impulsions codeur gauche depuis le dernier cycle de 5 ms (écrit sous IT)
int16_t ax, ay, az, gx, gy, gz;                    // mesures brutes du MPU6050 (accéléro et gyro, 16 bits signés)
// dt = période d'échantillonnage 5 ms ; paramètres du Kalman ; K1 ne sert qu'au filtre complémentaire inutilisé
float dt = 0.005, Q_angle = 0.001, Q_gyro = 0.005, R_angle = 0.5, C_0 = 1, K1 = 0.05;

int encoder_left_pulse_num_speed = 0;   // impulsions gauche (signées) cumulées sur 40 ms
int encoder_right_pulse_num_speed = 0;  // impulsions droite (signées) cumulées sur 40 ms
double speed_control_output = 0;        // sortie du PI de vitesse
double rotation_control_output = 0;     // sortie du PD de rotation
double speed_filter = 0;                // vitesse filtrée (passe-bas 1er ordre)
int speed_control_period_count = 0;     // compteur 0..7 : la boucle de vitesse tourne 1 fois sur 8 (40 ms)
double car_speed_integeral = 0;         // terme intégral du PI de vitesse (≈ position), borné à ±3000
double speed_filter_old = 0;            // mémoire du filtre passe-bas
int setting_car_speed = 0;              // ► CONSIGNE de vitesse d'avance (>0 avant). C'est ICI que la radio agira.
int setting_turn_speed = 0;             // ► CONSIGNE de rotation (>0 gauche). C'est ICI que la radio agira.
double pwm_left = 0;                    // commande moteur gauche, -255..+255 (signe = sens)
double pwm_right = 0;                   // commande moteur droit,  -255..+255
float kalmanfilter_angle;               // copie de l'angle filtré, lue par loop() (⚠ partagée avec l'ISR, non volatile)
// char balance_angle_min = -27;
// char balance_angle_max = 27;
char balance_angle_min = -22;           // au-delà de ±22° on considère le robot tombé -> STOP
char balance_angle_max = 22;            // (sert aussi de critère « verrouillage équilibre » pour le redressement)

// [GARDER] Arrêt des moteurs : PWM à 0, pont en H laissé actif (STBY = HIGH).
void carStop()
{
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, HIGH);
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

// [ADAPTER] Marche avant en boucle OUVERTE (sans équilibre). Jamais appelée dans le
// code d'origine, mais utile pour le balancier du redressement autonome (jalon 2).
void carForward(unsigned char speed)
{
  digitalWrite(AIN1, 0);
  digitalWrite(BIN1, 0);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

// [GARDER] Marche arrière en boucle OUVERTE. Utilisée par le mode rebond '4'
// (le robot recule brusquement pour se coucher). Utile aussi au jalon 2.
void carBack(unsigned char speed)
{
  digitalWrite(AIN1, 1);
  digitalWrite(BIN1, 1);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

// =============================================================================
// [GARDER] ROUTINE D'ASSERVISSEMENT — appelée par MsTimer2 toutes les 5 ms (ISR)
// =============================================================================
void balanceCar()
{
  // Réautorise les interruptions DANS l'ISR : indispensable car la lecture I2C
  // (Wire) et les codeurs ont besoin des interruptions pendant ce long calcul.
  sei();

  // --- 1) Codeurs : on ne lit que la voie A, le SENS est déduit du signe de la
  //        dernière commande PWM (pas de vraie lecture en quadrature).
  encoder_left_pulse_num_speed += pwm_left < 0 ? -encoder_count_left_a : encoder_count_left_a;
  encoder_right_pulse_num_speed += pwm_right < 0 ? -encoder_count_right_a : encoder_count_right_a;
  encoder_count_left_a = 0;
  encoder_count_right_a = 0;

  // --- 2) Acquisition IMU + filtrage de Kalman (200 Hz)
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  kalmanfilter.Angle(ax, ay, az, gx, gy, gz, dt, Q_angle, Q_gyro, R_angle, C_0, K1);
  kalmanfilter_angle = kalmanfilter.angle;

  // --- 3) PD d'équilibre : u = Kp·(angle − angle_zero) + Kd·(vitesse angulaire)
  double balance_control_output = kp_balance * (kalmanfilter_angle - angle_zero) + kd_balance * (kalmanfilter.Gyro_x - angular_velocity_zero);

  // --- 4) Boucles lentes : 1 passage sur 8 -> 40 ms (25 Hz)
  speed_control_period_count++;
  if (speed_control_period_count >= 8)
  {
    speed_control_period_count = 0;
    // vitesse moyenne des deux roues (impulsions / 40 ms)
    double car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5;
    encoder_left_pulse_num_speed = 0;
    encoder_right_pulse_num_speed = 0;
    // filtre passe-bas du 1er ordre : 70 % ancien + 30 % nouveau
    speed_filter = speed_filter_old * 0.7 + car_speed * 0.3;
    speed_filter_old = speed_filter;
    // intégrale de l'erreur (vitesse − consigne), saturée (anti-emballement)
    car_speed_integeral += speed_filter;
    car_speed_integeral += -setting_car_speed;
    car_speed_integeral = constrain(car_speed_integeral, -3000, 3000);
    // PI de vitesse
    speed_control_output = -kp_speed * speed_filter - ki_speed * car_speed_integeral;
    // PD de rotation : consigne de rotation + amortissement par le gyro Z
    rotation_control_output = setting_turn_speed + kd_turn * kalmanfilter.Gyro_z;
  }

  // --- 5) Mélange : même équilibre/vitesse sur les 2 roues, rotation en différentiel
  pwm_left = balance_control_output - speed_control_output - rotation_control_output;
  pwm_right = balance_control_output - speed_control_output + rotation_control_output;

  // saturation à la plage PWM 8 bits
  pwm_left = constrain(pwm_left, -255, 255);
  pwm_right = constrain(pwm_right, -255, 255);

  // --- 6) Sécurité chute : si |angle| > 22° (hors phases START/STOP) -> STOP
  if (motion_mode != START && motion_mode != STOP && (kalmanfilter_angle < balance_angle_min || balance_angle_max < kalmanfilter_angle))
  {
    motion_mode = STOP;
    carStop();
  }

  // --- 7) Application de la commande
  if (motion_mode == STOP && key_flag != '4')
  {
    // STOP normal : on remet à zéro l'intégrale et la consigne, moteurs coupés
    car_speed_integeral = 0;
    setting_car_speed = 0;
    pwm_left = 0;
    pwm_right = 0;
    carStop();
  }
  else if (motion_mode == STOP)
  {
    // STOP pendant le mode rebond '4' : on ne coupe PAS les moteurs, car loop()
    // est en train de les piloter en boucle ouverte (carBack). Astuce fragile,
    // à remplacer par un état explicite (ex. REDRESSEMENT) lors de la refonte.
    car_speed_integeral = 0;
    setting_car_speed = 0;
    pwm_left = 0;
    pwm_right = 0;
  }
  else
  {
    // Marche normale : signe -> broche de sens, valeur absolue -> PWM
    if (pwm_left < 0)
    {
      digitalWrite(AIN1, 1);
      analogWrite(PWMA_LEFT, -pwm_left);
    }
    else
    {
      digitalWrite(AIN1, 0);
      analogWrite(PWMA_LEFT, pwm_left);
    }
    if (pwm_right < 0)
    {
      digitalWrite(BIN1, 1);
      analogWrite(PWMB_RIGHT, -pwm_right);
    }
    else
    {
      digitalWrite(BIN1, 0);
      analogWrite(PWMB_RIGHT, pwm_right);
    }
  }
}

// [GARDER] ISR codeur droit (PinChange sur D4, chaque front) : +1 impulsion
void encoderCountRightA()
{
  encoder_count_right_a++;
}

// [GARDER] ISR codeur gauche (INT0 sur D2, chaque front) : +1 impulsion
void encoderCountLeftA()
{
  encoder_count_left_a++;
}

// [GARDER] Initialisation matérielle de la partie puissance + IMU, puis
// démarrage de l'interruption 5 ms. À appeler EN DERNIER dans setup().
void carInitialize()
{
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  carStop();
  Wire.begin();                 // bus I2C
  mpu.initialize();             // réveil du MPU6050, calibres par défaut (±2 g, ±250 °/s)
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A_PIN), encoderCountLeftA, CHANGE);
  attachPinChangeInterrupt(ENCODER_RIGHT_A_PIN, encoderCountRightA, CHANGE);
  MsTimer2::set(5, balanceCar); // période 5 ms -> 200 Hz
  MsTimer2::start();            // à partir d'ici, balanceCar() tourne en permanence
}
