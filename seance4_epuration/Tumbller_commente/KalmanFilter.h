/*
 * =============================================================================
 *  KalmanFilter.h — Fusion gyroscope + accéléromètre pour estimer l'angle
 * =============================================================================
 *  [GARDER — cœur de l'équilibre, ne pas modifier le calcul (EX1)]
 *  Appelé à 200 Hz depuis balanceCar() (interruption 5 ms).
 *  Sorties utilisées par le reste du code : angle (°), Gyro_x (°/s), Gyro_z (°/s).
 *  À supprimer : Yiorderfilter (filtre complémentaire jamais appelé), angle6,
 *  Gyro_y, accelz (jamais utilisés), paramètre K1 (passé mais inutilisé).
 * =============================================================================
 */
#ifndef KalmanFilter_h
#define KalmanFilter_h

#if defined(ARDUINO) && (ARDUINO >= 100)
#include <Arduino.h>
#else
#include <WProgram.h>
#endif

class KalmanFilter
{
public:
  void Yiorderfilter(float angle_m, float gyro_m,float dt,float K1);   // [SUPPRIMER] filtre complémentaire du 1er ordre, jamais appelé
  void Kalman_Filter(double angle_m, double gyro_m,float dt,float Q_angle,float Q_gyro,float R_angle,float C_0); // [GARDER] Kalman 2 états (angle, biais gyro)
  void Angle(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0, float K1); // [GARDER] point d'entrée : brut MPU6050 -> angle filtré
  float Gyro_x, Gyro_y, Gyro_z;   // vitesses angulaires en °/s (Gyro_y jamais calculée -> [SUPPRIMER])
  float accelz = 0;               // [SUPPRIMER] inutilisé
  float angle;                    // [GARDER] angle d'inclinaison filtré (°), 0 = vertical
  float angle6;                   // [SUPPRIMER] sortie du filtre complémentaire inutilisé
private:
  float angle_err, q_bias;        // innovation et biais estimé du gyroscope
  float Pdot[4] = { 0, 0, 0, 0};  // dérivée de la matrice de covariance
  float P[2][2] = {{ 1, 0 }, { 0, 1 }}; // matrice de covariance de l'erreur d'estimation
  float PCt_0, PCt_1, E, K_0, K_1, t_0, t_1; // intermédiaires de calcul (gain de Kalman K_0, K_1)
  float angle_dot;                // vitesse angulaire corrigée du biais (calculée, jamais lue)
};

#endif
