/*
 * =============================================================================
 *  filtre_kalman.h — Estimation de l'angle d'inclinaison (filtre de Kalman)
 * =============================================================================
 *  Repris de KalmanFilter.h/.cpp d'origine, calcul STRICTEMENT identique.
 *  Supprimé : filtre complémentaire Yiorderfilter (jamais appelé), angle6,
 *  Gyro_y, accelz, angle_dot, paramètres inutilisés (gy, K1).
 *
 *  Modèle à 2 états : x = [angle ; biais du gyroscope]
 *   prédiction : angle += (gyro − biais)·dt
 *   correction : recalage sur l'angle donné par l'accéléromètre (atan2)
 * =============================================================================
 */
#ifndef FILTRE_KALMAN_H
#define FILTRE_KALMAN_H

#include <Arduino.h>

class FiltreKalman
{
public:
  // Mesures brutes MPU6050 -> angle (°), gyroX (°/s), gyroZ (°/s)
  void mettreAJour(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gz);

  float angle = 0;   // inclinaison filtrée (°), 0 = vertical
  float gyroX = 0;   // vitesse de tangage (°/s)
  float gyroZ = 0;   // vitesse de lacet (°/s)

private:
  void kalman(double angle_m, double gyro_m, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0);

  float angle_err = 0, q_bias = 0;
  float Pdot[4] = {0, 0, 0, 0};
  float P[2][2] = {{1, 0}, {0, 1}};
  float PCt_0 = 0, PCt_1 = 0, E = 0, K_0 = 0, K_1 = 0, t_0 = 0, t_1 = 0;
};

#endif
