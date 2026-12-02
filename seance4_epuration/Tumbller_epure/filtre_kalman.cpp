/*
 * filtre_kalman.cpp — voir filtre_kalman.h. Calcul identique à l'original.
 */
#include "filtre_kalman.h"
#include "config.h"

void FiltreKalman::kalman(double angle_m, double gyro_m, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0)
{
  // 1) prédiction par intégration du gyroscope corrigé du biais
  angle += (gyro_m - q_bias) * dt;
  // 2) innovation : angle accéléromètre − angle prédit
  angle_err = angle_m - angle;
  // 3) propagation de la covariance
  Pdot[0] = Q_angle - P[0][1] - P[1][0];
  Pdot[1] = -P[1][1];
  Pdot[2] = -P[1][1];
  Pdot[3] = Q_gyro;
  P[0][0] += Pdot[0] * dt;
  P[0][1] += Pdot[1] * dt;
  P[1][0] += Pdot[2] * dt;
  P[1][1] += Pdot[3] * dt;
  // 4) gain de Kalman
  PCt_0 = C_0 * P[0][0];
  PCt_1 = C_0 * P[1][0];
  E = R_angle + C_0 * PCt_0;
  K_0 = PCt_0 / E;
  K_1 = PCt_1 / E;
  // 5) mise à jour de la covariance
  t_0 = PCt_0;
  t_1 = C_0 * P[0][1];
  P[0][0] -= K_0 * t_0;
  P[0][1] -= K_0 * t_1;
  P[1][0] -= K_1 * t_0;
  P[1][1] -= K_1 * t_1;
  // 6) correction de l'angle et du biais
  angle += K_0 * angle_err;
  q_bias += K_1 * angle_err;
}

void FiltreKalman::mettreAJour(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gz)
{
  (void)ax;   // l'accélération X n'intervient pas (axe de tangage = X)
  float angleAccel = atan2(ay, az) * RAD_VERS_DEG;
  gyroX = (gx - GYRO_X_OFFSET_BRUT) / GYRO_LSB_PAR_DEG_S;
  kalman(angleAccel, gyroX, DT_ECHANTILLON, KALMAN_Q_ANGLE, KALMAN_Q_GYRO, KALMAN_R_ANGLE, KALMAN_C_0);
  // ⚠ Division ENTIÈRE conservée volontairement (anomalie A4 du code d'origine) :
  // résolution de 1 °/s. La corriger change le réglage de la rotation ->
  // à faire séparément, après non-régression, avec essai documenté.
  gyroZ = -gz / GYRO_LSB_PAR_DEG_S;
}
