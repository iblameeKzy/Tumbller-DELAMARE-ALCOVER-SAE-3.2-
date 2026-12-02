/*
 * =============================================================================
 *  KalmanFilter.cpp — Estimation de l'angle d'inclinaison (axe de tangage)
 * =============================================================================
 *  Modèle à 2 états : x = [angle ; biais_gyro]
 *   Prédiction : angle += (gyro - biais) * dt        (intégration du gyroscope)
 *   Correction : on recale avec l'angle mesuré par l'accéléromètre (atan2),
 *                bruité mais sans dérive.
 *   Q_angle, Q_gyro : bruit de processus ; R_angle : bruit de mesure de l'accéléro.
 *   Réglage d'origine (BalanceCar.h) : Q_angle=0,001  Q_gyro=0,005  R_angle=0,5  C_0=1
 * =============================================================================
 */
#include "KalmanFilter.h"

// [SUPPRIMER] Filtre complémentaire : angle6 = K1*accéléro + (1-K1)*(angle6 + gyro*dt).
// Jamais appelé dans le projet (alternative au Kalman, utile seulement pour comparaison).
void KalmanFilter::Yiorderfilter(float angle_m, float gyro_m,float dt,float K1) {
  angle6 = K1 * angle_m + (1 - K1) * (angle6 + gyro_m * dt);
}

// [GARDER] Une itération du filtre de Kalman (appelée toutes les 5 ms).
void KalmanFilter::Kalman_Filter(double angle_m, double gyro_m,float dt,float Q_angle,float Q_gyro,float R_angle,float C_0) {
  // 1) Prédiction de l'angle par intégration du gyroscope corrigé du biais
  angle += (gyro_m - q_bias) * dt;
  // 2) Innovation : écart entre l'angle mesuré (accéléro) et l'angle prédit
  angle_err = angle_m - angle;
  // 3) Propagation de la covariance P (forme discrétisée de Pdot = A.P + P.A' + Q)
  Pdot[0] = Q_angle - P[0][1] - P[1][0];
  Pdot[1] = - P[1][1];
  Pdot[2] = - P[1][1];
  Pdot[3] = Q_gyro;
  P[0][0] += Pdot[0] * dt;
  P[0][1] += Pdot[1] * dt;
  P[1][0] += Pdot[2] * dt;
  P[1][1] += Pdot[3] * dt;
  // 4) Calcul du gain de Kalman K = P.C' / (C.P.C' + R)
  PCt_0 = C_0 * P[0][0];
  PCt_1 = C_0 * P[1][0];
  E = R_angle + C_0 * PCt_0;
  K_0 = PCt_0 / E;
  K_1 = PCt_1 / E;
  // 5) Mise à jour de la covariance P = (I - K.C).P
  t_0 = PCt_0;
  t_1 = C_0 * P[0][1];
  P[0][0] -= K_0 * t_0;
  P[0][1] -= K_0 * t_1;
  P[1][0] -= K_1 * t_0;
  P[1][1] -= K_1 * t_1;
  // 6) Correction des états : angle et biais du gyroscope
  angle += K_0 * angle_err;
  q_bias += K_1 * angle_err;
  angle_dot = gyro_m - q_bias;   // vitesse angulaire débiaisée (non utilisée ailleurs)
}

// [GARDER] Conversion des mesures brutes du MPU6050 puis filtrage.
void KalmanFilter::Angle(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0, float K1) {
  // Angle mesuré par l'accéléromètre : atan2(ay, az) en radians, *57,3 -> degrés (180/π)
  float Angle = atan2(ay , az) * 57.3;
  // Gyro X : 131 LSB par °/s (calibre ±250 °/s) ; 128,1 = offset du gyro mesuré par ELEGOO
  // (valeur propre à UN capteur : à recalibrer sur votre robot -> constante nommée)
  Gyro_x = (gx - 128.1) / 131;
  Kalman_Filter(Angle, Gyro_x, dt, Q_angle, Q_gyro, R_angle, C_0);
  // Gyro Z (lacet, sert à la régulation de rotation).
  // ⚠ -gz / 131 est une division ENTIÈRE (int16 / int) : résolution 1 °/s seulement.
  //   Bug d'origine, mais le corriger (131.0) change le réglage du PD de rotation :
  //   à ne faire qu'APRÈS les tests de non-régression, et en le documentant.
  Gyro_z = -gz / 131;
}
