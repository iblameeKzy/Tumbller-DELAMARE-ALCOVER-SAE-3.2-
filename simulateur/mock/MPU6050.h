/* MPU6050 simulé : les mesures viennent du modèle physique */
#ifndef MPU6050_SIM_H
#define MPU6050_SIM_H
#include <Arduino.h>
void sim_imu(int16_t *ax, int16_t *ay, int16_t *az, int16_t *gx, int16_t *gy, int16_t *gz);
class MPU6050 {
public:
  void initialize() {}
  void getMotion6(int16_t *ax, int16_t *ay, int16_t *az, int16_t *gx, int16_t *gy, int16_t *gz) { sim_imu(ax, ay, az, gx, gy, gz); }
};
#endif
