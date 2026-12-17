/*
 * ComplementaryFilter.cpp : voir ComplementaryFilter.h pour le principe.
 */
#include "ComplementaryFilter.h"

const float SENSIBILITE_GYRO_LSB_PAR_DPS = 131.0; // MPU6050 a +/-250 deg/s
const float DEG_PAR_RAD = 57.29578;

void ComplementaryFilter::update(int16_t ay, int16_t az, int16_t gx, int16_t gz, float dt, float tau)
{
  // 1) Angle donne par l'accelerometre (pesanteur), en degres
  float angle_acc = atan2((float)ay, (float)az) * DEG_PAR_RAD;

  // 2) Vitesses angulaires en deg/s, en flottant (corrige le constat C1 :
  //    l'ancien "-gz / 131" etait une division entiere)
  Gyro_x = ((float)gx - gyro_x_decalage_lsb) / SENSIBILITE_GYRO_LSB_PAR_DPS;
  Gyro_z = -(float)gz / SENSIBILITE_GYRO_LSB_PAR_DPS;

  // 3) Premier echantillon : on part de l'angle de l'accelerometre
  //    (le Kalman partait de 0 et mettait du temps a converger)
  if (!initialise)
  {
    angle = angle_acc;
    initialise = true;
    return;
  }

  // 4) Fusion gyroscope (passe-haut) + accelerometre (passe-bas)
  float alpha = tau / (tau + dt);
  angle = alpha * (angle + Gyro_x * dt) + (1 - alpha) * angle_acc;
}
