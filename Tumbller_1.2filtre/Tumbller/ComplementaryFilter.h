/*
 * ComplementaryFilter.h : estimation de l'angle d'inclinaison par filtre complementaire.
 * Remplace le filtre de Kalman du firmware d'origine (KalmanFilter.h/.cpp).
 *
 * Principe : le gyroscope est precis a court terme mais derive une fois integre,
 * l'accelerometre donne le bon angle en moyenne mais il est bruite (mouvements,
 * vibrations des moteurs). On garde les variations rapides du gyroscope (passe-haut)
 * et la valeur moyenne de l'accelerometre (passe-bas), avec la meme coupure :
 *
 *   angle = alpha * (angle + Gyro_x * dt) + (1 - alpha) * angle_accelerometre
 *   alpha = tau / (tau + dt)      (tau = 0,5 s et dt = 5 ms : alpha = 0,990, coupure ~0,3 Hz)
 *
 * Sorties identiques a l'ancien filtre (angle, Gyro_x, Gyro_z) : la regulation
 * de BalanceCar.h n'a pas change.
 */
#ifndef ComplementaryFilter_h
#define ComplementaryFilter_h

#include <Arduino.h>

class ComplementaryFilter
{
public:
  float angle = 0;   // angle d'inclinaison filtre, en degres
  float Gyro_x = 0;  // vitesse d'inclinaison, en deg/s (entree du PD d'angle)
  float Gyro_z = 0;  // vitesse de rotation autour de z, en deg/s (entree de la rotation)
  float gyro_x_decalage_lsb = 0; // decalage du gyroscope X, en LSB (mesure au demarrage)

  // A appeler a chaque periode de l'interruption (dt en s, tau en s)
  void update(int16_t ay, int16_t az, int16_t gx, int16_t gz, float dt, float tau);

private:
  bool initialise = false;
};

#endif
