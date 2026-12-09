/*
 * SAE 3.2 - Robot auto-equilibre ELEGOO Tumbller V1.1 - Groupe A
 * Firmware epure a partir du firmware d'origine ELEGOO (20191012).
 *
 * Fonctions conservees : equilibre, surveillance batterie, LED d'etat,
 * mesure de distance par ultrasons (pour le jalon 3).
 * Fonctions supprimees : modes suivi et evitement, capteurs IR lateraux,
 * animations LED, commandes Bluetooth, bouton MODE.
 *
 * Organisation :
 *  - config.h      : constantes reglables (gains, seuils, delais)
 *  - Pins.h        : affectation des broches
 *  - mode.h        : etats de mouvement du robot
 *  - BalanceCar.h  : asservissement d'equilibre (interruption toutes les 5 ms)
 *  - Rgb.h         : LED d'etat
 *  - Ultrasonic.h  : mesure de distance
 *  - voltage.h     : surveillance de la tension batterie
 * L'ordre des #include ci-dessous compte : chaque fichier utilise ceux d'avant.
 */
#include <Arduino.h>
#include "PinChangeInt.h"
#include "Pins.h"
#include "config.h"
#include "mode.h"
#include "BalanceCar.h"
#include "Rgb.h"
#include "Ultrasonic.h"
#include "voltage.h"

unsigned long start_prev_time = 0; // instant de reference des transitions STOP et START

// Machine a etats de mouvement : consignes de vitesse et transitions STOP / START
void setMotionState()
{
  switch (motion_mode)
  {
  case FORWARD:
    setting_car_speed = VITESSE_AVANCE;
    setting_turn_speed = 0;
    break;
  case BACKWARD:
    setting_car_speed = -VITESSE_AVANCE;
    setting_turn_speed = 0;
    break;
  case TURNLEFT:
    setting_car_speed = 0;
    setting_turn_speed = VITESSE_ROTATION;
    break;
  case TURNRIGHT:
    setting_car_speed = 0;
    setting_turn_speed = -VITESSE_ROTATION;
    break;
  case STANDBY:
    setting_car_speed = 0;
    setting_turn_speed = 0;
    break;
  case STOP:
    if (millis() - start_prev_time > DELAI_STOP_VERS_EQUILIBRE_MS)
    {
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
      {
        motion_mode = STANDBY;
        rgb.lightOff();
      }
    }
    break;
  case START:
    if (millis() - start_prev_time > DELAI_START_MS)
    {
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
      {
        car_speed_integeral = 0;
        setting_car_speed = 0;
        motion_mode = STANDBY;
        rgb.lightOff();
      }
      else
      {
        motion_mode = STOP;
        carStop();
        rgb.brightRedColor();
      }
    }
    break;
  default:
    break;
  }
}

void setup()
{

  Serial.begin(9600);
  ultrasonicInit();
  rgb.initialize();
  voltageInit();
  start_prev_time = millis();
  carInitialize();
}
// Taches de fond, sans contrainte de temps (l'equilibre tourne dans l'interruption)
void loop()
{
  getDistance();
  voltageMeasure();
  setMotionState();
  rgb.blink(PERIODE_CLIGNOTEMENT_MS);
#if AFFICHAGE_ANGLE_SERIE
  static unsigned long print_time;
  if (millis() - print_time > PERIODE_AFFICHAGE_MS)
  {
    print_time = millis();
    Serial.println(kalmanfilter.angle);
  }
#endif
  // Sequence de demarrage d'origine : arret pendant les 10 premieres ms
  static unsigned long start_time;
  if (millis() - start_time < 10)
  {
    motion_mode = STOP;
    carStop();
  }
  if (millis() - start_time == INSTANT_DEMARRAGE_MS) // passage en mode START, comme l'ancienne commande '5'
  {
    if (millis() - start_prev_time > 500 && kalmanfilter_angle >= balance_angle_min)
    {
      start_prev_time = millis();
    }
    motion_mode = START;
  }
}