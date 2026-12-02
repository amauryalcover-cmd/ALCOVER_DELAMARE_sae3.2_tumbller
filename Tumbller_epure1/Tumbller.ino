/*
 * Tumbller - version épurée : auto-équilibrage uniquement
 * Dérivé du code ELEGOO Tumbller V1.1 (Tumbller_Code_20191012).
 * Supprimé : LED RGB, ultrasons, suivi, évitement d'obstacles, mesure batterie, bouton mode.
 */
#include <Arduino.h>
#include "PinChangeInt.h"
#include "Pins.h"
#include "mode.h"
#include "Command.h"
#include "BalanceCar.h"

unsigned long start_prev_time = 0;

// Gestion du démarrage / de l'arrêt (identique à l'original)
void setMotionState()
{
  switch (motion_mode)
  {
  case STOP:
    if (millis() - start_prev_time > 1000)
    {
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
      {
        motion_mode = STANDBY;
      }
    }
    break;
  case START:
    if (millis() - start_prev_time > 2000)
    {
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
      {
        car_speed_integeral = 0;
        motion_mode = STANDBY;
      }
      else
      {
        motion_mode = STOP;
        carStop();
      }
    }
    break;
  default:
    break;
  }
}

void keyEventHandle()
{
  if (key_value != '\0')
  {
    key_flag = key_value;

    switch (key_value)
    {
    case 's':
      motion_mode = STOP;
      carStop();
      break;
    case '4': // se coucher
      motion_mode = STOP;
      carBack(110);
      delay((kalmanfilter_angle - 30) * (kalmanfilter_angle - 30) / 8);
      carStop();
      start_prev_time = millis();
      break;
    case '5': // se relever et s'équilibrer
      if (millis() - start_prev_time > 500 && kalmanfilter_angle >= balance_angle_min)
      {
        start_prev_time = millis();
        motion_mode = START;
      }
      motion_mode = START;
      break;
    default:
      break;
    }
    if (key_flag == key_value)
    {
      key_value = '\0';
    }
  }
}

void setup()
{
  Serial.begin(9600);
  start_prev_time = millis();
  carInitialize();
}

void loop()
{
  getSerialData();
  keyEventHandle();
  setMotionState();

  static unsigned long print_time;
  if (millis() - print_time > 100)
  {
    print_time = millis();
    Serial.println(kalmanfilter.angle);
  }

  // Démarrage automatique : moteurs coupés 10 ms, puis équilibre à 2 s (comme l'original)
  static unsigned long start_time;
  static bool auto_started = false;
  if (millis() - start_time < 10)
  {
    motion_mode = STOP;
    carStop();
  }
  if (!auto_started && millis() - start_time >= 2000)
  {
    auto_started = true;
    key_value = '5';
  }
}
