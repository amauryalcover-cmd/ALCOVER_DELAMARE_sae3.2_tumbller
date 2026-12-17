/*
 * SAE 3.2 - Robot auto-equilibre ELEGOO Tumbller V1.1 - Groupe A
 * Firmware epure a partir du firmware d'origine ELEGOO (20191012).
 * Version 1.3 (binome 5) : demarrage fiable (C4, C12), variables partagees
 * protegees (C2), mesure de tension corrigeable (COEF_CORRECTION_VBAT).
 * Version 1.4 : filtre de Kalman remplace par un filtre complementaire
 * (ComplementaryFilter.h/.cpp), calibration du gyroscope au demarrage (C14).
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
 *  - ComplementaryFilter.h/.cpp : estimation de l'angle d'inclinaison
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

// Copie de l'angle sans risque d'etre coupee par l'interruption (constat C2) :
// un float fait 4 octets, l'ISR peut le modifier pendant que loop() le lit.
float lireAngle()
{
  noInterrupts();
  float a = angle_filtre;
  interrupts();
  return a;
}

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
      float angle = lireAngle();
      if (balance_angle_min <= angle && angle <= balance_angle_max)
      {
        motion_mode = STANDBY;
        rgb.lightOff();
      }
    }
    break;
  case START:
    if (millis() - start_prev_time > DELAI_START_MS)
    {
      float angle = lireAngle();
      if (balance_angle_min <= angle && angle <= balance_angle_max)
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
  // Moteurs a l'arret avant de lancer l'interruption d'equilibre.
  // Remplace l'ancien test "millis() < 10 ms" de loop(), qui dependait de la duree du setup().
  motion_mode = STOP;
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
    Serial.println(lireAngle());
  }
#endif
  // Sequence de demarrage : passage en START une seule fois, 2 s apres la mise sous tension.
  // Correction des constats C4 et C12 :
  //  - C4 : l'ancien test "millis() - start_time == 2000" exigeait que loop() passe
  //    exactement a la milliseconde 2000. L'interruption d'equilibre dure environ 2 ms
  //    toutes les 5 ms : selon le robot, cette milliseconde peut etre sautee a chaque
  //    demarrage, et le robot reste alors en STOP, couche, sans jamais demarrer.
  //  - C12 : la logique d'origine (start_prev_time mis a jour sous condition, START
  //    force sans condition) est reecrite pour dire clairement ce qu'elle faisait :
  //    le redressement n'est lance que si l'angle est >= -22 deg (robot couche du
  //    bon cote) ; sinon il reste en STOP, LED rouges fixes.
  static bool demarrage_fait = false;
  if (!demarrage_fait && millis() >= INSTANT_DEMARRAGE_MS)
  {
    demarrage_fait = true;
    if (lireAngle() >= balance_angle_min)
    {
      start_prev_time = millis(); // laisse DELAI_START_MS aux moteurs pour redresser le robot
      motion_mode = START;
    }
    else
    {
      rgb.brightRedColor();
    }
  }
}