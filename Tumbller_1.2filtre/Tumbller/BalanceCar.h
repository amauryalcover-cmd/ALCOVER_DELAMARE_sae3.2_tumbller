/*
 * BalanceCar.h : asservissement d'equilibre.
 * balanceCar() est appelee toutes les 5 ms par le Timer2 (MsTimer2) :
 *  1. lecture de la centrale MPU6050 et calcul de l'angle (filtre complementaire) ;
 *  2. regulateur PD d'angle ;
 *  3. une fois sur 8 (40 ms) : regulateur PI de vitesse (codeurs) et rotation (gyroscope Z) ;
 *  4. ecriture des PWM et du sens de chaque moteur, ou arret si le robot est tombe.
 * Code de regulation identique au firmware d'origine ; seul le filtre a change.
 */
#include "MsTimer2.h"
#include "ComplementaryFilter.h"
#include "I2Cdev.h"

#include "MPU6050.h"
#include "Wire.h"
MPU6050 mpu;
ComplementaryFilter filtre;

// Impulsions des codeurs comptees par interruption (voie A uniquement)
volatile unsigned long encoder_count_right_a = 0;
volatile unsigned long encoder_count_left_a = 0;
int16_t ax, ay, az, gx, gy, gz;

int encoder_left_pulse_num_speed = 0;
int encoder_right_pulse_num_speed = 0;
double speed_control_output = 0;
double rotation_control_output = 0;
double speed_filter = 0;
int speed_control_period_count = 0;
double car_speed_integeral = 0;
double speed_filter_old = 0;
int setting_car_speed = 0;
int setting_turn_speed = 0;
double pwm_left = 0;
double pwm_right = 0;
volatile float angle_filtre; // ecrit dans l'ISR, lu dans loop() : voir lireAngle()
const float balance_angle_min = -ANGLE_LIMITE_DEG;
const float balance_angle_max = ANGLE_LIMITE_DEG;

// Arret des moteurs (PWM a 0, pont en H valide)
void carStop()
{
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, HIGH);
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

void carForward(unsigned char speed)
{
  digitalWrite(AIN1, 0);
  digitalWrite(BIN1, 0);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

void carBack(unsigned char speed)
{
  digitalWrite(AIN1, 1);
  digitalWrite(BIN1, 1);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

void balanceCar()
{
  sei(); // reautorise les interruptions : necessaire pour la lecture I2C (Wire) dans l'ISR
  encoder_left_pulse_num_speed += pwm_left < 0 ? -encoder_count_left_a : encoder_count_left_a;
  encoder_right_pulse_num_speed += pwm_right < 0 ? -encoder_count_right_a : encoder_count_right_a;
  encoder_count_left_a = 0;
  encoder_count_right_a = 0;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  filtre.update(ay, az, gx, gz, DT_S, TAU_FILTRE_S);
  angle_filtre = filtre.angle;
  double balance_control_output = KP_EQUILIBRE * (angle_filtre - ANGLE_ZERO) + KD_EQUILIBRE * (filtre.Gyro_x - VITESSE_ANGULAIRE_ZERO);

  speed_control_period_count++;
  if (speed_control_period_count >= NB_PERIODES_VITESSE)
  {
    speed_control_period_count = 0;
    double car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5;
    encoder_left_pulse_num_speed = 0;
    encoder_right_pulse_num_speed = 0;
    speed_filter = speed_filter_old * COEF_FILTRE_VITESSE + car_speed * (1 - COEF_FILTRE_VITESSE);
    speed_filter_old = speed_filter;
    car_speed_integeral += speed_filter;
    car_speed_integeral += -setting_car_speed;
    car_speed_integeral = constrain(car_speed_integeral, -LIMITE_INTEGRALE_VITESSE, LIMITE_INTEGRALE_VITESSE);
    speed_control_output = -KP_VITESSE * speed_filter - KI_VITESSE * car_speed_integeral;
    rotation_control_output = setting_turn_speed + KD_ROTATION * filtre.Gyro_z;
  }

  pwm_left = balance_control_output - speed_control_output - rotation_control_output;
  pwm_right = balance_control_output - speed_control_output + rotation_control_output;

  pwm_left = constrain(pwm_left, -PWM_MAX, PWM_MAX);
  pwm_right = constrain(pwm_right, -PWM_MAX, PWM_MAX);
  if (motion_mode != START && motion_mode != STOP && (angle_filtre < balance_angle_min || balance_angle_max < angle_filtre))
  {
    motion_mode = STOP;
    carStop();
  }

  if (motion_mode == STOP)
  {
    car_speed_integeral = 0;
    setting_car_speed = 0;
    pwm_left = 0;
    pwm_right = 0;
    carStop();
  }
  else
  {
    if (pwm_left < 0)
    {
      digitalWrite(AIN1, 1);
      analogWrite(PWMA_LEFT, -pwm_left);
    }
    else
    {
      digitalWrite(AIN1, 0);
      analogWrite(PWMA_LEFT, pwm_left);
    }
    if (pwm_right < 0)
    {
      digitalWrite(BIN1, 1);
      analogWrite(PWMB_RIGHT, -pwm_right);
    }
    else
    {
      digitalWrite(BIN1, 0);
      analogWrite(PWMB_RIGHT, pwm_right);
    }
  }
}

void encoderCountRightA()
{
  encoder_count_right_a++;
}

void encoderCountLeftA()
{
  encoder_count_left_a++;
}

// Mesure du decalage du gyroscope X, robot immobile (avant le lancement de l'ISR)
void calibrerGyroscope()
{
  filtre.gyro_x_decalage_lsb = GYRO_X_DECALAGE_DEFAUT_LSB;
#if CALIBRATION_GYRO_AU_DEMARRAGE
  long somme = 0;
  int16_t gx_min = 32767, gx_max = -32768;
  for (int i = 0; i < NB_ECHANTILLONS_CALIBRATION; i++)
  {
    int16_t gx_mesure = mpu.getRotationX();
    somme += gx_mesure;
    if (gx_mesure < gx_min) gx_min = gx_mesure;
    if (gx_mesure > gx_max) gx_max = gx_mesure;
    delay(2);
  }
  float moyenne = (float)somme / NB_ECHANTILLONS_CALIBRATION;
  // Mesure gardee seulement si le robot n'a pas bouge pendant la calibration
  if ((gx_max - gx_min) < ECART_MAX_CALIBRATION_LSB)
  {
    filtre.gyro_x_decalage_lsb = moyenne;
  }
#endif
#if AFFICHAGE_ANGLE_SERIE
  Serial.print("Decalage gyro X (LSB)=");
  Serial.println(filtre.gyro_x_decalage_lsb);
#endif
}

void carInitialize()
{
  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  carStop();
  Wire.begin();
  mpu.initialize();
  calibrerGyroscope();
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A_PIN), encoderCountLeftA, CHANGE);
  attachPinChangeInterrupt(ENCODER_RIGHT_A_PIN, encoderCountRightA, CHANGE);
  MsTimer2::set(PERIODE_ISR_MS, balanceCar);
  MsTimer2::start();
}
