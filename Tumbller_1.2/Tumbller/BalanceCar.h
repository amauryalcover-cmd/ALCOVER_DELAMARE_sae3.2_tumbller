/*
 * BalanceCar.h : asservissement d'equilibre.
 * balanceCar() est appelee toutes les 5 ms par le Timer2 (MsTimer2) :
 *  1. lecture de la centrale MPU6050 et calcul de l'angle (filtre de Kalman) ;
 *  2. regulateur PD d'angle ;
 *  3. une fois sur 8 (40 ms) : regulateur PI de vitesse (codeurs) et rotation (gyroscope Z) ;
 *  4. ecriture des PWM et du sens de chaque moteur, ou arret si le robot est tombe.
 * Code de regulation identique au firmware d'origine.
 */
#include "MsTimer2.h"
#include "KalmanFilter.h"
#include "I2Cdev.h"

#include "MPU6050.h"
#include "Wire.h"
MPU6050 mpu;
KalmanFilter kalmanfilter;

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
volatile float kalmanfilter_angle; // ecrit dans l'ISR, lu dans loop() : voir lireAngle()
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
  kalmanfilter.Angle(ax, ay, az, gx, gy, gz, DT_S, Q_ANGLE, Q_GYRO, R_ANGLE, C_0, K1);
  kalmanfilter_angle = kalmanfilter.angle;
  double balance_control_output = KP_EQUILIBRE * (kalmanfilter_angle - ANGLE_ZERO) + KD_EQUILIBRE * (kalmanfilter.Gyro_x - VITESSE_ANGULAIRE_ZERO);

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
    rotation_control_output = setting_turn_speed + KD_ROTATION * kalmanfilter.Gyro_z;
  }

  pwm_left = balance_control_output - speed_control_output - rotation_control_output;
  pwm_right = balance_control_output - speed_control_output + rotation_control_output;

  pwm_left = constrain(pwm_left, -PWM_MAX, PWM_MAX);
  pwm_right = constrain(pwm_right, -PWM_MAX, PWM_MAX);
  if (motion_mode != START && motion_mode != STOP && (kalmanfilter_angle < balance_angle_min || balance_angle_max < kalmanfilter_angle))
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
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A_PIN), encoderCountLeftA, CHANGE);
  attachPinChangeInterrupt(ENCODER_RIGHT_A_PIN, encoderCountRightA, CHANGE);
  MsTimer2::set(PERIODE_ISR_MS, balanceCar);
  MsTimer2::start();
}
