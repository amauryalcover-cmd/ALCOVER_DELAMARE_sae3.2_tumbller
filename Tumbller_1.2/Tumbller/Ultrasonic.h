/*
 * Ultrasonic.h : mesure de distance par le capteur a ultrasons (module SR04).
 * La mesure est lancee toutes les 50 ms par getDistance() ; la duree de l'echo
 * est mesuree par interruption sur ECHO_PIN (measureDistance()).
 * Resultat dans distance_value, en cm. Sert au robot maitre au jalon 3.
 */
char measure_flag = 0;
double distance_value = 0;
unsigned long measure_prev_time = 0;
unsigned long get_distance_prev_time = 0;

void ultrasonicInit()
{
  pinMode(ECHO_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  // Capteurs IR lateraux non utilises. Sur le schema, la cathode des LED IR
  // est reliee a D9 (anode au 5 V par 2 kOhm) : D9 a l'etat haut = LED eteintes.
  pinMode(IR_SEND_PIN, OUTPUT);
  digitalWrite(IR_SEND_PIN, HIGH);
}

void measureDistance()
{
  if (measure_flag == 0)
  {
    measure_prev_time = micros();
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, FALLING);
    measure_flag = 1;
  }
  else if (measure_flag == 1)
  {
    distance_value = (micros() - measure_prev_time) * CM_PAR_US_ALLER_RETOUR;
    measure_flag = 2;
  }
}

void getDistance()
{
  if (millis() - get_distance_prev_time > PERIODE_ULTRASONS_MS)
  {
    get_distance_prev_time = millis();
    measure_flag = 0;
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, RISING);
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
  }
}
