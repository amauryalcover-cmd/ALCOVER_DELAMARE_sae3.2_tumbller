/*
 * voltage.h : surveillance de la tension batterie, une fois par seconde.
 * Mesure sur A2 a travers le pont diviseur 10 kOhm / 1,5 kOhm, reference interne 1,1 V.
 *  - au-dessus de 7,8 V : batterie correcte ;
 *  - entre 7,0 et 7,8 V : LED rouges clignotantes quand le robot est a l'arret ;
 *  - en dessous de 7,0 V : moteurs coupes (etat STOP, STBY a 0).
 */
int low_voltage_flag = 1;
unsigned long vol_measure_time = 0;
void voltageInit()
{
  analogReference(INTERNAL);
}
void voltageMeasure()
{
  if (millis() - vol_measure_time > PERIODE_MESURE_TENSION_MS)
  {
    vol_measure_time = millis();
    double voltage = (analogRead(VOL_MEASURE_PIN) * VREF_ADC_V / 1024) * ((R_HAUT_KOHM + R_BAS_KOHM) / R_BAS_KOHM)
                     * COEF_CORRECTION_VBAT;
#if AFFICHAGE_ANGLE_SERIE
    Serial.print("Vbat=");
    Serial.println(voltage);
#endif
    if (voltage > TENSION_PLEINE_V)
    {
      if (low_voltage_flag == 1)
      {
        rgb.lightOff();
        digitalWrite(STBY_PIN,HIGH);
      }
      low_voltage_flag = 0;
    }
    else
    {
      if (voltage < TENSION_COUPURE_V) // batterie trop faible : coupure des moteurs
      {
        motion_mode = STOP;
        digitalWrite(STBY_PIN,LOW);
      }
      if (motion_mode == STANDBY || motion_mode == STOP || motion_mode == START)
      {
        rgb.flashRedColor();
      }
      low_voltage_flag = 1;
    }
  }
}
