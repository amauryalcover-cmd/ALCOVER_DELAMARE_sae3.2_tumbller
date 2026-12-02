// Commandes série (moniteur série 9600 bauds ou Bluetooth)
//   '4' : le robot se couche doucement
//   '5' : le robot se relève et s'équilibre
//   's' : arrêt des moteurs
char key_value = '\0';
char key_flag = '\0';

void getSerialData()
{
  if (Serial.available())
  {
    char c = Serial.read();
    if (c == '4' || c == '5' || c == 's')
    {
      key_value = c;
    }
  }
}
