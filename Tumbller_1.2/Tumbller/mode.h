// Etats de mouvement du robot
// STANDBY : en equilibre sur place | FORWARD, BACKWARD, TURNLEFT, TURNRIGHT : deplacements (jalon 3)
// STOP : moteurs coupes | START : demarrage, l'angle est verifie apres 2 s
enum MOTION_MODE
{
  STANDBY,
  FORWARD,
  BACKWARD,
  TURNLEFT,
  TURNRIGHT,
  STOP,
  START,
};
// volatile : variable partagee entre loop() et l'interruption balanceCar() (constat C2)
volatile MOTION_MODE motion_mode = START;
