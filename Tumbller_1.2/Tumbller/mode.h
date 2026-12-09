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
} motion_mode = START;
