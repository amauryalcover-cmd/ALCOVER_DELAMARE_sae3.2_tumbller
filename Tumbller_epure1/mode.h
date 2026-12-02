// Modes de mouvement (équilibre uniquement)
enum MOTION_MODE
{
  STANDBY,   // robot en équilibre sur place
  STOP,      // moteurs coupés (tombé / arrêté)
  START      // démarrage : le PID le redresse pendant 2 s
} motion_mode = START;
