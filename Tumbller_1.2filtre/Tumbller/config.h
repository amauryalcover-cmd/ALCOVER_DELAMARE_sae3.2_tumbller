/*
 * config.h : toutes les constantes reglables du programme, avec leur unite.
 * Valeurs identiques au firmware d'origine ELEGOO (20191012).
 * Ne modifier une valeur qu'avec un essai d'equilibre derriere (tests T1 et T2).
 */
#ifndef config_h
#define config_h

// ---- Cadence de l'asservissement ----
const int   PERIODE_ISR_MS = 5;          // periode de l'interruption balanceCar() (Timer2)
const float DT_S = 0.005;                // pas du filtre, en s : doit valoir PERIODE_ISR_MS / 1000
const int   NB_PERIODES_VITESSE = 8;     // boucles vitesse et rotation executees 1 fois sur 8 (40 ms)

// ---- Regulateur d'angle (PD) ----
const float KP_EQUILIBRE = 55;           // gain proportionnel, en pas de PWM par degre
const float KD_EQUILIBRE = 0.75;         // gain derive, en pas de PWM par deg/s

// ---- Regulateur de vitesse (PI, entree = impulsions codeurs) ----
const float KP_VITESSE = 10;
const float KI_VITESSE = 0.26;
const float COEF_FILTRE_VITESSE = 0.7;   // filtre passe-bas : nouvelle = 0,7 x ancienne + 0,3 x mesure
const int   LIMITE_INTEGRALE_VITESSE = 3000;

// ---- Regulateur de rotation (gyroscope axe Z) ----
const float KD_ROTATION = 0.5;           // gain sur la vitesse de rotation

// ---- Calibration de la centrale inertielle ----
const float ANGLE_ZERO = 0;              // decalage d'angle, en degres
const float VITESSE_ANGULAIRE_ZERO = 0;  // decalage du gyroscope X, en deg/s

// ---- Filtre complementaire (remplace le filtre de Kalman) ----
const float TAU_FILTRE_S = 0.5;          // constante de temps, en s (alpha = 0,990, coupure ~0,3 Hz)
                                         // plus grand : moins de bruit mais derive corrigee plus lentement
                                         // plus petit : derive corrigee plus vite mais plus de vibrations
const float GYRO_X_DECALAGE_DEFAUT_LSB = 128.1; // decalage du gyroscope X du firmware d'origine (constat C14)

// ---- Calibration du gyroscope au demarrage ----
// Le Kalman estimait seul le decalage du gyroscope ; le filtre complementaire non.
// On le mesure donc a chaque mise sous tension, robot IMMOBILE (couche sur sa bequille).
// Si le robot bouge pendant la mesure, la valeur par defaut ci-dessus est gardee.
#define CALIBRATION_GYRO_AU_DEMARRAGE 1  // 1 = active, 0 = valeur par defaut
const int   NB_ECHANTILLONS_CALIBRATION = 200;  // 200 x 2 ms = 0,4 s
const float ECART_MAX_CALIBRATION_LSB = 300;    // au-dela (~2,3 deg/s d'ecart), le robot a bouge : mesure rejetee

// ---- Securites ----
const float ANGLE_LIMITE_DEG = 22;       // au-dela de +/- 22 degres, le robot est considere tombe : moteurs coupes
const int   PWM_MAX = 255;               // limite de la commande moteur (analogWrite 8 bits)

// ---- Surveillance de la batterie ----
const float TENSION_PLEINE_V = 7.8;      // au-dessus : batterie correcte
const float TENSION_COUPURE_V = 7.0;     // en dessous : moteurs coupes
const float VREF_ADC_V = 1.1;            // reference interne du convertisseur (analogReference(INTERNAL))
const float R_HAUT_KOHM = 10;            // pont diviseur de mesure (R7)
const float R_BAS_KOHM = 1.5;            // pont diviseur de mesure (R8)
const unsigned long PERIODE_MESURE_TENSION_MS = 1000;
// Correction de la mesure de tension, propre a CHAQUE robot.
// La reference interne "1,1 V" de l'ATmega328P varie de 1,0 a 1,2 V d'une puce a l'autre,
// donc la tension calculee peut etre fausse de +/- 10 %. Si elle est sous-estimee,
// le robot se croit sous 7,0 V et coupe les moteurs alors que la batterie est bonne.
// Reglage : COEF = tension mesuree au multimetre / tension affichee "Vbat=" au moniteur serie.
const float COEF_CORRECTION_VBAT = 1.0;

// ---- Consignes de deplacement (utilisees au jalon 3) ----
const int VITESSE_AVANCE = 40;           // consigne de vitesse, en impulsions codeurs par periode de 40 ms
const int VITESSE_ROTATION = 50;         // consigne de rotation

// ---- Sequence de demarrage ----
const unsigned long DELAI_STOP_VERS_EQUILIBRE_MS = 1000;  // en STOP : reprise de l'equilibre si le robot est droit depuis 1 s
const unsigned long DELAI_START_MS = 2000;                 // en START : verification de l'angle apres 2 s
const unsigned long INSTANT_DEMARRAGE_MS = 2000;           // passage automatique en START 2 s apres la mise sous tension

// ---- Affichage de l'angle sur le port serie (moniteur serie, 9600 bauds) ----
// 1 = l'angle est envoye toutes les 100 ms (utile pour les tests au PC)
// 0 = rien n'est envoye : a mettre au jalon 3, le port serie servira a l'ESP32
#define AFFICHAGE_ANGLE_SERIE 1

// ---- Divers ----
const unsigned long PERIODE_CLIGNOTEMENT_MS = 100;
const unsigned long PERIODE_ULTRASONS_MS = 50;
const float CM_PAR_US_ALLER_RETOUR = 0.017;  // 340 m/s / 2 = 0,017 cm/us
const unsigned long PERIODE_AFFICHAGE_MS = 100;

#endif
