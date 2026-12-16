// programme sur Arduino Uno R4 WIFI
// pas de telecommande
// pas de servo

#include <Arduino.h>
//#include <PinChangeInterrupt.h>
//#include <ServoInput.h>
#include "PilotageMoteur.h"
#include <Wire.h>
//#include <Servo.h>
// branchements moteurs sur carte
// 3 canaux utilisés MA, MC et MD
// fils rouges et blancs sur connecteurs 2 points blanc  (moteur)rouges et noirs coté connecteurs
// fils jaunes 2 12 et A1 ,   CODEURS
// 3 fils noir a GND
// 3 fils bleus à 5V

//Servo myservo;  // create servo object to control a servo

union BytesToFloat {
  // 'converts' incoming bytes to a float array
  // valueReading: [0] wheelSpeed; [1] wheelAngle; [2] wheelRotation
  byte valueBuffer[6];
  int16_t valueReading[3];
} converter;

#define SLAVE_ADDRESS 27 // 03 3F
bool flag = false;
bool debug = false;

// --------------------------------------- Brochage de l'Arduino -----------------------------------------------------
/// sur un mega les pines A0 A5 n'acceptent pas les interruptions
#define PIN_CODEUR_MOTEUR_A       2 // 
#define PIN_CODEUR_MOTEUR_C       12 //
#define PIN_CODEUR_MOTEUR_D       A1 //13

// Brochage des commandes de moteurs imposé par le shield L298P KeyStudio
#define PIN_VITESSE_MOTEUR_A  6
#define PIN_SENS_MOTEUR_A    3
#define PIN_VITESSE_MOTEUR_C 10
#define PIN_SENS_MOTEUR_C     7
#define PIN_VITESSE_MOTEUR_D  9
#define PIN_SENS_MOTEUR_D     8
#define PIN_CLE     15
#define PIN_COULEUR     20

// -------------------------------------- Gestion de la télécommande -------------------------------------------------
#define PULSE_MINIMUM             1153  // Durée minimum des pulses du récepteur de télécommande (µs)
#define PULSE_MAXIMUM             1847  // Durée maximum des pulses du récepteur de télécommande (µs)
#define ZONE_MORTE_TELECOMMANDE   0.05   // Ratio de la pleine échelle en dessous duquel on ne bouge pas
#define COEFF_ROTATION            1.0
// -------------------------------------- Gestion des moteurs --------------------------------------------------------
#define VITESSE_MAX_MOTEURS           115.0
#define CONSIGNE_MAX                  255  // Valeur de consigne maximum fournie par la télécommande
// Coefficients appliqués aux consignes de la télécommande pour ajuster la sensibilité
#define COEFFICIENT_REDUCTION_AV_AR   1.0 // trouvé à 1.0  FBD le 11/6
#define COEFFICIENT_REDUCTION_DR_GA   1.0   // trouvé à 1.0  FBD le 11/6
#define COEFFICIENT_REDUCTION_ROT     0.01   // trouvé à 0.01  FBD le 11/6

PilotageMoteur<PIN_CODEUR_MOTEUR_A> moteur_A(PIN_VITESSE_MOTEUR_A, PIN_SENS_MOTEUR_A, 5, 20, 0);
PilotageMoteur<PIN_CODEUR_MOTEUR_C> moteur_C(PIN_VITESSE_MOTEUR_C, PIN_SENS_MOTEUR_C, 5, 20, 0);
PilotageMoteur<PIN_CODEUR_MOTEUR_D> moteur_D(PIN_VITESSE_MOTEUR_D, PIN_SENS_MOTEUR_D, 5, 20, 0);

int16_t consigne_x         = 0.0;
int16_t consigne_y         = 0.0;
int16_t consigne_rotation  = 0.0;
float consigne_moteur_droit, consigne_moteur_gauche, consigne_moteur_arriere;
int buttonState;
bool  couleur;
long start_time;
//volatile int  compte=0;

// ---------------------------------------------- SETUP --------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.print("Programme régulation moteurs version du 28/11/2026 ");
  Serial.println("OK");
  pinMode(PIN_CLE,        INPUT_PULLUP);
  pinMode(PIN_COULEUR,        INPUT_PULLUP);
  pinMode(PIN_CODEUR_MOTEUR_A,        INPUT_PULLUP);  //INPUT_PULLUP ???
  pinMode(PIN_VITESSE_MOTEUR_A,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_A,          OUTPUT);
  pinMode(PIN_CODEUR_MOTEUR_C,        INPUT_PULLUP);
  pinMode(PIN_VITESSE_MOTEUR_C,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_C,          OUTPUT);
  pinMode(PIN_CODEUR_MOTEUR_D,        INPUT_PULLUP);
  pinMode(PIN_VITESSE_MOTEUR_D,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_D,          OUTPUT);

  analogWrite(PIN_VITESSE_MOTEUR_A, 0);
  analogWrite(PIN_VITESSE_MOTEUR_C, 0);
  analogWrite(PIN_VITESSE_MOTEUR_D, 0);

  moteur_A.set_DebugMode(true);
  moteur_A.set_InverseSensMoteur(true);

  moteur_C.set_DebugMode(true);
  moteur_C.set_InverseSensMoteur(true);

  moteur_D.set_DebugMode(true);


 // Wire.begin(SLAVE_ADDRESS);   // initialize i2c as slave
 // Wire.onReceive(receiveData); // receive interrupt callback (triggered by I2C-Master)
 // Serial.println("Initialisation OK !");
//  myservo.attach(11);
}

// ----------------------------- Calcul des consignes pour 3 roues holonomes -----------------------------------------
#define RAYON_ROUES       32.5
#define RAYON_PLATEFORME  120.0  // Distance des roues au centre de la plateforme (supposé le même pour les 3 roues)
//**************************************************************************
void calcule_consignes_moteurs(
  float consigne_x, float consigne_y, float consigne_rotation,
  float &consigne_moteur_droit, float &consigne_moteur_gauche, float &consigne_moteur_arriere )
{
  // Les formules permettant de passer des consignes (x, y, rotation) en vitesse moteur sont assez simples,
  // mais pour optimiser le calcul, on le découpe en plusieurs étapes de manière à ne pas refaire plusieurs fois le
  // même calcul.
  consigne_x *= RAYON_ROUES * VITESSE_MAX_MOTEURS / (0.866 * CONSIGNE_MAX);
  consigne_y *= RAYON_ROUES * VITESSE_MAX_MOTEURS / (0.866 * CONSIGNE_MAX);
  consigne_rotation *= RAYON_ROUES * VITESSE_MAX_MOTEURS / (0.866 * CONSIGNE_MAX);
  float terme_rotation = COEFFICIENT_REDUCTION_ROT * RAYON_PLATEFORME * consigne_rotation / RAYON_ROUES;
  float terme_x   = 0.866 * consigne_x / RAYON_ROUES;
  float terme_y1  = consigne_y * 0.5 / RAYON_ROUES;
  float terme_y2  = terme_y1 * 2;
  consigne_moteur_droit   = terme_rotation - terme_x + terme_y1;
  consigne_moteur_gauche  = terme_rotation + terme_x + terme_y1;
  consigne_moteur_arriere = terme_rotation - terme_y2;

  // Si la consigne d'un moteur dépasse sa vitesse maximum, on réduit les consignes de tous les moteurs
  // de manière à garantir la direction demandée.
  float consigne_moteurs_max = max(max(consigne_moteur_droit, consigne_moteur_gauche), consigne_moteur_arriere);
  if (consigne_moteur_arriere > VITESSE_MAX_MOTEURS) {
    float correction = VITESSE_MAX_MOTEURS / consigne_moteurs_max;
    consigne_moteur_droit   *= correction;
    consigne_moteur_gauche  *= correction;
    consigne_moteur_arriere *= correction;
  }
}

// -------------------------------------------------------------------------------------------------------------------
void loop() {
  /*
    buttonState = digitalRead(PIN_CLE);

    while (buttonState == 1) {
    buttonState = digitalRead(PIN_CLE);
    }

    start_time = millis();
    delay(100);
    buttonState = digitalRead(PIN_CLE);
    while (start_time + 85000 > millis()) {
    buttonState = digitalRead(PIN_CLE);
    if (buttonState == 1) break;
    }
  */

  // pour tests en autonome
  consigne_x=0;
  consigne_y=0;
  consigne_rotation=50;
  /*if (flag || true) {
    processData();
  }*/

  calcule_consignes_moteurs(
    consigne_x, consigne_y, consigne_rotation,
    consigne_moteur_droit, consigne_moteur_gauche, consigne_moteur_arriere
  );

  moteur_A.set_ConsigneVitesse(consigne_moteur_droit);
  moteur_C.set_ConsigneVitesse(consigne_moteur_gauche);
  moteur_D.set_ConsigneVitesse(consigne_moteur_arriere);

  /*Serial.print("consignes : ");
    Serial.print(consigne_moteur_droit);  Serial.print(" ");
    Serial.print(consigne_moteur_gauche);Serial.print(" ");
    Serial.print(consigne_moteur_arriere);Serial.println(" ");*/
  if (debug) {
    Serial.print(" consigne_moteur_droit :"); Serial.print(consigne_moteur_droit);
    Serial.print(" consigne_moteur_gauche :"); Serial.print(consigne_moteur_gauche);
    Serial.print(" consigne_moteur_arriere :"); Serial.println(consigne_moteur_arriere);
    Serial.print(" compte :"); Serial.print(compte);
  }

  moteur_A.execute();
  moteur_C.execute();
  moteur_D.execute();
}

//*********************************************************
void receiveData(int byteCount) {
  /* consigne_x         = Wire.read();
    consigne_y         = Wire.read();
    consigne_rotation  = Wire.read();
  */
  for (uint8_t index = 0; index < byteCount; index++) {
    converter.valueBuffer[index] = Wire.read();
  }
  flag = true;
  if (debug) {
    Serial.println(" ");
    Serial.print("taille trame I2C : "); Serial.println(byteCount);
    Serial.print(" consigne X :"); Serial.print(consigne_x); Serial.print(" consigne Y ;"); Serial.print(consigne_y); Serial.print(" consigne Z; "); Serial.println(consigne_rotation);
  }
}
//*********************************************************
void processData() {

  consigne_x         = converter.valueReading[0];
  consigne_y         = converter.valueReading[1];
  consigne_rotation  = converter.valueReading[2];
  if (debug) {
    Serial.print(consigne_x); Serial.print(" ; "); Serial.print(consigne_y); Serial.print(" ; "); Serial.println(consigne_rotation);
  }

  flag = false;
}


/*
void receiveData(int byteCount) {
  consigne_x         = Wire.read();
  consigne_y         = Wire.read();
  consigne_rotation  = Wire.read();
}

void processData() {
  Serial.print(consigne_x); Serial.print(" ; "); Serial.print(consigne_y); Serial.print(" ; "); Serial.println(consigne_rotation);
}
*/
