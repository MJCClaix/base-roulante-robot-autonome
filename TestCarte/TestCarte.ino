#include <arduino.h>
//#include <PinChangeInterrupt.h>
//#include <ServoInput.h>
// #include "PilotageMoteur.h"
//Bouclier d'entraînement de moteur keyestudio 4 canaux L298P V1.0 pour Robot Arduino


// --------------------------------------- Brochage de l'Arduino -----------------------------------------------------
// Pour la télécommande, on peut utiliser n'importe quelle entrée car le module 'ServoInput' utilisé
// n'est pas restreint aux broches acceptant les interruptions. Il y a même un option permettant d'utiliser
// PinChangeInterrupt à la place de l'implémentation intégrée. Ici, nous ne l'utilisons pas.
#define PIN_CODEUR_MOTEUR_A       13
#define PIN_CODEUR_MOTEUR_B       14//le B marche tout le temps on va utiliser le D
#define PIN_CODEUR_MOTEUR_C       15  
#define PIN_CODEUR_MOTEUR_D       14
// Brochage des commandes de moteurs imposé par le shield L298P KeyStudio
#define PIN_VITESSE_MOTEUR_A  6
#define PIN_SENS_MOTEUR_A     3
#define PIN_VITESSE_MOTEUR_B  5
#define PIN_SENS_MOTEUR_B     4
#define PIN_VITESSE_MOTEUR_C  10
#define PIN_SENS_MOTEUR_C     7
#define PIN_VITESSE_MOTEUR_D  9
#define PIN_SENS_MOTEUR_D     8
// -------------------------------------- Gestion de la télécommande -------------------------------------------------
#define PULSE_MINIMUM             1153  // Durée minimum des pulses du récepteur de télécommande (µs)
#define PULSE_MAXIMUM             1847  // Durée maximum des pulses du récepteur de télécommande (µs)
#define COEFF_ROTATION            1.0
// -------------------------------------- Gestion des moteurs --------------------------------------------------------
#define VITESSE_MAX_MOTEURS           115.0
#define CONSIGNE_MAX                  255  // Valeur de consigne maximum fournie par la télécommande
// Coefficients appliqués aux consignes de la télécommande pour ajuster la sensibilité
#define COEFFICIENT_REDUCTION_AV_AR   1.0 
#define COEFFICIENT_REDUCTION_DR_GA   1.0
#define COEFFICIENT_REDUCTION_ROT     0.01
// ---------------------------------------------- SETUP --------------------------------------------------------------
void setup() {
  pinMode(PIN_CODEUR_MOTEUR_A,        INPUT);
  pinMode(PIN_VITESSE_MOTEUR_A,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_A,          OUTPUT);
  pinMode(PIN_CODEUR_MOTEUR_B,        INPUT);
  pinMode(PIN_VITESSE_MOTEUR_B,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_B,          OUTPUT);
  pinMode(PIN_CODEUR_MOTEUR_C,        INPUT);
  pinMode(PIN_VITESSE_MOTEUR_C,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_C,          OUTPUT);
  pinMode(PIN_CODEUR_MOTEUR_D,        INPUT);
  pinMode(PIN_VITESSE_MOTEUR_D,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_D,          OUTPUT);
  analogWrite(PIN_VITESSE_MOTEUR_A, 0);
  analogWrite(PIN_VITESSE_MOTEUR_B, 0);
  analogWrite(PIN_VITESSE_MOTEUR_C, 0);
  analogWrite(PIN_VITESSE_MOTEUR_D, 0);
  Serial.begin(115200);
  Serial.println("programme testCarte version du 06/03/2026 ");
}

// -------------------------------------------------------------------------------------------------------------------
void loop() {
analogWrite(PIN_VITESSE_MOTEUR_A, 255);
  analogWrite(PIN_VITESSE_MOTEUR_C, 0);
  analogWrite(PIN_VITESSE_MOTEUR_D, 0);
   delay(1000);
  analogWrite(PIN_VITESSE_MOTEUR_A, 0);
   analogWrite(PIN_VITESSE_MOTEUR_C, 255);
  analogWrite(PIN_VITESSE_MOTEUR_D, 0);
  delay(1000);
    analogWrite(PIN_VITESSE_MOTEUR_A, 0);
   analogWrite(PIN_VITESSE_MOTEUR_C, 0);
  analogWrite(PIN_VITESSE_MOTEUR_D, 255);
  delay(1000);
  analogWrite(PIN_VITESSE_MOTEUR_A, 60);
  analogWrite(PIN_VITESSE_MOTEUR_C, 0);
  analogWrite(PIN_VITESSE_MOTEUR_D, 0);
   delay(1000);
  analogWrite(PIN_VITESSE_MOTEUR_A, 0);
   analogWrite(PIN_VITESSE_MOTEUR_C, 60);
  analogWrite(PIN_VITESSE_MOTEUR_D, 0);
  delay(1000);
    analogWrite(PIN_VITESSE_MOTEUR_A, 0);
   analogWrite(PIN_VITESSE_MOTEUR_C, 0);
  analogWrite(PIN_VITESSE_MOTEUR_D, 60);
  delay(1000);
}
