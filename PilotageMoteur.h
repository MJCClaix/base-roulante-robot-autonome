#ifndef PilotageMoteur_h
#define PilotageMoteur_h
#include <PID_v1.h>

// Nombre de pulses du codeur cumulées pour mesurer la période de rotation
#define NB_PULSES_CODEUR_MOTEURS  4

// Periode d'écriture sur la liaison série en mode debug (µs)
#define PERIODE_ECRITURE_LS 20000

// Nombre total d'impulsions reçues, tous codeurs confondus (debug)
inline volatile int compte = 0;

//--------------------------------------------------------------------------------------------------------------------
template <int pinCodeur> class PilotageMoteur {
  public:
    PilotageMoteur(int8_t pin_vitesse_moteur, int8_t pin_sens_moteur, float kp, float ki, float kd);

    // A appeler dans setup(), APRES les pinMode() des codeurs : installe l'interruption du codeur
    void begin();

    // Fournit la vitesse de rotation du moteur en tours/s
    double get_VitesseRotation();
    void set_ParametresPID(float kp, float ki, float kd);
    void set_ConsigneVitesse(float consigne);
    void execute(void);

    void set_DebugMode(bool debugMode) { m_debug_mode = debugMode; }
    void set_InverseSensMoteur(bool inverseSensMoteur) { m_InverseSensMoteur = inverseSensMoteur; }

  private:
    int8_t m_PinVitesseMoteur;
    int8_t m_PinSensMoteur;
    bool m_InverseSensMoteur = false;

    // Modifiés par l'interruption du codeur
    static volatile int            m_Compteur_impulsions_codeur;
    static volatile unsigned long  m_Duree_impulsion_codeur;
    static volatile unsigned long  m_Date_derniere_impulsion_codeur;

    double m_VitesseMoteurMesuree;
    double m_ConsigneVitesseMoteur;
    double m_CommandeMoteur;

    float m_Kp;
    float m_Ki;
    float m_Kd;

    int m_PID_SampleTime = 20;

    bool m_debug_mode = false;

    PID PID_moteur;

    unsigned long m_DateEcritureLiaisonSerie = 0;

    static void routineInterruptionCodeur(void);
};

//--------------------------------------------------------------------------------------------------------------------
template <int pinCodeur> volatile int
PilotageMoteur<pinCodeur>::m_Compteur_impulsions_codeur;
//*********************************************************************
template <int pinCodeur> volatile unsigned long
PilotageMoteur<pinCodeur>::m_Duree_impulsion_codeur = 1000000;
//**********************************************************************
template <int pinCodeur> volatile unsigned long
PilotageMoteur<pinCodeur>::m_Date_derniere_impulsion_codeur;
//************************************************************************

template <int pinCodeur> 
PilotageMoteur<pinCodeur>::PilotageMoteur(
    int8_t pin_vitesse_moteur, 
    int8_t pin_sens_moteur, 
    float kp, 
    float ki, 
    float kd ) :
  m_Kp(kp),
  m_Ki(ki),
  m_Kd(kd),
  PID_moteur(&m_VitesseMoteurMesuree, &m_CommandeMoteur, &m_ConsigneVitesseMoteur, kp, ki, kd, DIRECT) 
{
  m_PinVitesseMoteur = pin_vitesse_moteur;
  m_PinSensMoteur = pin_sens_moteur;

  PID_moteur.SetOutputLimits(0, 255);
  PID_moteur.SetSampleTime(m_PID_SampleTime);
  PID_moteur.SetMode(AUTOMATIC);
}
//******************************************
template <int pinCodeur>
void PilotageMoteur<pinCodeur>::begin() {
  m_Date_derniere_impulsion_codeur = micros();
  m_Compteur_impulsions_codeur = 0;
  attachInterrupt(digitalPinToInterrupt(pinCodeur), routineInterruptionCodeur, RISING);
}
//******************************************
template <int pinCodeur> 
void PilotageMoteur<pinCodeur>::set_ParametresPID(float kp, float ki, float kd) {
  m_Kp = kp;
  m_Ki = ki;
  m_Kd = kd;
  PID_moteur.SetTunings(m_Kp, m_Ki, m_Kd);
}
//*****************************************************************
template <int pinCodeur> 
void PilotageMoteur<pinCodeur>::set_ConsigneVitesse(float consigne) {
  m_ConsigneVitesseMoteur = abs(consigne);
  digitalWrite(m_PinSensMoteur, (consigne > 0) != m_InverseSensMoteur);
}
//*****************************************************************
template <int pinCodeur> 
double PilotageMoteur<pinCodeur>::get_VitesseRotation() {
  // Copie des deux valeurs sans que l'interruption du codeur puisse les modifier entre-temps
  noInterrupts();
  unsigned long periode = m_Duree_impulsion_codeur;
  unsigned long date_derniere_mesure = m_Date_derniere_impulsion_codeur;
  interrupts();

  // Si la mesure en cours dure déjà plus longtemps que la précédente, le moteur a ralenti : on utilise
  // le temps écoulé. La vitesse mesurée tend ainsi vers 0 quand le moteur s'arrête ou cale.
  unsigned long temps_ecoule = micros() - date_derniere_mesure;
  if (temps_ecoule > periode) periode = temps_ecoule;

  if (periode == 0) periode = 1;  // Evite une division par zéro

  return 1000000.0 * NB_PULSES_CODEUR_MOTEURS / (periode * 11.0);
}
//*************************************************************************
template <int pinCodeur> 
void PilotageMoteur<pinCodeur>::execute() {
  m_VitesseMoteurMesuree = get_VitesseRotation();

  if (m_ConsigneVitesseMoteur == 0) {
    // Arrêt demandé : commande coupée tout de suite. Le passage en MANUAL remet aussi à zéro le terme
    // intégral du PID (réinitialisé à partir de m_CommandeMoteur au retour en AUTOMATIC).
    PID_moteur.SetMode(MANUAL);
    m_CommandeMoteur = 0;
  } else {
    PID_moteur.SetMode(AUTOMATIC);
    PID_moteur.Compute();
  }

  analogWrite(m_PinVitesseMoteur, m_CommandeMoteur);

  if (m_debug_mode) {
    unsigned long date_courante = micros();
    if ((date_courante - m_DateEcritureLiaisonSerie) > PERIODE_ECRITURE_LS) {
      Serial.print("ConsigneVitesseMoteur : ");
      Serial.print(m_ConsigneVitesseMoteur);
      Serial.print("; CommandeMoteur : ");
      Serial.print(m_CommandeMoteur);
      Serial.print("; VitesseMoteurMesuree : ");
      Serial.print(m_VitesseMoteurMesuree);
      Serial.print("; pinCodeur : ");
      Serial.println(pinCodeur);
      m_DateEcritureLiaisonSerie = date_courante;
    }
  }
}
//*****************************************************************************
template <int pinCodeur> 
void PilotageMoteur<pinCodeur>::routineInterruptionCodeur(void) {
  compte++;
  if (++m_Compteur_impulsions_codeur == NB_PULSES_CODEUR_MOTEURS) {
    unsigned long date_courante = micros();
    m_Duree_impulsion_codeur = date_courante - m_Date_derniere_impulsion_codeur;
    m_Date_derniere_impulsion_codeur = date_courante;
    m_Compteur_impulsions_codeur = 0;
  }
}

#endif // #ifndef PilotageMoteur_h
