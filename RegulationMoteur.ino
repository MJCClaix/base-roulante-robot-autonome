// =============================================================================
// Régulation des moteurs de la base roulante holonome (3 roues)
// Carte : Arduino UNO R4 WiFi + shield L298P KeyStudio
//
// Rôle : recevoir des consignes (x, y, rotation) par TCP/WiFi, les convertir en
// consignes de vitesse pour les 3 roues, puis réguler chaque moteur par PID.
//
// Roues : A = roue droite, C = roue gauche, D = roue arrière.
//
// Câblage (détails dans "Brochage plateforme holonome.xlsx") :
//   - moteurs sur les canaux MA, MC et MD du shield
//   - fils rouges et blancs sur connecteurs 2 points blancs (moteur),
//     rouges et noirs côté connecteurs
//   - fils jaunes : codeurs (broches 2, 12 et A1)
//   - fils noirs : GND ; fils bleus : 5V
// =============================================================================

// Protocole reçu (voir process_rx()) : trame binaire de 12 octets
//   AA 55 | 52 (destinataire) | seq | x (int16) | y (int16) | rotation (int16) | CRC-16
//   x, y, rotation dans [-255, 255], int16 en big-endian, CRC sur les octets 2 à 9.
// Chaque trame valide est acquittée par : AA 55 seq CRC(seq) (5 octets).

// =============================================================================
// BIBLIOTHEQUES
// =============================================================================
#include "PilotageMoteur.h"
#include <WiFiS3.h>
#include <Wire.h>

// Bibliothèques non utilisées (à supprimer si confirmé) :
//#include <PinChangeInterrupt.h>
//#include <ServoInput.h>
//#include <Servo.h>


// =============================================================================
// CONSTANTES
// =============================================================================

// --- Brochage de l'Arduino ---------------------------------------------------
// Remarque : sur un Mega, les broches A0 à A5 n'acceptent pas les interruptions.
#define PIN_CODEUR_MOTEUR_A       12  // Codeur moteur A (interruption)
#define PIN_CODEUR_MOTEUR_C       2   // Codeur moteur C (interruption)
#define PIN_CODEUR_MOTEUR_D       A1  // Codeur moteur D (interruption)

// Brochage des commandes moteurs imposé par le shield L298P KeyStudio
#define PIN_VITESSE_MOTEUR_A      6   // PWM de vitesse, moteur A
#define PIN_SENS_MOTEUR_A         3   // Sens de rotation, moteur A
#define PIN_VITESSE_MOTEUR_C      10  // PWM de vitesse, moteur C
#define PIN_SENS_MOTEUR_C         7   // Sens de rotation, moteur C
#define PIN_VITESSE_MOTEUR_D      9   // PWM de vitesse, moteur D
#define PIN_SENS_MOTEUR_D         8   // Sens de rotation, moteur D

// Entrées configurées en INPUT_PULLUP dans setup(), mais non lues ensuite
#define PIN_CLE                   15
#define PIN_COULEUR               20

// --- Télécommande (non utilisée) ---------------------------------------------
#define PULSE_MINIMUM             1153  // Durée minimum des pulses du récepteur (µs)
#define PULSE_MAXIMUM             1847  // Durée maximum des pulses du récepteur (µs)
#define ZONE_MORTE_TELECOMMANDE   0.05  // Ratio de la pleine échelle sous lequel on ne bouge pas
#define COEFF_ROTATION            1.0   // Non utilisé (la rotation utilise COEFFICIENT_REDUCTION_ROT)

// --- Moteurs et cinématique --------------------------------------------------
#define VITESSE_MAX_MOTEURS       115.0 // Vitesse maximum d'un moteur (unités de consigne moteur)
#define CONSIGNE_MAX              255   // Valeur maximum des consignes reçues du PC

// Coefficients de sensibilité. Seul COEFFICIENT_REDUCTION_ROT est utilisé ;
// les deux autres ne sont pas utilisés (réglages FBD du 11/6).
#define COEFFICIENT_REDUCTION_AV_AR   1.0   // Non utilisé (trouvé à 1.0)
#define COEFFICIENT_REDUCTION_DR_GA   1.0   // Non utilisé (trouvé à 1.0)
#define COEFFICIENT_REDUCTION_ROT     0.01  // Sensibilité de la rotation (trouvé à 0.01)

// Géométrie de la plateforme
#define RAYON_ROUES               32.5  // Rayon des roues
#define RAYON_PLATEFORME          120.0 // Distance des roues au centre (supposée identique pour les 3 roues)

// --- Configuration WiFi ------------------------------------------------------
#define STASSID                   "NETGEAR00"
#define STAPSK                    "manicteapot411"

// Adresse IP fixe du robot sur le réseau
IPAddress ip(192, 168, 1, 3);
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress dns(192, 168, 1, 1);

// Port du serveur TCP (80 : port HTTP standard)
const uint16_t TCP_PORT = 80;

// --- Configuration I2C (non utilisée) ----------------------------------------
const uint8_t I2C_ADDRESS = 27;

// --- Protocole TCP -----------------------------------------------------------
// Octets de synchronisation qui débutent chaque trame (reçue et ACK)
const uint8_t SYNC_1 = 0xAA;
const uint8_t SYNC_2 = 0x55;

// Destinataire : seuls les messages portant cet octet sont destinés au robot
const uint8_t DEVICE_ID = 0x52;

// Taille d'un message : synchro (2), destinataire, séquence, charge utile (6), CRC (2)
#define FRAME_SIZE                12


// =============================================================================
// OBJETS
// =============================================================================

// Un contrôleur par roue, avec ses broches de codeur (template), de vitesse et de sens.
// Gains PID de départ : kp = 5, ki = 20, kd = 0
PilotageMoteur<PIN_CODEUR_MOTEUR_A> moteur_A(PIN_VITESSE_MOTEUR_A, PIN_SENS_MOTEUR_A, 5, 20, 0);
PilotageMoteur<PIN_CODEUR_MOTEUR_C> moteur_C(PIN_VITESSE_MOTEUR_C, PIN_SENS_MOTEUR_C, 5, 20, 0);
PilotageMoteur<PIN_CODEUR_MOTEUR_D> moteur_D(PIN_VITESSE_MOTEUR_D, PIN_SENS_MOTEUR_D, 5, 20, 0);

// Serveur TCP qui reçoit les trames du PC de pilotage
WiFiServer server(TCP_PORT);


// =============================================================================
// VARIABLES GLOBALES
// =============================================================================

// --- Consignes ---------------------------------------------------------------
// Consignes de déplacement reçues du PC (x, y, rotation)
int16_t consigne_x         = 0.0;
int16_t consigne_y         = 0.0;
int16_t consigne_rotation  = 0.0;

// Consignes de vitesse calculées pour chaque roue (remplies par calcule_consignes_moteurs())
float consigne_moteur_droit;
float consigne_moteur_gauche;
float consigne_moteur_arriere;

// --- État du programme -------------------------------------------------------
bool flag     = false;  // Non utilisée
bool debug    = true;   // Affichage de debug dans loop() (peut ralentir la boucle)
bool new_data = false;  // Vrai après la réception d'un déplacement valide (remis à faux dans loop())

// --- Variables inutilisées (à supprimer si confirmé) -------------------------
int  buttonState;
bool couleur;
long start_time;

// --- Réception TCP -----------------------------------------------------------
uint8_t rx[FRAME_SIZE];  // Tampon de réception des octets TCP
uint8_t rx_len = 0;      // Nombre d'octets présents dans rx


// =============================================================================
// FONCTIONS
// =============================================================================

// --- Utilitaires -------------------------------------------------------------

// CRC-16/CCITT-FALSE (polynôme 0x1021, valeur initiale 0xFFFF)
uint16_t crc16(const uint8_t *data, uint8_t len) {

  uint16_t crc = 0xFFFF;

  for (uint8_t i = 0; i < len; i++) {

    crc ^= (uint16_t)data[i] << 8;

    for (uint8_t bit = 0; bit < 8; bit++) {

      if (crc & 0x8000) {
        crc = (crc << 1) ^ 0x1021;
      } else {
        crc = crc << 1;
      }
    }
  }

  return crc;
}

// Décodage d'un entier signé 16 bits big-endian (octet de poids fort en premier)
int16_t decode_int16(const uint8_t *buf) {

  uint16_t value = ((uint16_t)buf[0] << 8) | buf[1];

  return (int16_t)value;
}

// Conversion int32 vers int16 avec saturation. Non utilisée pour l'instant.
int16_t to_int16(int32_t value) {

  if (value > 32767) return 32767;
  if (value < -32768) return -32768;

  return (int16_t)value;
}


// --- Protocole TCP -----------------------------------------------------------

// Envoi de l'ACK au PC : AA 55 seq CRC(seq).
// Charge utile : seulement la séquence du message acquitté.
void send_ack(WiFiClient &client, uint8_t seq) {

  uint8_t body[1] = {seq};
  uint16_t crc = crc16(body, sizeof(body));

  uint8_t frame[5] = {SYNC_1, SYNC_2, seq, (uint8_t)(crc >> 8), (uint8_t)(crc & 0xFF)};

  client.write(frame, sizeof(frame));
}

// Retrait de count octets au début du tampon rx (décalage du reste vers le début)
void consume_rx(uint8_t count) {

  memmove(rx, rx + count, rx_len - count);
  rx_len -= count;
}

// Application d'une commande reçue : décodage des trois consignes (x, y, rotation) et mise à jour
// des globales. payload pointe sur la charge utile de la trame (6 octets : x, y, rotation).
void appliquer_deplacement(const uint8_t *payload) {

  consigne_x        = decode_int16(&payload[0]);
  consigne_y        = decode_int16(&payload[2]);
  consigne_rotation = decode_int16(&payload[4]);

  new_data = true;
}

// Affichage sur le port série des consignes reçues
void afficher_commande() {

  Serial.println("------------------------------");

  Serial.print("[CMD] X = ");
  Serial.println(consigne_x);

  Serial.print("[CMD] Y = ");
  Serial.println(consigne_y);

  Serial.print("[CMD] Angle = ");
  Serial.println(consigne_rotation);
}

// Extraction et traitement des trames complètes présentes dans rx.
// Un octet invalide fait avancer le tampon d'un octet : la synchro AA 55 est recherchée
// à nouveau, ce qui permet de se réaligner après une trame corrompue ou étrangère.
void process_rx(WiFiClient &client) {

  while (rx_len >= 2) {

    // Pas de synchro en tête : on décale d'un octet et on recommence
    if (rx[0] != SYNC_1 || rx[1] != SYNC_2) {
      consume_rx(1);
      continue;
    }

    // Trame incomplete : on attend la suite (la trame reste dans rx)
    if (rx_len < FRAME_SIZE) return;

    // CRC reçu, en fin de trame (octets 10 et 11)
    uint16_t received_crc = ((uint16_t)rx[10] << 8) | rx[11];

    // Destinataire incorrect ou CRC invalide : on décale d'un octet et on se réaligne
    if (rx[2] != DEVICE_ID || crc16(&rx[2], 8) != received_crc) {
      consume_rx(1);
      continue;
    }

    // Trame valide : on applique la commande, on l'affiche, puis on acquitte (rx[3] = séquence)
    appliquer_deplacement(&rx[4]);
    afficher_commande();
    send_ack(client, rx[3]);

    consume_rx(FRAME_SIZE);
  }
}

// Réception TCP : recherche d'un client, lecture des octets disponibles, puis traitement des trames
void recevoir_tcp() {

  WiFiClient client = server.available();

  if (!client || !client.connected()) return;

  Serial.println("[TCP] Client connecte");

  // ATTENTION : rx_len est remis à zéro à chaque itération, ce qui fait perdre une trame
  // partiellement reçue à l'itération précédente (voir BUGS.md).
  rx_len = 0;

  // Lecture des octets disponibles (au plus FRAME_SIZE par itération)
  while (client.available() && rx_len < FRAME_SIZE) {

    int c = client.read();

    if (c >= 0) {
      rx[rx_len++] = (uint8_t)c;
    }
  }

  process_rx(client);

  // Petite pause pour éviter de monopoliser le processeur
  delay(1);
}


// --- WiFi --------------------------------------------------------------------

// Connexion bloquante : tente WiFi.begin() toutes les 2 s tant que la connexion échoue
void connecter_wifi() {

  while (WiFi.begin(STASSID, STAPSK) != WL_CONNECTED) {
    Serial.print(".");
    delay(2000);
  }
}

// Affichage de l'adresse IP et de l'adresse MAC (chaque octet MAC sur deux chiffres hexadécimaux)
void afficher_infos_wifi() {

  Serial.print("[WiFi] Adresse IP : ");
  Serial.println(WiFi.localIP());

  byte mac[6];

  WiFi.macAddress(mac);

  Serial.print("[WiFi] Adresse MAC : ");

  for (int i = 0; i < 6; i++) {

    if (mac[i] < 16) Serial.print("0");

    Serial.print(mac[i], HEX);

    if (i < 5) Serial.print(":");
  }

  Serial.println();
}

// Initialisation WiFi : IP fixe, connexion, affichage des informations, démarrage du serveur TCP
void init_wifi() {

  WiFi.config(ip, dns, gateway, subnet);

  Serial.print("[WiFi] Connexion a ");
  Serial.println(STASSID);

  connecter_wifi();

  Serial.println();
  Serial.println("[WiFi] Connecte !");

  afficher_infos_wifi();

  server.begin();

  Serial.print("[TCP] Serveur demarre sur port ");
  Serial.println(TCP_PORT);

  Serial.println("[TCP] En attente du client de pilotage...");
}

// Maintien de la connexion : reconnexion bloquante si le WiFi a été perdu
void verifier_wifi() {

  if (WiFi.status() != WL_CONNECTED) {

    Serial.println("[WiFi] Connexion perdue");

    connecter_wifi();

    Serial.println("[WiFi] Reconnecte !");
  }
}

// --- Cinématique -------------------------------------------------------------

// Saturation : si une consigne dépasse la vitesse maximum, on réduit les trois consignes
// de la même proportion afin de garantir la direction demandée.
void limiter_consignes(float &droit, float &gauche, float &arriere) {

  float consigne_moteurs_max = max(max(fabs(droit), fabs(gauche)), fabs(arriere));

  if (consigne_moteurs_max > VITESSE_MAX_MOTEURS) {

    float correction = VITESSE_MAX_MOTEURS / consigne_moteurs_max;

    droit   *= correction;
    gauche  *= correction;
    arriere *= correction;
  }
}

// Calcul des consignes de vitesse des 3 roues holonomes à partir de (x, y, rotation).
// Les paramètres sont des copies locales : les globales consigne_x, y, rotation ne sont pas modifiées.
// Résultats écrits dans les références consigne_moteur_droit, _gauche, _arriere.
void calcule_consignes_moteurs(
  float consigne_x, float consigne_y, float consigne_rotation,
  float &consigne_moteur_droit, float &consigne_moteur_gauche, float &consigne_moteur_arriere )
{
  // Les formules permettant de passer des consignes (x, y, rotation) en vitesse moteur sont assez simples,
  // mais pour optimiser le calcul, on le découpe en plusieurs étapes de manière à ne pas refaire plusieurs fois le
  // même calcul.

  // Mise à l'échelle des consignes reçues vers les unités de vitesse moteur.
  // 0.866 ≈ √3/2 (constante géométrique des roues à 120°).
  consigne_x *= RAYON_ROUES * VITESSE_MAX_MOTEURS / (0.866 * CONSIGNE_MAX);
  consigne_y *= RAYON_ROUES * VITESSE_MAX_MOTEURS / (0.866 * CONSIGNE_MAX);
  consigne_rotation *= RAYON_ROUES * VITESSE_MAX_MOTEURS / (0.866 * CONSIGNE_MAX);

  // Termes intermédiaires :
  //   terme_rotation : contribution de la rotation (bras RAYON_PLATEFORME) à chaque roue
  //   terme_x        : contribution de la translation latérale (x)
  //   terme_y1       : contribution de la translation avant/arrière (y) pour les roues droite et gauche
  //   terme_y2       : contribution de y pour la roue arrière (double de terme_y1)
  float terme_rotation = COEFFICIENT_REDUCTION_ROT * RAYON_PLATEFORME * consigne_rotation / RAYON_ROUES;
  float terme_x   = 0.866 * consigne_x / RAYON_ROUES;
  float terme_y1  = consigne_y * 0.5 / RAYON_ROUES;
  float terme_y2  = terme_y1 * 2;

  consigne_moteur_droit   = terme_rotation - terme_x + terme_y1;
  consigne_moteur_gauche  = terme_rotation + terme_x + terme_y1;
  consigne_moteur_arriere = terme_rotation - terme_y2;

  // Si la consigne d'un moteur dépasse sa vitesse maximum, on réduit les trois consignes
  limiter_consignes(consigne_moteur_droit, consigne_moteur_gauche, consigne_moteur_arriere);
}


// --- Régulation --------------------------------------------------------------

// Affichage debug des consignes par roue et du nombre total d'impulsions codeur
void afficher_debug() {

  // Version compacte désactivée :
  //Serial.print("consignes : ");
  //Serial.print(consigne_moteur_droit);  Serial.print(" ");
  //Serial.print(consigne_moteur_gauche); Serial.print(" ");
  //Serial.print(consigne_moteur_arriere); Serial.println(" ");

  Serial.print(" consigne_moteur_droit :"); Serial.print(consigne_moteur_droit);
  Serial.print(" consigne_moteur_gauche :"); Serial.print(consigne_moteur_gauche);
  Serial.print(" consigne_moteur_arriere :"); Serial.println(consigne_moteur_arriere);
  Serial.print(" compte :"); Serial.print(compte);  // Nombre total d'impulsions codeur (défini dans PilotageMoteur.h)
}

// Régulation : consignes (x, y, rotation) -> vitesses par roue -> consignes PID -> commande des moteurs
void reguler_moteurs() {

  calcule_consignes_moteurs(
    consigne_x, consigne_y, consigne_rotation,
    consigne_moteur_droit, consigne_moteur_gauche, consigne_moteur_arriere
  );

  moteur_A.set_ConsigneVitesse(consigne_moteur_droit);
  moteur_C.set_ConsigneVitesse(consigne_moteur_gauche);
  moteur_D.set_ConsigneVitesse(consigne_moteur_arriere);

  if (debug) {
    afficher_debug();
  }

  // Exécution de la régulation PID et envoi de la commande aux moteurs
  moteur_A.execute();
  moteur_C.execute();
  moteur_D.execute();
}

// Traitement éventuel des nouvelles données (espace réservé, rien à faire pour l'instant)
void traiter_nouvelles_donnees() {

  if (new_data) {

    new_data = false;

    // Traitements supplémentaires ici
  }
}


// =============================================================================
// SETUP
// =============================================================================

// Configuration des broches et mise à l'arrêt des moteurs
void configurer_broches() {

  pinMode(PIN_CLE,                    INPUT_PULLUP);
  pinMode(PIN_COULEUR,                INPUT_PULLUP);
  pinMode(PIN_CODEUR_MOTEUR_A,        INPUT_PULLUP);  // INPUT_PULLUP ??? (à vérifier)
  pinMode(PIN_VITESSE_MOTEUR_A,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_A,          OUTPUT);
  pinMode(PIN_CODEUR_MOTEUR_C,        INPUT_PULLUP);
  pinMode(PIN_VITESSE_MOTEUR_C,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_C,          OUTPUT);
  pinMode(PIN_CODEUR_MOTEUR_D,        INPUT_PULLUP);
  pinMode(PIN_VITESSE_MOTEUR_D,       OUTPUT);
  pinMode(PIN_SENS_MOTEUR_D,          OUTPUT);

  // Moteurs à l'arrêt au démarrage
  analogWrite(PIN_VITESSE_MOTEUR_A, 0);
  analogWrite(PIN_VITESSE_MOTEUR_C, 0);
  analogWrite(PIN_VITESSE_MOTEUR_D, 0);
}

// Régulation : interruptions des codeurs (APRES configurer_broches()) et sens de rotation
void init_moteurs() {

  moteur_A.begin();
  moteur_C.begin();
  moteur_D.begin();

  // Debug moteur désactivé
  moteur_A.set_DebugMode(false);
  //moteur_A.set_InverseSensMoteur(true);  // Sens non inversé pour le moteur A

  moteur_C.set_DebugMode(false);
  moteur_C.set_InverseSensMoteur(true);  // Sens inversé pour le moteur C

  moteur_D.set_DebugMode(false);
  moteur_D.set_InverseSensMoteur(true);  // Sens inversé pour le moteur D
}

// Initialisation : port série, broches, WiFi, interruptions des codeurs et sens des moteurs
void setup() {

  // Liaison série de debug (115200 bauds)
  Serial.begin(115200);
  delay(200);
  Serial.print("Programme régulation moteurs version du 28/11/2026 ");

  configurer_broches();
  init_wifi();
  init_moteurs();
}


// =============================================================================
// LOOP
// =============================================================================

// Boucle principale : maintien du WiFi, réception TCP, traitement des consignes et régulation
void loop() {

  verifier_wifi();
  recevoir_tcp();
  traiter_nouvelles_donnees();
  reguler_moteurs();
}
