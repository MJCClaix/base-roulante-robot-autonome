// programme sur Arduino Uno R4 WIFI
// pas de telecommande
// pas de servo
//6 octets transmis
//2 pour avance  de -255 à 255
//2 pour translation de -255 à 255
//2 pour rotation  de -255 à 255
//#include <PinChangeInterrupt.h>
//#include <ServoInput.h>
#include "PilotageMoteur.h"
#include <WiFiS3.h>
#include <Wire.h>
//#include <Servo.h>
// branchements moteurs sur carte
// 3 canaux utilisés MA, MC et MD
// fils rouges et blancs sur connecteurs 2 points blanc  (moteur)rouges et noirs coté connecteurs
// fils jaunes 2 12 et A1 ,   CODEURS
// 3 fils noir a GND
// 3 fils bleus à 5V

bool flag = false;
bool debug = true;

// --------------------------------------- Brochage de l'Arduino -----------------------------------------------------
/// sur un mega les pines A0 A5 n'acceptent pas les interruptions
#define PIN_CODEUR_MOTEUR_A       12 // 
#define PIN_CODEUR_MOTEUR_C       2 //
#define PIN_CODEUR_MOTEUR_D       A1 //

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

// ─── Configuration WiFi ─────────────────────────────────────

#define STASSID "NETGEAR00"
#define STAPSK  "manicteapot411"

IPAddress ip(192, 168, 1, 3);
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);
IPAddress dns(192, 168, 1, 1);

const uint16_t TCP_PORT = 80;

WiFiServer server(TCP_PORT);

// ─── Configuration I2C ──────────────────────────────────────

const uint8_t I2C_ADDRESS = 27;

// ─── Protocole TCP ──────────────────────────────────────────

const uint8_t SYNC_1 = 0xAA;
const uint8_t SYNC_2 = 0x55;

// Destinataire : seuls les messages portant cet octet sont destinés au robot
const uint8_t DEVICE_ID = 0x52;

// Taille d'un message reçu : synchro (2), destinataire, séquence, charge utile (6), CRC (2)
#define FRAME_SIZE 12

// ─── Variables de position ──────────────────────────────────

bool new_data = false;

// Buffer de réception TCP
uint8_t rx[FRAME_SIZE];
uint8_t rx_len = 0;

// ─── CRC-16/CCITT-FALSE ─────────────────────────────────────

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

// ─── Décodage entier signé 16 bits big-endian ───────────────

int16_t decode_int16(const uint8_t *buf) {

  uint16_t value = ((uint16_t)buf[0] << 8) | buf[1];

  return (int16_t)value;
}

// ─── Conversion int32 vers int16 avec saturation ────────────

int16_t to_int16(int32_t value) {

  if (value > 32767) return 32767;
  if (value < -32768) return -32768;

  return (int16_t)value;
}

// ─── Envoi de l'ACK au PC ───────────────────────────────────

// Charge utile : seulement la séquence du message acquitté.
void send_ack(WiFiClient &client, uint8_t seq) {

  uint8_t body[1] = {seq};
  uint16_t crc = crc16(body, sizeof(body));

  uint8_t frame[5] = {SYNC_1, SYNC_2, seq, (uint8_t)(crc >> 8), (uint8_t)(crc & 0xFF)};

  client.write(frame, sizeof(frame));
}

// ─── Retrait d'octets du début du tampon ────────────────────

void consume_rx(uint8_t count) {

  memmove(rx, rx + count, rx_len - count);
  rx_len -= count;
}

// ─── Traitement d'un déplacement valide ─────────────────────

void handle_move(const uint8_t *payload) {

  // Extraction des trois entiers 16 bits
  consigne_x = decode_int16(&payload[0]);
  consigne_y = decode_int16(&payload[2]);
  consigne_rotation = decode_int16(&payload[4]);

  new_data = true;

  // Affichage des commandes
  Serial.println("------------------------------");

  Serial.print("[CMD] X = ");
  Serial.println(consigne_x);

  Serial.print("[CMD] Y = ");
  Serial.println(consigne_y);

  Serial.print("[CMD] Angle = ");
  Serial.println(consigne_rotation);
}

// ─── Extraction des messages complets ───────────────────────

// Un octet invalide fait avancer le tampon d'un octet : la synchro AA 55 est recherchée
// à nouveau, ce qui permet de se réaligner après une trame corrompue ou étrangère.
void process_rx(WiFiClient &client) {

  while (rx_len >= 2) {

    if (rx[0] != SYNC_1 || rx[1] != SYNC_2) {
      consume_rx(1);
      continue;
    }

    // Message incomplet : attendre la suite
    if (rx_len < FRAME_SIZE) return;

    // Le CRC porte sur le destinataire, la séquence et la charge utile
    uint16_t received_crc = ((uint16_t)rx[10] << 8) | rx[11];

    if (rx[2] != DEVICE_ID || crc16(&rx[2], 8) != received_crc) {
      consume_rx(1);
      continue;
    }

    handle_move(&rx[4]);
    send_ack(client, rx[3]);

    consume_rx(FRAME_SIZE);
  }
}

void init_wifi() {
  // Configuration IP fixe
  WiFi.config(ip, dns, gateway, subnet);

  // Connexion WiFi
  Serial.print("[WiFi] Connexion a ");
  Serial.println(STASSID);

  while (WiFi.begin(STASSID, STAPSK) != WL_CONNECTED) {
    Serial.print(".");
    delay(2000);
  }

  Serial.println();
  Serial.println("[WiFi] Connecte !");

  // Affichage IP
  Serial.print("[WiFi] Adresse IP : ");
  Serial.println(WiFi.localIP());

  // Affichage MAC
  byte mac[6];

  WiFi.macAddress(mac);

  Serial.print("[WiFi] Adresse MAC : ");

  for (int i = 0; i < 6; i++) {

    if (mac[i] < 16) Serial.print("0");

    Serial.print(mac[i], HEX);

    if (i < 5) Serial.print(":");
  }

  Serial.println();

  // Démarrage serveur TCP
  server.begin();

  Serial.print("[TCP] Serveur demarre sur port ");
  Serial.println(TCP_PORT);

  Serial.println("[TCP] En attente du client de pilotage...");
}

// ---------------------------------------------- SETUP --------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.print("Programme régulation moteurs version du 28/11/2026 ");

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

  init_wifi();

  // Installation des interruptions codeurs : apres les pinMode()
  moteur_A.begin();
  moteur_C.begin();
  moteur_D.begin();

  moteur_A.set_DebugMode(false);
  //moteur_A.set_InverseSensMoteur(true);

  moteur_C.set_DebugMode(false);
  moteur_C.set_InverseSensMoteur(true);

  moteur_D.set_DebugMode(false);
  moteur_D.set_InverseSensMoteur(true);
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
  float consigne_moteurs_max = max(max(fabs(consigne_moteur_droit), fabs(consigne_moteur_gauche)), fabs(consigne_moteur_arriere));
  if (consigne_moteurs_max > VITESSE_MAX_MOTEURS) {
    float correction = VITESSE_MAX_MOTEURS / consigne_moteurs_max;
    consigne_moteur_droit   *= correction;
    consigne_moteur_gauche  *= correction;
    consigne_moteur_arriere *= correction;
  }
}
// -------------------------------------------------------------------------------------------------------------------
void loop() {
  // Vérification connexion WiFi
  if (WiFi.status() != WL_CONNECTED) {

    Serial.println("[WiFi] Connexion perdue");

    while (WiFi.begin(STASSID, STAPSK) != WL_CONNECTED) {
      delay(2000);
      Serial.println("[WiFi] Nouvelle tentative...");
    }

    Serial.println("[WiFi] Reconnecte !");
  }

  // Recherche d'un client TCP
  WiFiClient client = server.available();

  if (client && client.connected()) {

    Serial.println("[TCP] Client connecte");

    rx_len = 0;

    unsigned long last_data = millis();

    // Lecture des octets disponibles
    while (client.available() && rx_len < FRAME_SIZE) {

      int c = client.read();

      if (c >= 0) {

        rx[rx_len++] = (uint8_t)c;

        last_data = millis();
      }
    }

    // Traitement des messages complets reçus
    process_rx(client);

    // Petite pause pour éviter de monopoliser le processeur
    delay(1);

  }

  // Traitement éventuel des nouvelles données
  if (new_data) {

    new_data = false;

    // Traitements supplémentaires ici
  }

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
