# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Nature du projet

Firmware Arduino pour une base roulante holonome à 3 roues (robot autonome). Pas de système de build, pas de tests automatisés, pas de linter : le code est un sketch Arduino (C++ avec macros), développé et téléversé via l'IDE Arduino ou `arduino-cli`. Les commentaires et messages sont en français : garder cette langue.

## Commandes

Pas de Makefile ni de CI. Compilation et téléversement possibles avec `arduino-cli` (le port `COM31` est celui de `.vscode/arduino.json`, à adapter) :

```sh
arduino-cli compile --fqbn <FQBN> RegulationMoteur          # compile le sketch principal (dossier = nom du sketch)
arduino-cli upload -p COM31 --fqbn <FQBN> RegulationMoteur  # téléverse
```

- **FQBN à confirmer** : le code principal inclut `WiFiS3.h` (carte Arduino UNO R4 WiFi, probablement `arduino:renesas_uno:unor4wifi`), mais `.vscode/arduino.json` et `.vscode/c_cpp_properties.json` ciblent `arduino:avr:uno` (AVR, sans WiFiS3). Vérifier la carte réelle avant de compiler.
- Bibliothèque requise : `PID_v1` (`#include <PID_v1.h>` dans `PilotageMoteur.h`), à installer dans le gestionnaire de bibliothèques Arduino. `WiFiS3` est fournie par le core de la carte R4.
- Pas de tests unitaires. La « vérification matérielle » se fait en téléversant `TestCarte/TestCarte.ino`, qui fait tourner chaque moteur 1 s à pleine puis à 60/255 (séquence A, C, D).
- Le moniteur série doit être à **115200 bauds** (debug et logs `[WiFi]`, `[TCP]`, `[CMD]`).

## Architecture (big picture)

Le fichier `RegulationMoteur.ino` est le programme embarqué principal ; `PilotageMoteur.h` contient la classe de régulation réutilisable. `TestCarte/` et `old/`, ainsi que `RegulationMoteur.ino.backup`, `.old` et `.old1`, sont des copies historiques ou des outils de test : ne pas les modifier sauf demande explicite.

Flux de données, de bout en bout :

1. **Réception réseau** : la carte est un serveur TCP (port 80, IP fixe `192.168.1.3`). Le PC de pilotage envoie des trames binaires de 12 octets : `AA 55` (synchro), `0x52` (destinataire `DEVICE_ID`), séquence, puis trois `int16` big-endian (`x`, `y`, `rotation`, chacun dans [-255, 255]), puis un CRC-16/CCITT-FALSE sur les octets 2 à 9. `recevoir_tcp()` remplit un tampon `rx`, conservé d'une itération à l'autre comme le client TCP ; `process_rx()` se réaligne sur `AA 55` après une trame invalide.
2. **Acquittement** : chaque trame valide est acquittée par `send_ack()` : `AA 55 seq CRC(seq)` (5 octets). Le protocole côté PC doit être en phase avec ce format.
3. **Cinématique** : `calcule_consignes_moteurs()` convertit (x, y, rotation) en consignes de vitesse pour les 3 roues. Le moteur A est la roue droite, B l'arrière (branché sur le canal MD du shield), C la gauche. Si une consigne dépasse `VITESSE_MAX_MOTEURS` (115), toutes sont réduites proportionnellement pour garder la direction demandée. Les constantes géométriques (`RAYON_ROUES`, `RAYON_PLATEFORME`) et les coefficients sont dans le `.ino`.
4. **Régulation** : chaque moteur est une instance `PilotageMoteur<pinCodeur>` (template sur la broche du codeur). Son `begin()` installe une interruption sur les fronts montants du codeur, qui compte les impulsions et mesure la période sur `NB_PULSES_CODEUR_MOTEURS` impulsions. `execute()` calcule la vitesse mesurée, appelle un PID (`PID_v1`, sortie 0-255, échantillonnage 20 ms) et écrit le résultat avec `analogWrite`. Le sens est donné par `digitalWrite` sur la broche sens, dans `set_ConsigneVitesse()`.
5. **Ordre impératif** : dans `setup()`, `moteur_X.begin()` doit venir **après** les `pinMode()` des codeurs, sinon les interruptions ne sont pas correctement installées. Les sens des moteurs B et C sont inversés dans `setup()` (`set_InverseSensMoteur(true)`) ; le moteur A ne l'est pas.

Le câblage et le brochage sont décrits dans `Brochage plateforme holonome.xlsx` et les mesures de régulation dans `Performance régulation moteurs.xlsx`.

## Points d'attention

- **Secrets en clair** : le SSID et le mot de passe WiFi sont codés en dur dans `RegulationMoteur.ino` (`STASSID`, `STAPSK`), et `arduino_secrets.h` contient des identifiants similaires. Ne pas copier ces valeurs dans du code, des commits ou des réponses.
- Les moteurs s'arrêtent si le client TCP se déconnecte ou si le WiFi est perdu, mais pas après un simple silence : la console de pilotage n'envoie rien pendant la durée d'un mouvement.
- Chaque appel WiFi (`server.available()`, `client.connected()`, `WiFi.status()`) interroge le module WiFi et ralentit la boucle : le WiFi et le client ne sont vérifiés que toutes les `PERIODE_VERIF_CONNEXION` ms.
- `debug = true` dans `RegulationMoteur.ino` imprime toutes les `PERIODE_DEBUG` ms ; les écritures série bloquent la boucle de régulation.
- Les bugs corrigés et restants sont listés dans `BUGS.md`.
- Les broches sont propres à la carte L298P KeyStudio. Vérifier le brochage dans le `.xlsx` avant de modifier un `#define PIN_*`.
- Les fichiers `.ino.backup`, `.old`, `.old1` et `old/` ne sont pas utilisés par la compilation.
