# Inventaire des bugs

Inventaire établi par lecture du code (`RegulationMoteur.ino` et `PilotageMoteur.h`), corrigé le
27/12/2026. Les corrections compilent pour la carte UNO R4 WiFi et ont été essayées dans une simulation
sur PC. **Rien n'a encore été testé sur le robot.**

## Restent à traiter

- **Mot de passe WiFi dans le dépôt (4).** `STAPSK` est toujours dans le code et dans l'historique git.
  Si le dépôt est public, il faut changer le mot de passe et retirer le secret du code.

- **PC disparu sans fermer la connexion (2, en partie).** Si le PC plante ou perd le WiFi, le robot peut
  ne pas voir la déconnexion et garder sa dernière consigne. Un arrêt après un délai sans trame réglerait
  le problème, mais la console de pilotage n'envoie rien pendant la durée d'un mouvement : il faudrait
  d'abord qu'elle répète ses trames.

- **Serveur TCP après une reconnexion WiFi (7).** Le serveur devrait rester à l'écoute pendant la coupure :
  à vérifier sur le robot. Ne pas faire `server.end()` puis `server.begin()` à chaque reconnexion : le
  firmware du module WiFi ne décompte pas les serveurs fermés et refuse `begin()` après 4 appels.

## Corrigés

- **1. Trames perdues.** `rx` est conservé d'une itération à l'autre, ainsi que le client TCP :
  `server.available()` ne renvoie un client que s'il a des données en attente, ce qui faisait aussi perdre
  la deuxième de deux trames reçues ensemble.
- **2. Perte de connexion.** Les moteurs s'arrêtent si le client se déconnecte ou si le WiFi est perdu.
- **3. Vitesse figée à l'arrêt.** La vitesse mesurée baisse avec le temps écoulé depuis la dernière mesure.
  L'ancien timeout de 10 ms aurait mis à 0 toute vitesse inférieure à 36 tr/s environ. Quand la consigne
  est nulle, la commande est coupée et le terme intégral du PID est remis à zéro.
- **5. Conflit de broche.** `PIN_CLE` est supprimée.
- **6. Interruption sur `A1`.** Vérifié dans le core R4 1.6.0 : `A1`, 2 et 12 acceptent les interruptions
  sur la UNO R4 WiFi. `A0` ne les accepte pas.
- **8. Client non fermé.** `client.stop()` est appelé à la déconnexion.
- **9. Debug série.** L'affichage est limité à une fois toutes les 200 ms (`PERIODE_DEBUG`).
- **10. Consignes non bornées.** Elles sont limitées à [-255, 255], avec un message sur le port série.
- **11. Division par zéro**, **12. `compte` dans le header** (`inline`), **13. Lecture non atomique**.
- **Code mort** supprimé. Le moteur D, vestige du robot mecanum, s'appelle maintenant moteur B (roue
  arrière) ; ses broches n'ont pas changé.
