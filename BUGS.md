# Inventaire des bugs

Inventaire établi par lecture du code (`RegulationMoteur.ino` et `PilotageMoteur.h`).
Rien n'a été testé sur le matériel ni compilé.

## Importants

1. **Trames perdues entre deux itérations de `loop()`** (`RegulationMoteur.ino`, `rx_len = 0`).
   Une trame coupée est perdue, et la resynchronisation ne survit pas à l'itération suivante.

2. **Pas de sécurité à la perte de connexion.** Sans client, `consigne_x/y/rotation` gardent leur
   dernière valeur et les moteurs continuent. `last_data` est calculé mais jamais utilisé : il n'y a
   aucun timeout.

3. **Vitesse mesurée figée à l'arrêt** (`PilotageMoteur.h`, `get_VitesseRotation()`).
   Le test de timeout est commenté, donc la vitesse garde sa dernière valeur quand le moteur cale.
   Le PID peut alors intégrer l'erreur jusqu'à saturer la commande, et le moteur repart brutalement
   quand les impulsions reprennent.

4. **Mot de passe WiFi dans le dépôt.** `STAPSK` est dans l'historique git depuis le commit initial.
   Si le dépôt est public, il faut changer le mot de passe et retirer le secret du code.

## À vérifier

5. **Conflit de broche possible.** `PIN_CLE` vaut 15 et `PIN_CODEUR_MOTEUR_D` vaut `A1`.
   Sur UNO R4, `A1` correspond à D15 : à confirmer dans `Brochage plateforme holonome.xlsx`.
   Sans effet aujourd'hui (les deux broches sont en `INPUT_PULLUP`), mais `PIN_CLE` n'est lue nulle part.

6. **Interruption sur `A1`.** `attachInterrupt(digitalPinToInterrupt(A1), ...)` n'est pas garanti sur
   R4 : si la broche n'accepte pas d'interruption, le codeur D ne compte rien.
   À confirmer dans la documentation du core R4.

7. **Serveur TCP non relancé après reconnexion WiFi.** `server.begin()` n'est appelé que dans
   `init_wifi()`. Après une reconnexion dans `loop()`, le serveur n'est peut-être plus à l'écoute.

8. **Client non fermé.** Quand `client.connected()` est faux, `client.stop()` n'est jamais appelé.

## Mineurs

9. **Debug série à chaque itération.** `debug = true` imprime dans `loop()` à chaque passage.
   Les écritures série bloquantes ralentissent la boucle (déjà noté dans CLAUDE.md).

10. **Consignes non bornées.** Les valeurs reçues ne sont pas contrôlées dans [-255, 255].
    La saturation finale limite la vitesse, mais aucune erreur n'est signalée.

11. **Division par zéro théorique** dans `get_VitesseRotation()` si `m_Duree_impulsion_codeur` vaut 0.
    Très improbable.

12. **`compte` défini dans un header** (`volatile int compte=0;`). Cela ne pose problème que si le
    header n'est inclus qu'une seule fois.

13. **Lecture non atomique** de `m_Duree_impulsion_codeur` (32 bits) entre `loop()` et l'interruption.
    Sans effet sur ARM 32 bits, mais à noter si la carte change.

## Code mort

`flag`, `buttonState`, `couleur`, `start_time`, `to_int16`, `I2C_ADDRESS`, `last_data` (écrit seulement),
les constantes de télécommande, `COEFFICIENT_REDUCTION_AV_AR` et `_DR_GA`, `COEFF_ROTATION`, et
`vitesse_rotation_moteur` / `TIMEOUT_CODEUR_MOTEURS` dans `PilotageMoteur.h`.
