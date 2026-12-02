# Changelog

Toutes les évolutions notables de **pupitre-radar-ld2450-pantilt** sont documentées dans ce fichier.

---

## [1.3.0] — Compatibilité Native Raspberry Pi (GPIO UART & Scan I2C Multi-Bus)

### Ajouts & Correctifs
* **Détection UART Raspberry Pi :** inclusion prioritaire des ports matériels GPIO (`/dev/serial0`, `/dev/ttyAMA0`, `/dev/ttyS0`, `/dev/ttyAMA10`) dédupliqués via `os.path.realpath`, envoi préalable de `CMD_END_CONFIG` pour sortir le capteur d'un éventuel mode commande et fenêtre d'écoute portée à `0,50 s`.
* **Scan I2C complet pour PCA9685 :** recherche automatique de la carte moteurs sur tous les bus `/dev/i2c-*` et adresses `0x40` à `0x47`, avec configuration explicite du registre `MODE2` (`OUTDRV = 0x04`) requis pour les servomoteurs.
* **Diagnostics matériels :** ajout de logs explicites dans le terminal (`[RADAR]` et `[PCA9685]`) pour faciliter le débogage matériel sur Raspberry Pi.

---

## [1.2.0] — Invariance Spatiale des Cibles, Filtrage Hors Portée & Ergonomie UI

### Ajouts & Correctifs
* **Invariance dans le repère de la pièce :** compensation trigonométrique de l'angle Pan lors du calcul des coordonnées `(X, Y, Z)` afin que les cibles détectées restent fixes dans la pièce pendant la rotation du radar (avec options `Inverser X` et `Inverser Pan`).
* **Masquage strict hors portée :** suppression complète de l'affichage graphique et des coordonnées pour toute cible située hors du cône de `120°` (`±60°`) ou hors de la plage `0,75 m – 6,0 m`.
* **Simulation conditionnelle :** désactivation totale de la génération aléatoire dès que le radar matériel est connecté (affichage exclusif des cibles réelles).
* **Comportement Tilt & UI :** le moteur Tilt reste strictement manuel (aucun mouvement automatique en mode `AUTO`). Calcul dynamique de la largeur du bandeau d'état pour éviter tout débordement de texte.

---

## [1.1.0] — Pupitre 360°, Tourelle Pan/Tilt PCA9685 & Mode Hybride

### Ajouts
* **Pilotage Moteurs PCA9685 (`0x40`) :** intégration du contrôle PWM 50 Hz sur I2C pour la tourelle 2 axes : Pan horizontal (`-90°` à `+90°`) et Tilt vertical (`-30°` à `+30°`).
* **Modes Auto & Manuel :** ajout du basculement `Moteur : AUTO` (balayage continu avec verrouillage du clavier) et `Moteur : MANUEL` (contrôle clavier via flèches directionnelles et `Espace`).
* **Architecture Hybride (Réel / Semi-Simulation / Simulation) :** détection indépendante du radar et de la carte moteurs, avec génération de cibles 3D aléatoires et encodage de trames 30 octets lorsque le radar est absent.
* **Fenêtre Secondaire :** ajout de la vue *Coordonnées Cartésiennes & Plan Vertical `(x, z)`* synchronisée avec le thème Clair/Sombre.

---

## [1.0.0] — Protocole HLK-LD2450 & Pupitre Radar 2D Initial

### Ajouts
* **Protocole Série V1.03 :** implémentation du décodeur binaire strict pour les trames de 30 octets (`AA FF 03 00 ... 55 CC`) en Little-Endian avec gestion du codage signe-amplitude (`0x8000`).
* **Interface de contrôle :** détection automatique des ports série (`256000` / `115200` bauds), activation du mode multi-cibles (`0x0090`) et affichage en temps réel des 30 octets hexadécimaux colorés.
* **Visualisation 2D :** carte polaire `±60°` (`0,75 m` à `6,0 m`) avec traînées de déplacement, jauges de distance et fiches cibles en français clair (*À gauche / En face / À droite*, *Se rapproche / S'éloigne*).
