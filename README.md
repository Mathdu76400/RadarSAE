# Pupitre Radar 24 GHz HLK-LD2450 & Tourelle Pan/Tilt PCA9685

Interface graphique temps réel en **Python / Tkinter** permettant de piloter un capteur radar millimétrique **Hi-Link HLK-LD2450 (24 GHz)** monté sur une tourelle motorisée **2 axes Pan/Tilt** contrôlée par une carte PWM I2C **PCA9685** (conçue pour **Raspberry Pi** et compatible **Windows / Linux**).

---

## Architecture matérielle

### 1. Capteur radar Hi-Link HLK-LD2450 (24 GHz)
* **Suivi multi-cibles :** jusqu'à **3 cibles simultanées** (`0x0090`).
* **Portée utile :** `0,75 m` à `6,0 m`.
* **Champ de vision horizontal :** `±60°` (cône de `120°`) ; champ vertical nominal `±35°`.
* **Protocole série (V1.03) :** trames binaires de **30 octets** en Little-Endian (`AA FF 03 00 ... 55 CC`), codage signe-amplitude sur 16 bits (`0x8000`).
* **Liaison UART :** `256000` bauds (défaut) ou `115200` bauds, 8N1, niveaux logiques `3,3 V`.

### 2. Tourelle motorisée Pan/Tilt (PCA9685)
* **Contrôleur PWM I2C :** **PCA9685** à `50 Hz` (`PRE_SCALE = 121`, `MODE2 OUTDRV = 0x04`), scanné automatiquement sur tous les bus `/dev/i2c-*` et les adresses `0x40` à `0x47`.
* **Canal `0` — Pan (Horizontal) :** `-90°` à `+90°` (balayage continu automatique ou contrôle manuel).
* **Canal `1` — Tilt (Vertical) :** `-30°` à `+30°` (réglage strictement manuel).
* **Impulsions servo :** `500 µs` (`-90°`) à `2500 µs` (`+90°`), neutre à `1500 µs`.

### 3. Plateformes supportées
* **Raspberry Pi OS :** détection prioritaire des ports UART natifs (`/dev/serial0`, `/dev/ttyAMA0`, `/dev/ttyS0`, `/dev/ttyAMA10`) et du bus I2C (`/dev/i2c-1`, etc.).
* **PC Windows / Linux :** connexion du radar via adaptateur USB-TTL (`WCH CH340/CH343`, `CP210x`, `FTDI`, `PL2303`).

---

## Fonctionnalités clés

* **Détection matérielle automatique & modes hybrides :**
  * **Mode Réel Complet :** radar HLK-LD2450 + carte moteurs PCA9685 connectés.
  * **Semi-Simulation :** moteurs PCA9685 réels avec radar simulé, ou radar HLK-LD2450 réel avec tourelle simulée.
  * **Simulation Complète :** génération de 3 cibles 3D aléatoires (fixes ou mobiles) et encodage en temps réel de trames binaires authentiques de 30 octets. Dès qu'un radar matériel est connecté, la génération aléatoire est totalement désactivée.
* **Invariance spatiale des cibles :** recalcul trigonométrique en temps réel des coordonnées cartésiennes `(X, Y, Z)` dans le repère fixe de la pièce en compensant l'angle Pan du capteur (les cibles restent immobiles dans la pièce pendant que le cône de `120°` pivote). Options `Inverser X` et `Inverser Pan` intégrées.
* **Filtrage strict hors portée :** toute cible hors du cône de `120°` (`±60°`) ou hors de la plage `0,75 m – 6,0 m` est masquée de la vue graphique et des fiches de coordonnées.
* **Double visualisation synchronisée :**
  * **Pupitre principal :** radar horizontal `360°` avec cône actif `120°`, traînées de déplacement, bandeau hexadécimal des 30 octets colorés en direct et panneau de commande.
  * **Fenêtre secondaire (*Coordonnées Cartésiennes & Plan Vertical*) :** tableau des coordonnées `(X, Y, Z en mm)`, distances 3D, vitesses et coupe verticale `(x, z)`.
* **Ergonomie :** bascule dynamique **Thème Sombre / Clair** synchronisée entre les deux fenêtres, barre d'état dimensionnée dynamiquement et verrouillage des commandes clavier en mode `AUTO`.

---

## Câblage de référence sur Raspberry Pi

| Module | Broche Module | Broche Raspberry Pi (GPIO / Header) | Remarque |
| :--- | :--- | :--- | :--- |
| **HLK-LD2450** | `VCC` | `5V` (Pin 2 ou 4) | Selon module / régulateur |
| **HLK-LD2450** | `GND` | `GND` (Pin 6) | Masse commune |
| **HLK-LD2450** | `TX` | `GPIO 15 / RXD0` (Pin 10) | Niveaux `3,3 V` |
| **HLK-LD2450** | `RX` | `GPIO 14 / TXD0` (Pin 8) | Niveaux `3,3 V` |
| **PCA9685** | `VCC` | `3,3 V` (Pin 1) | Alimentation logique I2C |
| **PCA9685** | `GND` | `GND` (Pin 9) | Masse commune |
| **PCA9685** | `SDA` | `GPIO 2 / SDA1` (Pin 3) | Bus I2C `/dev/i2c-1` |
| **PCA9685** | `SCL` | `GPIO 3 / SCL1` (Pin 5) | Bus I2C `/dev/i2c-1` |
| **PCA9685** | `V+` | Alimentation externe `5 V` | Pour les servomoteurs Pan (ch. `0`) et Tilt (ch. `1`) |

---

## Installation & Permissions sur Raspberry Pi

### 1. Activer les interfaces I2C et Serial
Ouvrez l'utilitaire de configuration Raspberry Pi :
```bash
sudo raspi-config
```
Dans **Interface Options** :
1. Activez **I2C**.
2. Dans **Serial Port** :
   * Désactivez la console série (*login shell over serial* : **No**).
   * Activez le matériel série (*serial port hardware* : **Yes**).
3. Redémarrez la Raspberry Pi (`sudo reboot`).

### 2. Ajouter l'utilisateur aux groupes système
Autorisez l'accès aux bus I2C et UART sans `sudo` :
```bash
sudo usermod -aG i2c,dialout $USER
```
*(Déconnectez-vous puis reconnectez-vous pour appliquer les groupes.)*

### 3. Installer les dépendances Python
```bash
git clone https://github.com/Mathdu76400/RadarSAE.git
cd RadarSAE
pip install -r requirements.txt
```
Ou via les paquets système Debian / Raspberry Pi OS (avec Tkinter) :
```bash
sudo apt update
sudo apt install -y python3-tk python3-serial python3-smbus2
```

---

## Utilisation & Commandes

Lancer le pupitre :
```bash
python3 src/pupitre_radar.py
```

### Raccourcis clavier
| Touche | Action |
| :--- | :--- |
| `←` / `→` | Pivoter le **Pan** horizontal (`-5°` / `+5°`, mode `MANUEL` uniquement) |
| `↑` / `↓` | Incliner le **Tilt** vertical (`+3°` / `-3°`, mode `MANUEL` uniquement) |
| `Espace` | Recentrer Pan (`0°`) et Tilt (`0°`) en mode `MANUEL` |
| `F11` | Activer / quitter le mode plein écran |
| `Échap` | Quitter le mode plein écran |

### Boutons de l'interface
* **`Moteur : AUTO / MANUEL`** : active le balayage automatique Pan (`-90°` à `+90°`, Tilt fixe, clavier verrouillé) ou le pilotage manuel.
* **`Centrer`** : replace la tourelle à `(0°, 0°)` et repasse en mode `MANUEL`.
* **`Détecter Matériel`** : relance le scan UART (`[RADAR]`) et I2C (`[PCA9685]`) avec logs de diagnostic dans le terminal.
* **`Nouvelles Cibles`** *(mode simulation uniquement)* : régénère 3 cibles 3D aléatoires.
* **`Thème`** : bascule entre le thème **Sombre** et le thème **Clair**.
* **`Coordonnées Cartésiennes & Plan Vertical`** : ouvre ou met au premier plan la fenêtre secondaire.

---

## Structure du dépôt

```text
pupitre-radar-ld2450-pantilt/
├── .gitignore               # Fichiers temporaires Python, venv, IDE, OS
├── README.md                # Documentation complète du projet
├── CHANGELOG.md             # Historique détaillé des versions (v1.0.0 à v1.3.0)
├── requirements.txt         # Dépendances Python (pyserial, smbus2)
└── src/
    └── pupitre_radar.py     # Application principale Tkinter (v1.3.0)
```
