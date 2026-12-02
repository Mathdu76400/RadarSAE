"""Pupitre Radar HLK-LD2450 + Tourelle Pan/Tilt PCA9685 (Compatible Raspberry Pi) :
- Détection automatique du radar (UART Raspberry Pi /dev/serial0, ttyAMA0, ttyS0, USB-TTL).
- Détection automatique de la carte moteurs PCA9685 sur tous les bus /dev/i2c-* (0x40..0x47).
- Cibles aléatoires générées uniquement si le radar est absent ; en mode réel, seules les cibles vues s'affichent.
- Cibles hors de portée (< 0,75 m, > 6,0 m ou hors cône 120°) totalement masquées.
- Balayage moteur Auto (Pan -90°/+90° uniquement, clavier verrouillé) ou Manuel (Pan + Tilt clavier).
- Projection invariante des cibles dans le repère fixe de la pièce.
"""

from __future__ import annotations
from collections import deque
import glob
import math
import os
import random
import struct
import sys
import time
import tkinter as tk
from tkinter import font as tkfont

# ==============================================================================
# Constantes matérielles & Protocole HLK-LD2450 / PCA9685
# ==============================================================================
BAUDRATES_SUPPORTES = ["256000", "115200"]
BAUDRATE_DEFAUT = 256000
ENTETE_TRAME = b"\xAA\xFF\x03\x00"
FIN_TRAME = b"\x55\xCC"
TAILLE_TRAME = 30
MASQUE_SIGNE = 0x8000

# Limites physiques du radar et des axes moteurs
PORTEE_MIN_M = 0.75          # Distance minimale utile du LD2450 (0,75 m)
PORTEE_MAX_M = 6.00          # Portée maximale nominale (6,0 m)
DEMI_CONE_H_DEG = 60.0       # Champ horizontal nominal du LD2450 : ±60° (120° total)
DEMI_CONE_V_DEG = 35.0       # Champ vertical nominal du LD2450 : ±35°
Z_MIN_M, Z_MAX_M = -3.0, 3.0

PAN_MIN_DEG, PAN_MAX_DEG = -90.0, 90.0
TILT_MIN_DEG, TILT_MAX_DEG = -30.0, 30.0

# Configuration I2C PCA9685 (bus 1, adresse 0x40 par défaut)
PCA9685_BUS_I2C = 1
PCA9685_ADRESSE = 0x40
CANAL_SERVO_PAN = 0          # Canal 0 : horizontal (-90° à +90°)
CANAL_SERVO_TILT = 1         # Canal 1 : vertical (-30° à +30°)
SERVO_PULSE_MIN_US = 500.0   # Impulsion à -90°
SERVO_PULSE_MAX_US = 2500.0  # Impulsion à +90°

# Commandes officielles HLK-LD2450
CMD_ENABLE_CONFIG = bytes.fromhex("FD FC FB FA 04 00 FF 00 01 00 04 03 02 01")
CMD_MULTI_TARGET = bytes.fromhex("FD FC FB FA 02 00 90 00 04 03 02 01")
CMD_END_CONFIG = bytes.fromhex("FD FC FB FA 02 00 FE 00 04 03 02 01")

PUCES_USB_TTL = {
    0x1A86: "WCH CH343/CH340",
    0x10C4: "CP210x",
    0x0403: "FTDI",
    0x067B: "PL2303",
}

# Paramètres de mise en page et palettes
PERIODE_BOUCLE_MS = 50       # 20 Hz
REF_RADAR, REF_TABLEAU = (620, 500), (540, 440)
MIN_RADAR, MIN_TABLEAU = (380, 300), (340, 260)
SEUIL_COTE = 1.15
PART_PANNEAU_COTE, PART_PANNEAU_DESSOUS, PART_TABLEAU = 0.37, 0.44, 0.35
COLONNES_TABLEAU = (0.03, 0.18, 0.32, 0.46, 0.60, 0.74, 0.87)

COULEURS_CIBLES = ["#E63946", "#2A9D8F", "#F77F00"]

THEMES = {
    "dark": {
        "fond": "#0F172A",
        "panneau": "#1E293B",
        "carte": "#0B1120",
        "bordure": "#334155",
        "traits": "#38BDF8",
        "graduations": "#2DD4BF",
        "cone_fill": "#172A46",
        "cone_bord": "#38BDF8",
        "zone_morte": "#1E293B",
        "texte": "#CBD5E1",
        "secondaire": "#94A3B8",
        "titre": "#F8FAFC",
        "contour": "#F8FAFC",
        "bouton": "#2563EB",
        "bouton_auto": "#0D9488",
        "bouton_manuel": "#D97706",
        "octet_entete": "#1D4ED8",
        "octet_fin": "#6D28D9",
        "octet_vide": "#334155",
        "ok_bg": "#052E16",
        "ok_fg": "#4ADE80",
        "warn_bg": "#451A03",
        "warn_fg": "#FBBF24",
    },
    "light": {
        "fond": "#FFFFFF",
        "panneau": "#F3F5F8",
        "carte": "#E2E8F0",
        "bordure": "#9AA5B4",
        "traits": "#1F4E79",
        "graduations": "#0E7C7B",
        "cone_fill": "#DBEAFE",
        "cone_bord": "#2563EB",
        "zone_morte": "#CBD5E1",
        "texte": "#374151",
        "secondaire": "#64748B",
        "titre": "#111827",
        "contour": "#111827",
        "bouton": "#1F4E79",
        "bouton_auto": "#0E7C7B",
        "bouton_manuel": "#B45309",
        "octet_entete": "#2563EB",
        "octet_fin": "#7C3AED",
        "octet_vide": "#94A3B8",
        "ok_bg": "#DCFCE7",
        "ok_fg": "#166534",
        "warn_bg": "#FEF3C7",
        "warn_fg": "#92400E",
    },
}


# ==============================================================================
# Fonctions utilitaires
# ==============================================================================
def clamp(val: float, minimum: float, maximum: float) -> float:
    return min(max(val, minimum), maximum)


def normaliser_angle_deg(angle: float) -> float:
    """Ramène un angle en degrés dans l'intervalle [-180°, +180°]."""
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def facteur_echelle(largeur: float, hauteur: float, reference: tuple[int, int]) -> float:
    return max(min(largeur / reference[0], hauteur / reference[1]), 0.05)


def police(taille: int, echelle: float, gras: bool = False) -> tuple:
    return ("Arial", max(6, round(taille * echelle)), "bold" if gras else "normal")


def epaisseur(echelle: float) -> int:
    return max(1, round(2 * echelle))


# ==============================================================================
# Protocole binaire HLK-LD2450 (Encodage & Décodage 30 octets V1.03)
# ==============================================================================
class LD2450Protocole:
    """Encodeur et décodeur strictement conformes au protocole Hi-Link V1.03."""

    @staticmethod
    def decoder_signe_amplitude(val_16bits: int) -> int:
        """Bit 15 = 1 -> positif (+amplitude) ; Bit 15 = 0 -> négatif (-amplitude)."""
        amplitude = val_16bits & 0x7FFF
        return amplitude if (val_16bits & MASQUE_SIGNE) else -amplitude

    @staticmethod
    def encoder_signe_amplitude(valeur: float) -> int:
        """Encode un entier signé en format signe-amplitude 16 bits (bit 15 = 1 si >= 0)."""
        val_int = int(round(valeur))
        amplitude = min(abs(val_int), 0x7FFF)
        return (MASQUE_SIGNE | amplitude) if val_int >= 0 else amplitude

    @classmethod
    def encoder_trame(cls, cibles_locales: list[dict | None]) -> bytes:
        """Construit une trame binaire valide de 30 octets (AA FF 03 00 ... 55 CC)."""
        corps = bytearray(ENTETE_TRAME)
        for idx in range(3):
            c = cibles_locales[idx] if idx < len(cibles_locales) else None
            if c is None:
                corps.extend(b"\x00" * 8)
            else:
                raw_x = cls.encoder_signe_amplitude(c["x_mm"])
                raw_y = cls.encoder_signe_amplitude(c["y_mm"])
                raw_v = cls.encoder_signe_amplitude(c["vit_cm_s"])
                gate_mm = int(c.get("gate_mm", 360)) & 0xFFFF
                corps.extend(struct.pack("<HHHH", raw_x, raw_y, raw_v, gate_mm))
        corps.extend(FIN_TRAME)
        return bytes(corps)

    @classmethod
    def decoder_trame(cls, trame: bytes) -> list[dict | None]:
        """Décode les 3 emplacements cibles d'une trame de 30 octets."""
        cibles: list[dict | None] = []
        for idx in range(3):
            bloc = trame[4 + idx * 8 : 4 + (idx + 1) * 8]
            if bloc == b"\x00" * 8:
                cibles.append(None)
                continue

            raw_x, raw_y, raw_vit, gate_mm = struct.unpack("<HHHH", bloc)
            x_mm = cls.decoder_signe_amplitude(raw_x)
            y_mm = cls.decoder_signe_amplitude(raw_y)
            vit_cm_s = cls.decoder_signe_amplitude(raw_vit)

            if (x_mm == 0 and y_mm == 0) or y_mm <= 0:
                cibles.append(None)
                continue

            dist_m = math.hypot(x_mm, y_mm) / 1000.0
            angle_local_deg = math.degrees(math.atan2(x_mm, y_mm))
            cibles.append(
                {
                    "x_mm": x_mm,
                    "y_mm": y_mm,
                    "vit_cm_s": vit_cm_s,
                    "gate_mm": gate_mm,
                    "dist_m": dist_m,
                    "angle_local_deg": angle_local_deg,
                }
            )
        return cibles


# ==============================================================================
# Pilote matériel I2C PCA9685 (Servomoteurs Pan/Tilt)
# ==============================================================================
class ControleurMoteursPCA9685:
    """Pilote I2C PCA9685 avec scan multi-bus / multi-adresses sur Raspberry Pi."""

    def __init__(self, bus_id: int = PCA9685_BUS_I2C, adresse: int = PCA9685_ADRESSE):
        self.bus_id = bus_id
        self.adresse = adresse
        self._bus = None
        self.connecte = False
        self.info_materiel = "Simulé"
        self.dernier_diagnostic = ""

    def detecter_et_initialiser(self) -> bool:
        self.fermer()
        try:
            import smbus2 as smbus_mod
        except ImportError:
            try:
                import smbus as smbus_mod
            except ImportError:
                self.connecte = False
                self.info_materiel = "Simulé"
                self.dernier_diagnostic = "Module smbus2/smbus absent"
                print("[PCA9685] Module Python smbus2/smbus introuvable.")
                return False

        # Construire la liste des bus I2C disponibles sur la Raspberry Pi (bus 1 prioritaire)
        bus_candidats: list[int] = [self.bus_id]
        for chemin_i2c in sorted(glob.glob("/dev/i2c-*")):
            try:
                num_bus = int(chemin_i2c.rsplit("-", 1)[1])
                if num_bus not in bus_candidats:
                    bus_candidats.append(num_bus)
            except ValueError:
                continue

        # Tester 0x40 en priorité, puis 0x41..0x47 (si cavalier d'adresse soudé)
        adresses_candidates = [self.adresse] + [a for a in range(0x40, 0x48) if a != self.adresse]
        derniere_erreur = "Aucune carte PCA9685 détectée sur I2C"

        for bus_id in bus_candidats:
            if not sys.platform.startswith("win") and not os.path.exists(f"/dev/i2c-{bus_id}"):
                derniere_erreur = f"/dev/i2c-{bus_id} absent (I2C désactivé ?)"
                continue
            try:
                bus = smbus_mod.SMBus(bus_id)
            except Exception as exc:
                derniere_erreur = f"Ouverture /dev/i2c-{bus_id} : {exc}"
                continue

            for adr in adresses_candidates:
                try:
                    old_mode = bus.read_byte_data(adr, 0x00)
                    # MODE2 (0x01) : OUTDRV = 1 (0x04, sortie totem-pole pour servomoteurs)
                    bus.write_byte_data(adr, 0x01, 0x04)
                    # Passage en mode SLEEP (bit 4 = 0x10) avant d'écrire PRE_SCALE (50 Hz)
                    bus.write_byte_data(adr, 0x00, (old_mode & 0x7F) | 0x10)
                    time.sleep(0.005)
                    bus.write_byte_data(adr, 0xFE, 121)  # 50 Hz
                    # Réveil de l'oscillateur (SLEEP = 0)
                    bus.write_byte_data(adr, 0x00, old_mode & 0x6F)
                    time.sleep(0.005)
                    # Activation Auto-Increment (AI = 0x20) + ALLCALL (0x01)
                    bus.write_byte_data(adr, 0x00, (old_mode & 0x6F) | 0x21)

                    self._bus = bus
                    self.bus_id = bus_id
                    self.adresse = adr
                    self.connecte = True
                    self.info_materiel = f"PCA9685 (bus {bus_id}, 0x{adr:02X})"
                    self.dernier_diagnostic = f"OK sur /dev/i2c-{bus_id} @ 0x{adr:02X}"
                    print(f"[PCA9685] Carte détectée sur /dev/i2c-{bus_id} (adresse 0x{adr:02X}).")
                    return True
                except Exception as exc:
                    derniere_erreur = f"Bus {bus_id} @ 0x{adr:02X} : {exc}"
                    continue

            try:
                bus.close()
            except Exception:
                pass

        self.connecte = False
        self.info_materiel = "Simulé"
        self.dernier_diagnostic = derniere_erreur
        print(f"[PCA9685] Non détectée ({derniere_erreur}).")
        return False

    def positionner_angles(self, pan_deg: float, tilt_deg: float):
        if not self.connecte or self._bus is None:
            return
        try:
            self._ecrire_angle_canal(CANAL_SERVO_PAN, clamp(pan_deg, PAN_MIN_DEG, PAN_MAX_DEG))
            self._ecrire_angle_canal(CANAL_SERVO_TILT, clamp(tilt_deg, TILT_MIN_DEG, TILT_MAX_DEG))
        except Exception:
            self.connecte = False
            self.info_materiel = "Simulé"

    def _ecrire_angle_canal(self, canal: int, angle_deg: float):
        pulse_us = 1500.0 + (angle_deg / 90.0) * ((SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) / 2.0)
        pulse_us = clamp(pulse_us, SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US)
        off_tick = int(round(pulse_us * 4096.0 / 20000.0))
        reg_base = 0x06 + 4 * canal
        self._bus.write_i2c_block_data(
            self.adresse,
            reg_base,
            [0x00, 0x00, off_tick & 0xFF, (off_tick >> 8) & 0xFF],
        )

    def fermer(self):
        if self._bus is not None:
            try:
                self._bus.close()
            except Exception:
                pass
            self._bus = None
        self.connecte = False


# ==============================================================================
# Pilote matériel UART HLK-LD2450
# ==============================================================================
class LecteurRadarLD2450:
    """Détecte et lit le flux série 30 octets du radar HLK-LD2450 (GPIO UART RPi + USB-TTL)."""

    def __init__(self):
        self._serial = None
        self._tampon = bytearray()
        self.connecte = False
        self.port_actif = ""
        self.baud_actif = BAUDRATE_DEFAUT
        self.info_materiel = "Simulé"
        self.dernier_diagnostic = ""

    def detecter_et_ouvrir(self) -> bool:
        self.fermer()
        try:
            import serial
            from serial.tools import list_ports
        except ImportError:
            self.info_materiel = "Simulé"
            self.dernier_diagnostic = "pyserial absent"
            print("[RADAR] Module Python pyserial introuvable.")
            return False

        est_windows = sys.platform.startswith("win")
        candidats: list[str] = []
        chemins_reels_vus: set[str] = set()

        def ajouter_candidat(chemin: str, prioritaire: bool = False):
            if not chemin:
                return
            if not est_windows and not os.path.exists(chemin):
                return
            reel = os.path.realpath(chemin) if not est_windows else chemin
            if reel in chemins_reels_vus:
                return
            chemins_reels_vus.add(reel)
            if prioritaire:
                candidats.insert(0, chemin)
            else:
                candidats.append(chemin)

        # 1. Ports UART natifs de la Raspberry Pi (/dev/serial0 -> ttyS0 ou ttyAMA0)
        if not est_windows:
            for port_rpi in ("/dev/serial0", "/dev/ttyAMA0", "/dev/ttyS0", "/dev/ttyAMA10"):
                ajouter_candidat(port_rpi, prioritaire=True)

        # 2. Adaptateurs USB-TTL (/dev/ttyUSB*, /dev/ttyACM*, COMx)
        for p in list_ports.comports():
            desc = (p.description or "").upper()
            est_usb_ttl = (p.vid in PUCES_USB_TTL) or any(
                k in desc for k in ("CH34", "CP210", "FTDI", "USB", "ACM", "AMA", "SERIAL")
            )
            ajouter_candidat(p.device, prioritaire=est_usb_ttl)

        if not candidats:
            self.connecte = False
            self.info_materiel = "Simulé"
            self.dernier_diagnostic = "Aucun port série trouvé"
            print("[RADAR] Aucun port série disponible.")
            return False

        erreurs_ports: list[str] = []
        for port in candidats:
            for baud_str in BAUDRATES_SUPPORTES:
                baud = int(baud_str)
                try:
                    ser = serial.Serial(
                        port=port,
                        baudrate=baud,
                        bytesize=serial.EIGHTBITS,
                        parity=serial.PARITY_NONE,
                        stopbits=serial.STOPBITS_ONE,
                        timeout=0.04,
                    )
                    try:
                        ser.dtr = False
                        ser.rts = False
                    except Exception:
                        pass

                    # Sortir le LD2450 d'un éventuel mode configuration resté actif
                    try:
                        ser.write(CMD_END_CONFIG)
                        ser.flush()
                    except Exception:
                        pass

                    time.sleep(0.05)
                    ser.reset_input_buffer()
                    scan = bytearray()
                    fin = time.monotonic() + 0.50
                    while time.monotonic() < fin:
                        data = ser.read(ser.in_waiting or 1)
                        if data:
                            scan.extend(data)
                            idx = scan.find(ENTETE_TRAME)
                            if idx != -1 and len(scan) - idx >= TAILLE_TRAME:
                                if scan[idx : idx + TAILLE_TRAME].endswith(FIN_TRAME):
                                    self._serial = ser
                                    self._tampon = bytearray(scan[idx:])
                                    self.connecte = True
                                    self.port_actif = port
                                    self.baud_actif = baud
                                    self.info_materiel = f"LD2450 ({port})"
                                    self.dernier_diagnostic = f"OK sur {port} @ {baud}"
                                    print(f"[RADAR] HLK-LD2450 détecté sur {port} ({baud} bauds).")
                                    return True
                    ser.close()
                except Exception as exc:
                    erreurs_ports.append(f"{port} : {exc}")
                    continue

        self.connecte = False
        self.info_materiel = "Simulé"
        self.dernier_diagnostic = erreurs_ports[0] if erreurs_ports else "Aucune trame LD2450 reçue"
        print(f"[RADAR] Non détecté ({self.dernier_diagnostic}). Ports testés : {candidats}")
        return False

    def lire_derniere_trame(self) -> tuple[bool, bytes | None]:
        """Retourne (liaison_ok, derniere_trame_ou_None)."""
        if not self.connecte or self._serial is None:
            return False, None
        try:
            if self._serial.in_waiting > 0:
                self._tampon.extend(self._serial.read(self._serial.in_waiting))
            derniere: bytes | None = None
            while len(self._tampon) >= TAILLE_TRAME:
                idx = self._tampon.find(ENTETE_TRAME)
                if idx == -1:
                    del self._tampon[:-3]
                    break
                if idx > 0:
                    del self._tampon[:idx]
                if len(self._tampon) < TAILLE_TRAME:
                    break
                if self._tampon[:TAILLE_TRAME].endswith(FIN_TRAME):
                    derniere = bytes(self._tampon[:TAILLE_TRAME])
                    del self._tampon[:TAILLE_TRAME]
                else:
                    del self._tampon[0]
            return True, derniere
        except Exception:
            self.fermer()
            self.info_materiel = "Simulé"
            return False, None

    def activer_multi_cibles(self) -> bool:
        if not self.connecte or self._serial is None:
            return False
        try:
            for cmd in (CMD_ENABLE_CONFIG, CMD_MULTI_TARGET, CMD_END_CONFIG):
                self._serial.write(cmd)
                self._serial.flush()
                time.sleep(0.05)
            self._serial.reset_input_buffer()
            self._tampon.clear()
            return True
        except Exception:
            return False

    def fermer(self):
        if self._serial is not None:
            try:
                if self._serial.is_open:
                    self._serial.close()
            except Exception:
                pass
            self._serial = None
        self.connecte = False


# ==============================================================================
# Modèle Cible 3D (Repère fixe de la pièce)
# ==============================================================================
class Cible3D:
    """Représente une cible dans le repère fixe de la pièce (X, Y, Z en mètres)."""

    def __init__(self, id_cible: str, couleur: str):
        self.id_cible = id_cible
        self.couleur = couleur
        self.x_m = 0.0
        self.y_m = 0.0
        self.z_m = 0.0
        self.vx_m_s = 0.0
        self.vy_m_s = 0.0
        self.vz_m_s = 0.0
        self.detectee = False
        self.distance_3d = 0.0
        self.vitesse_m_s = 0.0
        self.trace: deque[tuple[float, float]] = deque(maxlen=18)

    def reinitialiser_vide(self):
        """Efface la cible (utilisé dès que le vrai radar est connecté ou hors portée)."""
        self.x_m = 0.0
        self.y_m = 0.0
        self.z_m = 0.0
        self.vx_m_s = 0.0
        self.vy_m_s = 0.0
        self.vz_m_s = 0.0
        self.detectee = False
        self.distance_3d = 0.0
        self.vitesse_m_s = 0.0
        self.trace.clear()

    def initialiser_aleatoire(self):
        """Place la cible aléatoirement dans la pièce (uniquement utilisé quand le radar est débranché)."""
        dist_h = random.uniform(1.1, PORTEE_MAX_M - 0.5)
        azimut_rad = math.radians(random.uniform(-135.0, 135.0))
        self.x_m = dist_h * math.sin(azimut_rad)
        self.y_m = dist_h * math.cos(azimut_rad)
        self.z_m = random.uniform(-1.5, 1.5)

        cap = random.uniform(0.0, 2.0 * math.pi)
        v_horiz = random.uniform(0.20, 0.45)
        self.vx_m_s = v_horiz * math.cos(cap)
        self.vy_m_s = v_horiz * math.sin(cap)
        self.vz_m_s = random.uniform(-0.08, 0.08)
        self.detectee = False
        self.distance_3d = math.hypot(self.x_m, self.y_m, self.z_m)
        self.vitesse_m_s = math.hypot(self.vx_m_s, self.vy_m_s, self.vz_m_s)
        self.trace.clear()

    def avancer_simulation(self, dt: float):
        """Déplace la cible dans le repère fixe de la pièce (uniquement en simulation)."""
        nx = self.x_m + self.vx_m_s * dt
        ny = self.y_m + self.vy_m_s * dt
        nz = self.z_m + self.vz_m_s * dt

        dist_h = math.hypot(nx, ny)
        if dist_h < 0.9 or dist_h > PORTEE_MAX_M - 0.3:
            self.vx_m_s = -self.vx_m_s
            self.vy_m_s = -self.vy_m_s
        else:
            self.x_m, self.y_m = nx, ny

        if nz < -2.2 or nz > 2.2:
            self.vz_m_s = -self.vz_m_s
        else:
            self.z_m = nz

        self.distance_3d = math.hypot(self.x_m, self.y_m, self.z_m)
        self.vitesse_m_s = math.hypot(self.vx_m_s, self.vy_m_s, self.vz_m_s)

    def projeter_dans_cone_radar(
        self, pan_deg: float, tilt_deg: float, inverser_x: bool, inverser_pan: bool
    ) -> dict | None:
        """Calcule la mesure locale vue par le capteur simulé orienté à (pan_deg, tilt_deg).
        Si la cible est hors portée ou hors cône 120°, elle est masquée (detectee = False).
        """
        dist_h = math.hypot(self.x_m, self.y_m)
        if dist_h < 1e-4:
            self.detectee = False
            self.trace.clear()
            return None

        pan_effectif = -pan_deg if inverser_pan else pan_deg
        azimut_monde_deg = math.degrees(math.atan2(self.x_m, self.y_m))
        angle_local_h = normaliser_angle_deg(azimut_monde_deg - pan_effectif)

        elev_monde_deg = math.degrees(math.atan2(self.z_m, dist_h))
        angle_local_v = elev_monde_deg - tilt_deg

        dist_3d = math.hypot(dist_h, self.z_m)
        dans_portee = (
            abs(angle_local_h) <= DEMI_CONE_H_DEG
            and abs(angle_local_v) <= DEMI_CONE_V_DEG
            and PORTEE_MIN_M <= dist_3d <= PORTEE_MAX_M
        )
        if not dans_portee:
            self.detectee = False
            self.trace.clear()
            return None

        self.detectee = True
        self.trace.append((self.x_m, self.y_m))

        r_capteur_mm = dist_3d * 1000.0
        signe_x = -1 if inverser_x else 1
        x_local_mm = signe_x * r_capteur_mm * math.sin(math.radians(angle_local_h))
        y_local_mm = r_capteur_mm * math.cos(math.radians(angle_local_h))

        ux, uy, uz = self.x_m / dist_3d, self.y_m / dist_3d, self.z_m / dist_3d
        vit_radiale_cm_s = (self.vx_m_s * ux + self.vy_m_s * uy + self.vz_m_s * uz) * 100.0

        return {
            "x_mm": round(x_local_mm),
            "y_mm": round(y_local_mm),
            "vit_cm_s": round(vit_radiale_cm_s),
            "gate_mm": 360,
        }

    def mettre_a_jour_depuis_radar_reel(
        self,
        mesure_locale: dict | None,
        pan_deg: float,
        tilt_deg: float,
        inverser_x: bool,
        inverser_pan: bool,
    ):
        """Projette une mesure du vrai LD2450 dans le repère fixe de la pièce (X, Y, Z)
        en soustrayant la rotation du moteur Pan pour que la cible reste fixe dans la pièce.
        """
        if mesure_locale is None:
            self.reinitialiser_vide()
            return

        signe_x = -1 if inverser_x else 1
        x_corr_mm = mesure_locale["x_mm"] * signe_x
        y_corr_mm = mesure_locale["y_mm"]

        r_capteur_m = math.hypot(x_corr_mm, y_corr_mm) / 1000.0
        angle_local_h = math.degrees(math.atan2(x_corr_mm, y_corr_mm))

        # Si hors portée physique [0,75 m .. 6,0 m] ou hors cône ±60°, ne pas afficher
        if not (PORTEE_MIN_M <= r_capteur_m <= PORTEE_MAX_M) or abs(angle_local_h) > DEMI_CONE_H_DEG:
            self.reinitialiser_vide()
            return

        pan_effectif = -pan_deg if inverser_pan else pan_deg
        azimut_monde_rad = math.radians(pan_effectif + angle_local_h)
        tilt_rad = math.radians(tilt_deg)

        dist_h_monde = r_capteur_m * math.cos(tilt_rad)
        self.x_m = dist_h_monde * math.sin(azimut_monde_rad)
        self.y_m = dist_h_monde * math.cos(azimut_monde_rad)
        self.z_m = clamp(r_capteur_m * math.sin(tilt_rad), Z_MIN_M, Z_MAX_M)
        self.distance_3d = r_capteur_m
        self.vitesse_m_s = abs(mesure_locale["vit_cm_s"]) / 100.0
        self.detectee = True
        self.trace.append((self.x_m, self.y_m))


# ==============================================================================
# Fenêtre secondaire : Coordonnées Cartésiennes, Trame & Plan Vertical (x, z)
# ==============================================================================
class VueCoordonnees(tk.Toplevel):
    """Fenêtre secondaire synchronisée : tableau cartésien, trame 30 octets et coupe verticale (x, z)."""

    def __init__(self, parent: tk.Tk, cibles: list[Cible3D], theme: dict):
        super().__init__(parent)
        self.title("Coordonnées Cartésiennes, Trame & Plan Vertical (x, z)")
        self.cibles = cibles
        self.theme = theme
        self.trame_hex = "AA FF 03 00 " + "00 " * 24 + "55 CC"
        self.pan_deg = 0.0
        self.tilt_deg = 0.0

        self.canvas = tk.Canvas(self, bg=theme["panneau"], highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e: self.dessiner())

        ecran_w = self.winfo_screenwidth()
        ecran_h = self.winfo_screenheight()
        w = min(REF_TABLEAU[0], ecran_w)
        h = min(REF_TABLEAU[1], ecran_h)
        self.geometry(f"{w}x{h}+{max(0, ecran_w - w)}+0")
        self.minsize(min(MIN_TABLEAU[0], ecran_w), min(MIN_TABLEAU[1], ecran_h))

    def actualiser(self, trame_bytes: bytes, pan_deg: float, tilt_deg: float):
        self.trame_hex = " ".join(f"{b:02X}" for b in trame_bytes)
        self.pan_deg = pan_deg
        self.tilt_deg = tilt_deg
        self.dessiner()

    def dessiner(self):
        t = self.theme
        self.configure(bg=t["panneau"])
        self.canvas.configure(bg=t["panneau"])
        self.canvas.delete("all")

        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 10 or h < 10:
            return
        e = facteur_echelle(w, h, REF_TABLEAU)
        h_tab = h * PART_TABLEAU
        h_trame = 24 * e

        self._dessiner_tableau(w, h_tab, e)
        self.canvas.create_line(0, h_tab, w, h_tab, fill=t["bordure"])

        self.canvas.create_text(
            10 * e,
            h_tab + h_trame / 2,
            text=f"Trame : {self.trame_hex}",
            anchor="w",
            fill=t["traits"],
            font=("Consolas", max(6, round(7 * e)), "bold"),
        )
        y_plan = h_tab + h_trame
        self.canvas.create_line(0, y_plan, w, y_plan, fill=t["bordure"])
        self._dessiner_plan_vertical(0, y_plan, w, h, e)

    def _dessiner_tableau(self, w: float, h_tableau: float, e: float):
        t = self.theme
        h_entete = h_tableau * 0.30
        entetes = ["Cible", "x [mm]", "y [mm]", "z [mm]", "Dist. [m]", "Vit. [m/s]", "État"]
        for col, texte in enumerate(entetes):
            self.canvas.create_text(
                w * COLONNES_TABLEAU[col],
                h_entete / 2,
                text=texte,
                anchor="w",
                fill=t["titre"],
                font=police(8, e, True),
            )

        h_ligne = (h_tableau - h_entete) / len(self.cibles)
        for idx, c in enumerate(self.cibles):
            y = h_entete + h_ligne * (idx + 0.5)
            if c.detectee:
                valeurs = [
                    c.id_cible,
                    f"{round(c.x_m * 1000):+d}",
                    f"{round(c.y_m * 1000):+d}",
                    f"{round(c.z_m * 1000):+d}",
                    f"{c.distance_3d:.2f}",
                    f"{c.vitesse_m_s:.2f}",
                    "Visible",
                ]
            else:
                valeurs = [c.id_cible, "—", "—", "—", "—", "—", "Hors portée"]

            for col, val in enumerate(valeurs):
                couleur_txt = (
                    c.couleur
                    if col == 0
                    else (t["graduations"] if (col == 6 and c.detectee) else (t["texte"] if c.detectee else t["secondaire"]))
                )
                self.canvas.create_text(
                    w * COLONNES_TABLEAU[col],
                    y,
                    text=str(val),
                    anchor="w",
                    fill=couleur_txt,
                    font=police(8, e, col in (0, 6)),
                )

    def _dessiner_plan_vertical(self, x0: float, y0: float, x1: float, y1: float, e: float):
        t = self.theme
        zx0, zx1, zy0, zy1 = x0 + 30 * e, x1 - 18 * e, y0 + 28 * e, y1 - 16 * e
        cx, cy, trait = (zx0 + zx1) / 2, (zy0 + zy1) / 2, epaisseur(e)
        px_x = max((zx1 - zx0) / (2 * PORTEE_MAX_M), 0.01)
        px_z = max((zy1 - zy0) / (Z_MAX_M - Z_MIN_M), 0.01)

        self.canvas.create_text(
            x0 + 10 * e,
            y0 + 7 * e,
            anchor="nw",
            fill=t["titre"],
            text=f"Plan vertical (x, z) — Tilt manuel : {self.tilt_deg:+.0f}°",
            font=police(8, e, True),
        )

        # Axes x et z
        self.canvas.create_line(zx0, cy, zx1, cy, fill=t["titre"], width=trait)
        self.canvas.create_line(cx, zy0, cx, zy1, fill=t["traits"], width=trait)
        self.canvas.create_text(cx - 5 * e, cy + 4 * e, text="0", anchor="ne", fill=t["texte"], font=police(7, e))

        for k in range(-int(PORTEE_MAX_M), int(PORTEE_MAX_M) + 1):
            x = cx + k * px_x
            self.canvas.create_line(x, cy - 3 * e, x, cy + 3 * e, fill=t["traits"])
            if k != 0:
                self.canvas.create_text(x, cy + 5 * e, text=str(k), anchor="n", fill=t["texte"], font=police(7, e))

        for k in range(int(Z_MIN_M), int(Z_MAX_M) + 1):
            if k == 0:
                continue
            y = cy - k * px_z
            self.canvas.create_line(cx - 3 * e, y, cx + 3 * e, y, fill=t["traits"])
            self.canvas.create_text(cx - 5 * e, y, text=f"{k}m", anchor="e", fill=t["texte"], font=police(7, e))

        self.canvas.create_text(zx1, cy - 5 * e, text="x [m]", anchor="se", fill=t["titre"], font=police(7, e, True))
        self.canvas.create_text(cx + 5 * e, zy0, text="z [m]", anchor="nw", fill=t["titre"], font=police(7, e, True))

        # Cibles : ne rien afficher si hors de portée
        r_cible = max(4.0, 5.5 * e)
        for c in self.cibles:
            if not c.detectee:
                continue
            px = cx + clamp(c.x_m, -PORTEE_MAX_M, PORTEE_MAX_M) * px_x
            py = cy - clamp(c.z_m, Z_MIN_M, Z_MAX_M) * px_z
            self.canvas.create_oval(
                px - r_cible, py - r_cible, px + r_cible, py + r_cible,
                fill=c.couleur, outline=t["contour"], width=trait
            )
            self.canvas.create_text(
                px + 7 * e, py - 5 * e, text=c.id_cible, anchor="sw",
                fill=c.couleur, font=police(7, e, True)
            )


# ==============================================================================
# Fenêtre principale : Pupitre Radar 360° + Cône 120° + Moteurs Pan/Tilt
# ==============================================================================
class InterfaceRadar:
    """Pupitre principal : vue horizontale 360° avec cône 120° orientable, trame 30 octets et panneaux."""

    def __init__(self):
        self.mode_sombre = True
        self.plein_ecran = False
        self.mode_auto_moteur = True      # True = Pan Auto (clavier bloqué), False = Manuel (Pan + Tilt clavier)
        self.cibles_mobiles = True
        self.inverser_x = True            # Convention montage face à la pièce
        self.inverser_pan = False

        # Angles courants des moteurs Pan (-90°..+90°) et Tilt (-30°..+30°)
        self.pan_deg = 0.0
        self.tilt_deg = 0.0
        self._sens_pan = 1.0
        self._dernier_tick = time.monotonic()

        # Pilotes matériels
        self.moteurs = ControleurMoteursPCA9685()
        self.radar = LecteurRadarLD2450()

        # 3 cibles dans le repère fixe de la pièce (initialisées vides ; générées seulement si radar absent)
        self.cibles: list[Cible3D] = [
            Cible3D(f"Cible {i + 1}", COULEURS_CIBLES[i]) for i in range(3)
        ]

        self.derniere_trame = ENTETE_TRAME + b"\x00" * 24 + FIN_TRAME
        self.fenetre_coordonnees: VueCoordonnees | None = None

        self.fenetre = tk.Tk()
        self.fenetre.title("Pupitre Radar HLK-LD2450 • Tourelle Pan/Tilt (-90°/+90° • -30°/+30°)")
        self._configurer_fenetre()

        self.canvas = tk.Canvas(self.fenetre, bg=self.theme["fond"], highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda e: self.dessiner())

        # Zones cliquables sur le canevas
        self.canvas.tag_bind("btn_mode_moteur", "<Button-1>", lambda e: self.basculer_mode_moteur())
        self.canvas.tag_bind("btn_centrer", "<Button-1>", lambda e: self.centrer_moteurs())
        self.canvas.tag_bind("btn_nouvelles_cibles", "<Button-1>", lambda e: self.regenerer_cibles())
        self.canvas.tag_bind("btn_detecter", "<Button-1>", lambda e: self.detecter_materiel())
        self.canvas.tag_bind("btn_coordonnees", "<Button-1>", lambda e: self.ouvrir_coordonnees())
        self.canvas.tag_bind("btn_theme", "<Button-1>", lambda e: self.basculer_theme())
        self.canvas.tag_bind("chk_mobiles", "<Button-1>", lambda e: self.basculer_cibles_mobiles())
        self.canvas.tag_bind("chk_inv_x", "<Button-1>", lambda e: self.basculer_inverser_x())
        self.canvas.tag_bind("chk_inv_pan", "<Button-1>", lambda e: self.basculer_inverser_pan())

        for tag in (
            "btn_mode_moteur",
            "btn_centrer",
            "btn_nouvelles_cibles",
            "btn_detecter",
            "btn_coordonnees",
            "btn_theme",
            "chk_mobiles",
            "chk_inv_x",
            "chk_inv_pan",
        ):
            self.canvas.tag_bind(tag, "<Enter>", lambda e: self.canvas.configure(cursor="hand2"))
            self.canvas.tag_bind(tag, "<Leave>", lambda e: self.canvas.configure(cursor=""))

        # Contrôle clavier (strictement verrouillé lorsque mode_auto_moteur == True)
        self.fenetre.bind("<Left>", lambda e: self._gerer_clavier(-5.0, 0.0))
        self.fenetre.bind("<Right>", lambda e: self._gerer_clavier(+5.0, 0.0))
        self.fenetre.bind("<Up>", lambda e: self._gerer_clavier(0.0, +3.0))
        self.fenetre.bind("<Down>", lambda e: self._gerer_clavier(0.0, -3.0))
        self.fenetre.bind("<space>", lambda e: self._gerer_clavier_centre())
        self.fenetre.bind("<F11>", lambda e: self._basculer_plein_ecran())
        self.fenetre.bind("<Escape>", lambda e: self._quitter_plein_ecran())
        self.fenetre.protocol("WM_DELETE_WINDOW", self._fermer)

        self.detecter_materiel()
        self.fenetre.after(PERIODE_BOUCLE_MS, self._boucle_principale)

    @property
    def theme(self) -> dict:
        return THEMES["dark" if self.mode_sombre else "light"]

    @property
    def libelle_mode_systeme(self) -> str:
        if self.radar.connecte and self.moteurs.connecte:
            return f"MODE RÉEL ({self.radar.info_materiel} + {self.moteurs.info_materiel})"
        if self.moteurs.connecte and not self.radar.connecte:
            return f"SEMI-SIM ({self.moteurs.info_materiel} • Radar simulé)"
        if self.radar.connecte and not self.moteurs.connecte:
            return f"SEMI-SIM ({self.radar.info_materiel} • Moteurs simulés)"
        return "SIMULATION (Cibles 3D + Trames générées)"

    def _configurer_fenetre(self):
        ecran_w = self.fenetre.winfo_screenwidth()
        ecran_h = self.fenetre.winfo_screenheight()
        self.fenetre.minsize(min(MIN_RADAR[0], ecran_w), min(MIN_RADAR[1], ecran_h))

        largeur = min(1160, ecran_w)
        hauteur = min(720, ecran_h)
        pos_x = max(0, (ecran_w - largeur) // 2)
        pos_y = max(0, (ecran_h - hauteur) // 2)
        self.fenetre.geometry(f"{largeur}x{hauteur}+{pos_x}+{pos_y}")

    # ==========================================================================
    # Détection matérielle & Actions utilisateur
    # ==========================================================================
    def detecter_materiel(self):
        self.moteurs.detecter_et_initialiser()
        if self.moteurs.connecte:
            self.moteurs.positionner_angles(self.pan_deg, self.tilt_deg)

        radar_trouve = self.radar.detecter_et_ouvrir()
        if radar_trouve:
            self.radar.activer_multi_cibles()
            for c in self.cibles:
                c.reinitialiser_vide()
            self.derniere_trame = ENTETE_TRAME + b"\x00" * 24 + FIN_TRAME
        else:
            for c in self.cibles:
                c.initialiser_aleatoire()
        self.dessiner()

    def basculer_mode_moteur(self):
        self.mode_auto_moteur = not self.mode_auto_moteur
        self.dessiner()

    def centrer_moteurs(self):
        if self.mode_auto_moteur:
            self.mode_auto_moteur = False
        self.pan_deg = 0.0
        self.tilt_deg = 0.0
        self.moteurs.positionner_angles(0.0, 0.0)
        self.dessiner()

    def regenerer_cibles(self):
        """Régénère des cibles aléatoires uniquement si le radar n'est pas branché."""
        if self.radar.connecte:
            return
        for c in self.cibles:
            c.initialiser_aleatoire()
        self.dessiner()

    def basculer_cibles_mobiles(self):
        if self.radar.connecte:
            return
        self.cibles_mobiles = not self.cibles_mobiles
        self.dessiner()

    def basculer_inverser_x(self):
        self.inverser_x = not self.inverser_x
        self.dessiner()

    def basculer_inverser_pan(self):
        self.inverser_pan = not self.inverser_pan
        self.dessiner()

    def _gerer_clavier(self, delta_pan: float, delta_tilt: float):
        """Déplace les moteurs uniquement en mode MANUEL (aucun effet en mode AUTO)."""
        if self.mode_auto_moteur:
            return
        self.pan_deg = clamp(self.pan_deg + delta_pan, PAN_MIN_DEG, PAN_MAX_DEG)
        self.tilt_deg = clamp(self.tilt_deg + delta_tilt, TILT_MIN_DEG, TILT_MAX_DEG)
        self.moteurs.positionner_angles(self.pan_deg, self.tilt_deg)

    def _gerer_clavier_centre(self):
        if self.mode_auto_moteur:
            return
        self.pan_deg = 0.0
        self.tilt_deg = 0.0
        self.moteurs.positionner_angles(0.0, 0.0)

    def basculer_theme(self):
        self.mode_sombre = not self.mode_sombre
        self.fenetre.configure(bg=self.theme["fond"])
        self.canvas.configure(bg=self.theme["fond"])
        self.dessiner()
        if self.fenetre_coordonnees is not None and self.fenetre_coordonnees.winfo_exists():
            self.fenetre_coordonnees.theme = self.theme
            self.fenetre_coordonnees.dessiner()

    def ouvrir_coordonnees(self):
        if self.fenetre_coordonnees is None or not self.fenetre_coordonnees.winfo_exists():
            self.fenetre_coordonnees = VueCoordonnees(self.fenetre, self.cibles, self.theme)
        self.fenetre_coordonnees.theme = self.theme
        self.fenetre_coordonnees.actualiser(self.derniere_trame, self.pan_deg, self.tilt_deg)
        self.fenetre_coordonnees.lift()

    # ==========================================================================
    # Boucle temps réel (Moteurs + Acquisition / Simulation + Rendu)
    # ==========================================================================
    def _boucle_principale(self):
        maintenant = time.monotonic()
        dt = clamp(maintenant - self._dernier_tick, 0.005, 0.2)
        self._dernier_tick = maintenant

        # 1. Rotation automatique horizontale Pan (-90°/+90°) uniquement — Tilt jamais automatique
        if self.mode_auto_moteur:
            self.pan_deg += self._sens_pan * 36.0 * dt
            if self.pan_deg >= PAN_MAX_DEG:
                self.pan_deg = PAN_MAX_DEG
                self._sens_pan = -1.0
            elif self.pan_deg <= PAN_MIN_DEG:
                self.pan_deg = PAN_MIN_DEG
                self._sens_pan = 1.0

            self.moteurs.positionner_angles(self.pan_deg, self.tilt_deg)

        # 2. Acquisition radar réel OU simulation cibles + trames 30 octets si radar débranché
        if self.radar.connecte:
            liaison_ok, trame_recue = self.radar.lire_derniere_trame()
            if not liaison_ok:
                for c in self.cibles:
                    c.initialiser_aleatoire()
            elif trame_recue is not None:
                self.derniere_trame = trame_recue
                mesures = LD2450Protocole.decoder_trame(trame_recue)
                for idx, cible in enumerate(self.cibles):
                    cible.mettre_a_jour_depuis_radar_reel(
                        mesures[idx], self.pan_deg, self.tilt_deg, self.inverser_x, self.inverser_pan
                    )
        else:
            mesures_locales: list[dict | None] = []
            for cible in self.cibles:
                if self.cibles_mobiles:
                    cible.avancer_simulation(dt)
                mesure = cible.projeter_dans_cone_radar(
                    self.pan_deg, self.tilt_deg, self.inverser_x, self.inverser_pan
                )
                mesures_locales.append(mesure)
            self.derniere_trame = LD2450Protocole.encoder_trame(mesures_locales)

        # 3. Mise à jour visuelle
        self.dessiner()
        if self.fenetre_coordonnees is not None and self.fenetre_coordonnees.winfo_exists():
            self.fenetre_coordonnees.actualiser(self.derniere_trame, self.pan_deg, self.tilt_deg)

        self.fenetre.after(PERIODE_BOUCLE_MS, self._boucle_principale)

    # ==========================================================================
    # Rendu graphique du pupitre principal
    # ==========================================================================
    def dessiner(self):
        self.canvas.delete("all")
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        if w < 20 or h < 20:
            return

        t = self.theme
        self.canvas.configure(bg=t["fond"])
        e = facteur_echelle(w, h, REF_RADAR)

        # Bandeau supérieur : État matériel (dimensionné sur mesure) + Boutons
        h_barre = max(34.0, 38 * e)
        self._dessiner_barre_superieure(w, h_barre, e)

        # Bandeau inférieur : Trame brute de 30 octets colorée
        h_trame = max(34.0, 38 * e)
        self._dessiner_bandeau_trame(0, h - h_trame, w, h, e)

        # Zone centrale : Radar 360° + cône 120° (gauche) / Panneau mesures (droite)
        y_haut = h_barre
        y_bas = h - h_trame
        en_cote = (w / max(y_bas - y_haut, 1)) >= SEUIL_COTE
        split = w * (1 - PART_PANNEAU_COTE) if en_cote else y_haut + (y_bas - y_haut) * (1 - PART_PANNEAU_DESSOUS)

        zone_radar = (0, y_haut, split, y_bas) if en_cote else (0, y_haut, w, split)
        zone_panneau = (split, y_haut, w, y_bas) if en_cote else (0, split, w, y_bas)

        self._dessiner_radar(zone_radar, e)
        self._dessiner_panneau(zone_panneau, e, en_cote)

    def _dessiner_barre_superieure(self, w: float, h: float, e: float):
        t = self.theme
        self.canvas.create_rectangle(0, 0, w, h, fill=t["panneau"], outline=t["bordure"])

        pad = 6 * e
        x_cur = pad

        # Bouton thème (☀ / ☾) à l'extrême droite
        t_ico = max(20.0, h - 12 * e)
        x_droite = w - pad
        self.canvas.create_oval(
            x_droite - t_ico, (h - t_ico) / 2, x_droite, (h + t_ico) / 2,
            fill=t["fond"], outline=t["bordure"], tags="btn_theme"
        )
        self.canvas.create_text(
            x_droite - t_ico / 2, h / 2,
            text="☀" if self.mode_sombre else "☾",
            fill=t["titre"], font=police(9, e, True), tags="btn_theme"
        )
        x_droite -= t_ico + pad

        # Boutons d'action alignés à droite (🎲 Cibles uniquement si radar débranché)
        boutons: list[tuple[str, str, str]] = [
            ("🔍 Détecter", t["bouton"], "btn_detecter"),
        ]
        if not self.radar.connecte:
            boutons.append(("🎲 Cibles", t["bouton"], "btn_nouvelles_cibles"))
        boutons.extend(
            [
                ("⌖ Centrer", t["carte"], "btn_centrer"),
                (
                    "⚙ Moteur : AUTO" if self.mode_auto_moteur else "🕹 Moteur : MANUEL",
                    t["bouton_auto"] if self.mode_auto_moteur else t["bouton_manuel"],
                    "btn_mode_moteur",
                ),
            ]
        )

        # Mesure dynamique des boutons pour éviter tout débordement
        taille_btn = max(6, round(8 * e))
        f_btn = tkfont.Font(family="Arial", size=taille_btn, weight="bold")
        boutons_mesures: list[tuple[str, str, str, float]] = []
        total_boutons_w = 0.0
        for label, bg_btn, tag in boutons:
            larg = f_btn.measure(label) + 14 * e
            boutons_mesures.append((label, bg_btn, tag, larg))
            total_boutons_w += larg + pad * 0.8

        # Badge d'état système dimensionné exactement au texte et à l'espace disponible
        tout_reel = self.radar.connecte and self.moteurs.connecte
        bg_statut = t["ok_bg"] if tout_reel else t["warn_bg"]
        fg_statut = t["ok_fg"] if tout_reel else t["warn_fg"]

        espace_max_badge = max(90.0, w - total_boutons_w - t_ico - 4 * pad)
        texte_statut = f"● {self.libelle_mode_systeme}"
        taille_st = max(6, round(8 * e))
        f_st = tkfont.Font(family="Arial", size=taille_st, weight="bold")

        if f_st.measure(texte_statut) + 14 * e > espace_max_badge:
            texte_statut = texte_statut.split(" (")[0]
            while taille_st > 6 and f_st.measure(texte_statut) + 12 * e > espace_max_badge:
                taille_st -= 1
                f_st.configure(size=taille_st)

        w_badge = min(espace_max_badge, f_st.measure(texte_statut) + 14 * e)
        self.canvas.create_rectangle(
            x_cur, pad * 0.7, x_cur + w_badge, h - pad * 0.7,
            fill=bg_statut, outline=fg_statut
        )
        self.canvas.create_text(
            x_cur + 7 * e,
            h / 2,
            text=texte_statut,
            anchor="w",
            fill=fg_statut,
            font=("Arial", taille_st, "bold"),
        )

        # Placement des boutons de droite à gauche
        for label, bg_btn, tag, larg in boutons_mesures:
            if x_droite - larg < x_cur + w_badge + pad * 0.5:
                break
            fg_btn = t["titre"] if bg_btn == t["carte"] else "white"
            self.canvas.create_rectangle(
                x_droite - larg, pad * 0.7, x_droite, h - pad * 0.7,
                fill=bg_btn, outline=t["bordure"], tags=tag
            )
            self.canvas.create_text(
                x_droite - larg / 2, h / 2,
                text=label, fill=fg_btn, font=("Arial", taille_btn, "bold"), tags=tag
            )
            x_droite -= larg + pad * 0.8

    def _dessiner_bandeau_trame(self, x0: float, y0: float, x1: float, y1: float, e: float):
        """Affiche les 30 octets hexadécimaux de la trame active (en-tête, 3 cibles, fin)."""
        t = self.theme
        self.canvas.create_rectangle(x0, y0, x1, y1, fill=t["panneau"], outline=t["bordure"])

        marge_g = 10 * e
        self.canvas.create_text(
            marge_g, (y0 + y1) / 2, text="TRAME 30B :", anchor="w",
            fill=t["traits"], font=police(8, e, True)
        )

        x_debut = marge_g + max(72.0, 82 * e)
        largeur_dispo = max(x1 - x_debut - 10 * e, 120.0)
        pas = largeur_dispo / TAILLE_TRAME
        box_w = max(8.0, pas - 2.0)
        box_h = max(14.0, (y1 - y0) - 10 * e)
        cy = (y0 + y1) / 2

        for idx, octet in enumerate(self.derniere_trame):
            bx = x_debut + idx * pas
            if idx < 4:
                bg_oct = t["octet_entete"]
            elif idx >= 28:
                bg_oct = t["octet_fin"]
            else:
                num_c = (idx - 4) // 8
                bloc = self.derniere_trame[4 + num_c * 8 : 4 + (num_c + 1) * 8]
                bg_oct = t["octet_vide"] if bloc == b"\x00" * 8 else COULEURS_CIBLES[num_c]

            self.canvas.create_rectangle(
                bx, cy - box_h / 2, bx + box_w, cy + box_h / 2, fill=bg_oct, outline=""
            )
            self.canvas.create_text(
                bx + box_w / 2, cy, text=f"{octet:02X}", fill="white",
                font=("Consolas", max(6, round(7 * e)), "bold")
            )

    @staticmethod
    def _point_polaire(cx: float, cy: float, rayon: float, azimut_deg: float) -> tuple[float, float]:
        """0° = Nord (haut, +Y), +90° = Est (droite, +X), -90° = Ouest (gauche, -X)."""
        rad = math.radians(azimut_deg)
        return cx + rayon * math.sin(rad), cy - rayon * math.cos(rad)

    def _dessiner_radar(self, zone: tuple[float, float, float, float], e: float):
        t = self.theme
        x0, y0, x1, y1 = zone
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2

        marge_ext = max(26.0, 34 * e)
        rayon = max(min(x1 - x0, y1 - y0) / 2 - marge_ext, 15.0)
        trait = epaisseur(e)

        pan_affiche = -self.pan_deg if self.inverser_pan else self.pan_deg

        # 1. Cône de détection actif de 120° (±60° autour de pan_affiche)
        start_tk = (90.0 - pan_affiche) - DEMI_CONE_H_DEG
        self.canvas.create_arc(
            cx - rayon, cy - rayon, cx + rayon, cy + rayon,
            start=start_tk, extent=2 * DEMI_CONE_H_DEG,
            style="pieslice", fill=t["cone_fill"], outline=t["cone_bord"], width=trait
        )

        # Zone proche < 0,75 m dans le cône
        r_min = rayon * (PORTEE_MIN_M / PORTEE_MAX_M)
        self.canvas.create_arc(
            cx - r_min, cy - r_min, cx + r_min, cy + r_min,
            start=start_tk, extent=2 * DEMI_CONE_H_DEG,
            style="pieslice", fill=t["zone_morte"], outline=t["cone_bord"], dash=(2, 2), width=1
        )

        # 2. Cercles de distance (1,5 m ; 3,0 m ; 4,5 m ; 6,0 m)
        for i in range(1, 5):
            r = rayon * i / 4.0
            self.canvas.create_oval(
                cx - r, cy - r, cx + r, cy + r,
                outline=t["traits"], width=trait if i == 4 else 1,
                dash=() if i == 4 else (3, 3)
            )
            lx, ly = self._point_polaire(cx, cy, r, 45.0)
            self.canvas.create_text(
                lx + 4 * e, ly - 4 * e, text=f"{PORTEE_MAX_M * i / 4.0:g}m",
                fill=t["traits"], font=police(7, e, True), anchor="sw"
            )

        # 3. Axes principaux + graduations angulaires
        self.canvas.create_line(cx - rayon, cy, cx + rayon, cy, fill=t["traits"], width=1, dash=(2, 3))
        self.canvas.create_line(cx, cy - rayon, cx, cy + rayon, fill=t["traits"], width=1, dash=(2, 3))

        rayon_etiq = rayon + max(12.0, 15 * e)
        for az in range(-150, 181, 30):
            tx, ty = self._point_polaire(cx, cy, rayon_etiq, float(az))
            lbl = "0° (Face)" if az == 0 else f"{az:+d}°"
            self.canvas.create_text(
                tx, ty, text=lbl, fill=t["graduations"],
                font=police(7, e, az in (-90, 0, 90))
            )

        # Axe central de visée du radar
        bx, by = self._point_polaire(cx, cy, rayon, pan_affiche)
        self.canvas.create_line(cx, cy, bx, by, fill=t["cone_bord"], width=trait, dash=(5, 3))

        # 4. Dessin des cibles détectées uniquement (si hors de portée : rien du tout)
        echelle_px = rayon / PORTEE_MAX_M
        r_cible = max(4.5, 6.5 * e)

        for c in self.cibles:
            if not c.detectee:
                continue

            if len(c.trace) >= 2:
                pts_ligne = []
                for tx_m, ty_m in c.trace:
                    pts_ligne.extend([cx + tx_m * echelle_px, cy - ty_m * echelle_px])
                self.canvas.create_line(*pts_ligne, fill=c.couleur, width=1.2)

            px = cx + clamp(c.x_m, -PORTEE_MAX_M, PORTEE_MAX_M) * echelle_px
            py = cy - clamp(c.y_m, -PORTEE_MAX_M, PORTEE_MAX_M) * echelle_px

            self.canvas.create_oval(
                px - r_cible * 1.5, py - r_cible * 1.5,
                px + r_cible * 1.5, py + r_cible * 1.5,
                outline=c.couleur, width=1.2
            )
            self.canvas.create_oval(
                px - r_cible, py - r_cible, px + r_cible, py + r_cible,
                fill=c.couleur, outline=t["contour"], width=trait
            )
            self.canvas.create_text(
                px + 8 * e, py - 6 * e,
                text=f"{c.id_cible} ({c.distance_3d:.2f}m)",
                anchor="sw", fill=c.couleur, font=police(7, e, True)
            )

        # Capteur au centre
        self.canvas.create_oval(cx - 4 * e, cy - 4 * e, cx + 4 * e, cy + 4 * e, fill=t["traits"], outline="")

    def _dessiner_panneau(self, zone: tuple[float, float, float, float], e: float, en_cote: bool):
        t = self.theme
        x0, y0, x1, y1 = zone
        m, p = 5 * e, 10 * e
        gauche, haut, droite, bas = x0 + m + p, y0 + m + p, x1 - m - p, y1 - m - p

        self.canvas.create_rectangle(
            x0 + m, y0 + m, x1 - m, y1 - m, fill=t["panneau"], outline=t["bordure"]
        )

        # En-tête tourelle : angles Pan / Tilt + aide clavier
        self.canvas.create_text(
            gauche, haut,
            text=f"Tourelle • Pan : {self.pan_deg:+5.1f}°  |  Tilt (manuel) : {self.tilt_deg:+5.1f}°",
            anchor="nw", fill=t["titre"], font=police(9, e, True)
        )

        aide_txt = (
            "Pan AUTO (-90/+90°) • Clavier bloqué • Tilt fixe"
            if self.mode_auto_moteur
            else "MANUEL : ←/→ Pan (-90/+90°) • ↑/↓ Tilt (-30/+30°)"
        )
        self.canvas.create_text(
            gauche, haut + 16 * e, text=aide_txt, anchor="nw",
            fill=t["graduations"] if self.mode_auto_moteur else t["bouton_manuel"],
            font=police(7, e, True)
        )

        # Options d'orientation (Inverser X / Inverser Pan) + Cibles mobiles (si simulation)
        y_opt = haut + 32 * e
        coche_x = "☑" if self.inverser_x else "☐"
        coche_pan = "☑" if self.inverser_pan else "☐"
        self.canvas.create_text(
            gauche, y_opt, text=f"{coche_x} Inverser X",
            anchor="nw", fill=t["texte"], font=police(7, e), tags="chk_inv_x"
        )
        self.canvas.create_text(
            gauche + 95 * e, y_opt, text=f"{coche_pan} Inverser Pan",
            anchor="nw", fill=t["texte"], font=police(7, e), tags="chk_inv_pan"
        )

        if not self.radar.connecte:
            y_mob = y_opt + 15 * e
            coche_m = "☑" if self.cibles_mobiles else "☐"
            self.canvas.create_text(
                gauche, y_mob, text=f"{coche_m} Cibles simulées mobiles",
                anchor="nw", fill=t["texte"], font=police(7, e), tags="chk_mobiles"
            )
            z_haut = y_mob + 17 * e
        else:
            z_haut = y_opt + 18 * e

        # Bouton d'ouverture de la fenêtre des coordonnées cartésiennes & plan vertical
        btn_h = max(26.0, 30 * e)
        btn_haut = bas - btn_h
        self.canvas.create_rectangle(
            gauche, btn_haut, droite, bas, fill=t["bouton"], outline="", tags="btn_coordonnees"
        )
        self.canvas.create_text(
            (gauche + droite) / 2, (btn_haut + bas) / 2,
            text="Coordonnées Cartésiennes & Plan Vertical",
            fill="white", font=police(8, e, True), tags="btn_coordonnees"
        )

        # Fiches synthétiques des 3 cibles (coordonnées affichées uniquement si détectées)
        z_bas = btn_haut - 8 * e
        n = len(self.cibles)
        for i, c in enumerate(self.cibles):
            bx = gauche if en_cote else gauche + i * (droite - gauche) / n
            by = z_haut + i * (z_bas - z_haut) / n if en_cote else z_haut

            statut_cible = "● Détectée" if c.detectee else "○ Hors portée"
            self.canvas.create_text(
                bx, by, text=f"{c.id_cible}  ({statut_cible})", anchor="nw",
                fill=c.couleur if c.detectee else t["secondaire"], font=police(8, e, True)
            )
            if c.detectee:
                lignes = [
                    f"X={c.x_m * 1000:+5.0f} mm | Y={c.y_m * 1000:+5.0f} mm | Z={c.z_m * 1000:+5.0f} mm",
                    f"Dist. 3D : {c.distance_3d:4.2f} m  |  Vit. : {c.vitesse_m_s:4.2f} m/s",
                ]
            else:
                lignes = [
                    "X=   —  mm | Y=   —  mm | Z=   —  mm",
                    "Dist. 3D :  —   m  |  Vit. :  —   m/s",
                ]
            for k, ligne in enumerate(lignes):
                self.canvas.create_text(
                    bx + 6 * e, by + (14 + 13 * k) * e, text=ligne, anchor="nw",
                    fill=t["texte"] if c.detectee else t["secondaire"],
                    font=("Consolas", max(6, round(7.2 * e)))
                )

    def _basculer_plein_ecran(self):
        self.plein_ecran = not self.plein_ecran
        self.fenetre.attributes("-fullscreen", self.plein_ecran)

    def _quitter_plein_ecran(self):
        if self.plein_ecran:
            self.plein_ecran = False
            self.fenetre.attributes("-fullscreen", False)

    def _fermer(self):
        self.radar.fermer()
        self.moteurs.fermer()
        self.fenetre.destroy()

    def lancer(self):
        self.fenetre.mainloop()


if __name__ == "__main__":
    InterfaceRadar().lancer()