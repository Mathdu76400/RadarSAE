"""Pupitre Tkinter optimisé et conforme aux datasheets Hi-Link HLK-LD2450 (V1.03) :
- Décodage binaire strict (30 octets Little-Endian, signe-amplitude bit 15 = 0x8000).
- Gestion du repère physique (Dos au radar = repère datasheet / Face au radar = Miroir X).
- Filtres temps réel débrayables pour la zone proche (< 0,75 m) et les échos statiques (V = 0).
- Rendu radar 2D bicouche (grille statique mise en cache + calque dynamique 10 Hz sans scintillement).
"""

from __future__ import annotations
from collections import deque
import datetime
import math
import struct
import sys
import time
import tkinter as tk
from tkinter import ttk

# ==============================================================================
# Constantes matérielles & Protocole série HLK-LD2450 (V1.03)
# ==============================================================================
BAUDRATES_SUPPORTES = ["256000", "115200"]
BAUDRATE_DEFAUT = 256000
ENTETE_TRAME = b"\xAA\xFF\x03\x00"
FIN_TRAME = b"\x55\xCC"
TAILLE_TRAME = 30
MASQUE_SIGNE = 0x8000

# Limites physiques issues du datasheet HLK-LD2450
PORTEE_MIN_M = 0.75          # Distance minimale spécifiée (0,75 m)
PORTEE_MAX_M = 6.00          # Portée nominale maximale (6,0 m)
ANGLE_MAX_DEG = 60.0         # Champ horizontal nominal (±60°)
DELAI_PERTE_SIGNAL_S = 1.0

# Commandes officielles de configuration (en-tête FD FC FB FA ... fin 04 03 02 01)
CMD_ENABLE_CONFIG = bytes.fromhex("FD FC FB FA 04 00 FF 00 01 00 04 03 02 01")
CMD_MULTI_TARGET = bytes.fromhex("FD FC FB FA 02 00 90 00 04 03 02 01")
CMD_QUERY_MODE = bytes.fromhex("FD FC FB FA 02 00 91 00 04 03 02 01")
CMD_READ_VERSION = bytes.fromhex("FD FC FB FA 02 00 A0 00 04 03 02 01")
CMD_END_CONFIG = bytes.fromhex("FD FC FB FA 02 00 FE 00 04 03 02 01")

PUCES_USB_TTL = {
    0x1A86: "WCH CH343/CH340",
    0x10C4: "CP210x",
    0x0403: "FTDI",
    0x067B: "PL2303",
}

# Trames de référence extraites des manuels officiels Hi-Link
TRAMES_EXEMPLES = [
    (
        "Datasheet V1.03 (X=-782 mm, Y=+1713 mm, V=-16 cm/s)",
        bytes.fromhex(
            "AA FF 03 00 "
            "0E 03 B1 86 10 00 40 01 "
            "00 00 00 00 00 00 00 00 "
            "00 00 00 00 00 00 00 00 "
            "55 CC"
        ),
    ),
    (
        "Manuel Sec.6 (X=+2750 mm, Y=+3655 mm, V=-17 cm/s)",
        bytes.fromhex(
            "AA FF 03 00 "
            "BE 8A 47 8E 11 00 68 01 "
            "00 00 00 00 00 00 00 00 "
            "00 00 00 00 00 00 00 00 "
            "55 CC"
        ),
    ),
    (
        "Scénario 3 cibles (dont 1 écho proche <0,75 m)",
        bytes.fromhex(
            "AA FF 03 00 "
            "00 00 B8 80 00 00 68 01 "   # C1 : X=0, Y=184 mm, V=0 (écho proche < 0,75 m)
            "0E 03 B1 86 10 00 68 01 "   # C2 : X=-782 mm, Y=1713 mm, V=-16 cm/s
            "BE 8A 47 8E 25 80 68 01 "   # C3 : X=+2750 mm, Y=3655 mm, V=+37 cm/s
            "55 CC"
        ),
    ),
]

COULEURS_CIBLES = ["#E63946", "#2A9D8F", "#F77F00"]

THEMES = {
    "dark": {
        "fond": "#0F172A",
        "panneau": "#1E293B",
        "carte": "#0F172A",
        "radar_fond": "#090E1A",
        "radar_grille": "#1E293B",
        "radar_mort": "#172033",
        "radar_axe": "#475569",
        "bordure": "#334155",
        "titre": "#F8FAFC",
        "texte": "#CBD5E1",
        "secondaire": "#94A3B8",
        "accent": "#38BDF8",
        "bouton": "#2563EB",
        "bouton_alt": "#0D9488",
        "bouton_scan": "#4F46E5",
        "bouton_multi": "#D97706",
        "bouton_stop": "#DC2626",
        "octet_entete": "#1D4ED8",
        "octet_fin": "#6D28D9",
        "octet_vide": "#334155",
        "ok_bg": "#052E16",
        "ok_fg": "#4ADE80",
        "warn_bg": "#451A03",
        "warn_fg": "#FBBF24",
    },
    "light": {
        "fond": "#F8FAFC",
        "panneau": "#FFFFFF",
        "carte": "#F1F5F9",
        "radar_fond": "#F8FAFC",
        "radar_grille": "#CBD5E1",
        "radar_mort": "#E2E8F0",
        "radar_axe": "#64748B",
        "bordure": "#CBD5E1",
        "titre": "#0F172A",
        "texte": "#334155",
        "secondaire": "#64748B",
        "accent": "#1F4E79",
        "bouton": "#1F4E79",
        "bouton_alt": "#0E7C7B",
        "bouton_scan": "#4338CA",
        "bouton_multi": "#B45309",
        "bouton_stop": "#DC2626",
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
# Couche Protocole & Port Série HLK-LD2450
# ==============================================================================
class LD2450Protocole:
    """Décodeur et constructeur de commandes conforme au protocole Hi-Link V1.03."""

    @staticmethod
    def decoder_signe_amplitude(val_16bits: int) -> int:
        """Bit 15 = 1 -> positif (+amplitude) ; Bit 15 = 0 -> négatif (-amplitude)."""
        amplitude = val_16bits & 0x7FFF
        return amplitude if (val_16bits & MASQUE_SIGNE) else -amplitude

    @classmethod
    def decoder_trame(cls, trame: bytes) -> list[dict | None]:
        """Décode les 3 emplacements cibles (8 octets chacun) d'une trame valide."""
        cibles: list[dict | None] = []
        for idx in range(3):
            debut = 4 + idx * 8
            bloc = trame[debut : debut + 8]
            if bloc == b"\x00" * 8:
                cibles.append(None)
                continue

            raw_x, raw_y, raw_vit, gate_mm = struct.unpack("<HHHH", bloc)
            x_mm = cls.decoder_signe_amplitude(raw_x)
            y_mm = cls.decoder_signe_amplitude(raw_y)
            vit_cm_s = cls.decoder_signe_amplitude(raw_vit)

            # Emplacement vide (0,0) ou derrière le plan d'antenne (Y <= 0)
            if (x_mm == 0 and y_mm == 0) or y_mm <= 0:
                cibles.append(None)
                continue

            dist_mm = math.hypot(x_mm, y_mm)
            dist_m = dist_mm / 1000.0
            angle_deg = math.degrees(math.atan2(x_mm, y_mm))

            cibles.append(
                {
                    "slot": idx + 1,
                    "x_mm": x_mm,
                    "y_mm": y_mm,
                    "vit_cm_s": vit_cm_s,
                    "gate_mm": gate_mm,
                    "dist_mm": dist_mm,
                    "dist_m": dist_m,
                    "angle_deg": angle_deg,
                    "zone_morte": dist_m < PORTEE_MIN_M,
                    "statique": vit_cm_s == 0,
                    "hors_cone": (dist_m > PORTEE_MAX_M) or (abs(angle_deg) > ANGLE_MAX_DEG),
                    "brut": f"X:{raw_x:04X} Y:{raw_y:04X} V:{raw_vit:04X} G:{gate_mm:04X}",
                }
            )
        return cibles

    @staticmethod
    def parser_version_firmware(ack: bytes) -> str | None:
        """Extrait la version firmware depuis la réponse ACK à la commande 0x00A0."""
        idx = ack.find(b"\xA0\x01\x00\x00")
        if idx == -1 or len(ack) < idx + 12:
            return None
        fw_type, major, minor = struct.unpack("<HHI", ack[idx + 4 : idx + 12])
        return f"V{major >> 8}.{major & 0xFF:02d}.{minor:08X} (type 0x{fw_type:04X})"


def lister_ports_serie() -> tuple[list[str], str | None]:
    """Détecte les ports série disponibles (Windows et Linux) en priorisant les puces USB-TTL."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return ["pyserial non installé"], (
            f"Bibliothèque 'pyserial' absente dans {sys.executable}. "
            f"Installe-la avec : pip install pyserial"
        )

    est_windows = sys.platform.startswith("win")
    ports_usb: list[str] = []
    ports_autres: list[str] = []

    for p in list_ports.comports():
        if not est_windows and p.device.startswith("/dev/ttyS") and (not p.hwid or p.hwid == "n/a"):
            continue
        desc = p.description if p.description and p.description != "n/a" else ""
        est_usb_ttl = False

        if p.vid in PUCES_USB_TTL:
            puce = PUCES_USB_TTL[p.vid]
            desc = f"{puce} - {desc}" if desc and puce not in desc else puce
            est_usb_ttl = True
        elif any(tag in desc.upper() for tag in ("CH343", "CH340", "CP210", "FTDI", "USB-SERIAL", "ACM")):
            est_usb_ttl = True

        libelle = f"{p.device} ({desc})" if desc else p.device
        (ports_usb if est_usb_ttl else ports_autres).append(libelle)

    tous = ports_usb + ports_autres
    return (tous, None) if tous else (["Aucun port détecté"], None)


def extraire_nom_port(selection: str) -> str:
    return selection.split(" (")[0].strip()


def ouvrir_liaison_serie(nom_port: str, baudrate: int):
    import serial

    ser = serial.Serial(
        port=nom_port,
        baudrate=baudrate,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.05,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
    )
    try:
        ser.dtr = False
        ser.rts = False
    except Exception:
        pass
    ser.reset_input_buffer()
    return ser


# ==============================================================================
# Interface Graphique Tkinter (Pupitre Verrouillé)
# ==============================================================================
class IHMTramesLD2450:
    """Pupitre fixe en 3 étapes pour le radar HLK-LD2450."""

    def __init__(self):
        self.mode_sombre = True
        self.plein_ecran = False
        self.lecture_continue = False
        self.compteur_trames = 0
        self.compteur_octets = 0
        self.compteurs_cibles = [0, 0, 0]
        self.index_exemple = 0
        self._dernier_temps_trame: float | None = None
        self._historique_temps: deque[float] = deque(maxlen=15)
        self._alerte_perte_affichee = False

        # Cache géométrique du canevas radar pour éviter tout redessin superflu
        self._geom_radar: tuple[float, float, float, int, int] = (0.0, 0.0, 0.0, 0, 0)
        self.historique_positions: list[deque[tuple[float, float]]] = [
            deque(maxlen=10),
            deque(maxlen=10),
            deque(maxlen=10),
        ]
        self.cibles_affichees: list[dict | None] = [None, None, None]

        self._serial = None
        self._tampon = bytearray()
        self._derniere_trame: bytes | None = None
        self._derniere_source = ""

        self.fenetre = tk.Tk()
        self.fenetre.title("Pupitre Radar HLK-LD2450 (24 GHz • Protocole V1.03)")
        self._configurer_fenetre()

        self.var_port = tk.StringVar()
        self.var_baudrate = tk.StringVar(value=str(BAUDRATE_DEFAUT))
        self.var_face_a_moi = tk.BooleanVar(value=True)
        self.var_filtre_proche = tk.BooleanVar(value=True)
        self.var_masquer_fixes = tk.BooleanVar(value=False)

        self._construire_interface()
        self._appliquer_theme()

        self.fenetre.after(120, self._demarrage_automatique)

        self.fenetre.bind("<F11>", lambda e: self._basculer_plein_ecran())
        self.fenetre.bind("<Escape>", lambda e: self._quitter_plein_ecran())
        self.fenetre.protocol("WM_DELETE_WINDOW", self._fermer)

    def _configurer_fenetre(self):
        ecran_w = self.fenetre.winfo_screenwidth()
        ecran_h = self.fenetre.winfo_screenheight()
        self.fenetre.minsize(min(880, ecran_w), min(550, ecran_h))

        largeur = min(1140, ecran_w)
        hauteur = min(700, ecran_h)
        pos_x = max(0, (ecran_w - largeur) // 2)
        pos_y = max(0, (ecran_h - hauteur) // 2)
        self.fenetre.geometry(f"{largeur}x{hauteur}+{pos_x}+{pos_y}")

    @property
    def theme(self) -> dict:
        return THEMES["dark" if self.mode_sombre else "light"]

    @property
    def baudrate_actif(self) -> int:
        try:
            return int(self.var_baudrate.get().strip())
        except ValueError:
            return BAUDRATE_DEFAUT

    # ==========================================================================
    # Construction de l'interface (géométrie strictement verrouillée)
    # ==========================================================================
    def _construire_interface(self):
        # --- Ligne 1 : Barre d'actions ---
        self.cadre_top = tk.Frame(self.fenetre, padx=10, pady=6)
        self.cadre_top.pack(side="top", fill="x")

        self.lbl_app = tk.Label(
            self.cadre_top, text="HLK-LD2450", font=("Arial", 11, "bold")
        )
        self.lbl_app.pack(side="left", padx=(0, 6))

        self.combo_port = ttk.Combobox(
            self.cadre_top, textvariable=self.var_port, width=20, state="readonly"
        )
        self.combo_port.pack(side="left", padx=(2, 1))
        self.combo_port.bind("<<ComboboxSelected>>", lambda e: self._on_changement_parametres())

        self.combo_baud = ttk.Combobox(
            self.cadre_top,
            textvariable=self.var_baudrate,
            values=BAUDRATES_SUPPORTES,
            width=7,
            state="readonly",
        )
        self.combo_baud.pack(side="left", padx=2)
        self.combo_baud.bind("<<ComboboxSelected>>", lambda e: self._on_changement_parametres())

        self.btn_refresh = tk.Button(
            self.cadre_top, text="↻", font=("Arial", 9, "bold"),
            relief="flat", padx=6, pady=2, cursor="hand2", command=self.actualiser_ports
        )
        self.btn_refresh.pack(side="left", padx=(1, 3))

        self.btn_detecter = tk.Button(
            self.cadre_top, text="🔍 Auto", font=("Arial", 8, "bold"),
            relief="flat", padx=7, pady=3, cursor="hand2", command=self.detecter_radar_action
        )
        self.btn_detecter.pack(side="left", padx=2)

        self.btn_multi = tk.Button(
            self.cadre_top, text="🎯 Mode 3 cibles", font=("Arial", 8, "bold"),
            relief="flat", padx=8, pady=3, cursor="hand2", command=self.activer_mode_multi_cibles
        )
        self.btn_multi.pack(side="left", padx=2)

        self.btn_lire_une = tk.Button(
            self.cadre_top, text="▶ 1 trame", font=("Arial", 8, "bold"),
            relief="flat", padx=7, pady=3, cursor="hand2", command=self.lire_une_trame_action
        )
        self.btn_lire_une.pack(side="left", padx=2)

        self.btn_continu = tk.Button(
            self.cadre_top, text="⟳ Temps réel", font=("Arial", 8, "bold"),
            relief="flat", padx=8, pady=3, cursor="hand2", command=self.basculer_lecture_continue
        )
        self.btn_continu.pack(side="left", padx=2)

        self.btn_exemple = tk.Button(
            self.cadre_top, text="★ Exemple", font=("Arial", 8, "bold"),
            relief="flat", padx=7, pady=3, cursor="hand2", command=self.charger_exemple
        )
        self.btn_exemple.pack(side="left", padx=2)

        self.btn_theme = tk.Button(
            self.cadre_top, text="☀ Clair", font=("Arial", 8, "bold"),
            relief="flat", padx=7, pady=3, cursor="hand2", command=self.basculer_theme
        )
        self.btn_theme.pack(side="right", padx=(4, 0))

        # --- Ligne 2 : Bandeau d'état sur 1 ligne fixe ---
        self.cadre_statut = tk.Frame(self.fenetre, padx=10, pady=4, highlightthickness=1)
        self.cadre_statut.pack(side="top", fill="x", padx=10, pady=(0, 6))

        self.lbl_statut = tk.Label(
            self.cadre_statut,
            text="● Initialisation et recherche du radar HLK-LD2450...",
            font=("Consolas", 8, "bold"),
            anchor="w",
            height=1,
        )
        self.lbl_statut.pack(side="left", fill="x", expand=True)

        # --- Conteneur principal ---
        self.corps = tk.Frame(self.fenetre, padx=10, pady=2)
        self.corps.pack(side="top", fill="both", expand=True)

        # ======================================================================
        # ÉTAPE 1 : Lecture de la trame
        # ======================================================================
        self.cadre_etape1 = tk.Frame(self.corps, padx=10, pady=5, highlightthickness=1)
        self.cadre_etape1.pack(side="top", fill="x", pady=(0, 5))

        self.lbl_t1 = tk.Label(
            self.cadre_etape1,
            text="ÉTAPE 1 • Acquisition série UART (256000 bauds • 8N1 • 10 Hz)",
            font=("Arial", 9, "bold"),
        )
        self.lbl_t1.pack(side="top", anchor="w")

        self.lbl_info_lecture = tk.Label(
            self.cadre_etape1,
            text="Source : —                            | Heure : --:--:--.--- | Trames : 00000 (0000000 octets) | En attente",
            font=("Consolas", 8),
            anchor="w",
            height=1,
        )
        self.lbl_info_lecture.pack(side="top", fill="x", pady=(2, 0))

        # ======================================================================
        # ÉTAPE 2 : Trame brute (30 octets en grille uniforme)
        # ======================================================================
        self.cadre_etape2 = tk.Frame(self.corps, padx=10, pady=5, highlightthickness=1)
        self.cadre_etape2.pack(side="top", fill="x", pady=(0, 5))

        entete_e2 = tk.Frame(self.cadre_etape2)
        entete_e2.pack(side="top", fill="x")
        self.entete_e2 = entete_e2

        self.lbl_t2 = tk.Label(
            entete_e2,
            text="ÉTAPE 2 • Trame brute reçue (30 octets hexadécimaux Little-Endian)",
            font=("Arial", 9, "bold"),
        )
        self.lbl_t2.pack(side="left")

        self.cadre_legende = tk.Frame(entete_e2)
        self.cadre_legende.pack(side="right")
        self.labels_legende: list[tuple[tk.Label, str]] = []
        for texte_leg, role in [
            ("En-tête", "entete"),
            ("Cible 1", "c1"),
            ("Cible 2", "c2"),
            ("Cible 3", "c3"),
            ("Fin", "fin"),
        ]:
            lbl = tk.Label(
                self.cadre_legende, text=f" {texte_leg} ", font=("Arial", 7, "bold"), fg="white"
            )
            lbl.pack(side="left", padx=2)
            self.labels_legende.append((lbl, role))

        self.cadre_octets = tk.Frame(self.cadre_etape2)
        self.cadre_octets.pack(side="top", fill="x", pady=(5, 2))

        self.labels_octets: list[tk.Label] = []
        for idx in range(TAILLE_TRAME):
            self.cadre_octets.columnconfigure(idx, weight=1, uniform="octet_col")
            pad_gauche = 6 if idx in (4, 12, 20, 28) else 1
            lbl_oct = tk.Label(
                self.cadre_octets, text="--", width=2, font=("Consolas", 8, "bold"),
                fg="white", pady=2, bg="#334155"
            )
            lbl_oct.grid(row=0, column=idx, padx=(pad_gauche, 1), pady=1, sticky="ew")
            self.labels_octets.append(lbl_oct)

        # ======================================================================
        # ÉTAPE 3 : Pupitre Radar 2D + 3 fiches à géométrie strictement verrouillée
        # ======================================================================
        self.cadre_etape3 = tk.Frame(self.corps, padx=10, pady=6, highlightthickness=1)
        self.cadre_etape3.pack(side="top", fill="both", expand=True, pady=(0, 4))

        entete_e3 = tk.Frame(self.cadre_etape3)
        entete_e3.pack(side="top", fill="x", pady=(0, 6))
        self.entete_e3 = entete_e3

        self.lbl_t3 = tk.Label(
            entete_e3,
            text="ÉTAPE 3 • Suivi spatial (0,75 m à 6 m • ±60°) et décodage V1.03",
            font=("Arial", 9, "bold"),
        )
        self.lbl_t3.pack(side="left")

        # Contrôles d'orientation et de filtrage réel dans l'en-tête de l'Étape 3
        self.lbl_compteur_actifs = tk.Label(
            entete_e3, text="Actives : 0 / 3", font=("Consolas", 8, "bold"), width=15, anchor="e"
        )
        self.lbl_compteur_actifs.pack(side="right")

        self.chk_masquer_fixes = tk.Checkbutton(
            entete_e3,
            text="Masquer fixes (V=0)",
            variable=self.var_masquer_fixes,
            font=("Arial", 8, "bold"),
            cursor="hand2",
            command=self._on_changement_filtres,
        )
        self.chk_masquer_fixes.pack(side="right", padx=(6, 8))

        self.chk_filtre_proche = tk.Checkbutton(
            entete_e3,
            text="Filtrer < 0,75 m (zone morte)",
            variable=self.var_filtre_proche,
            font=("Arial", 8, "bold"),
            cursor="hand2",
            command=self._on_changement_filtres,
        )
        self.chk_filtre_proche.pack(side="right", padx=(6, 4))

        self.chk_face_a_moi = tk.Checkbutton(
            entete_e3,
            text="Radar face à moi (Miroir X)",
            variable=self.var_face_a_moi,
            font=("Arial", 8, "bold"),
            cursor="hand2",
            command=self._on_changement_orientation,
        )
        self.chk_face_a_moi.pack(side="right", padx=(6, 4))

        # Grille principale verrouillée : 43 % radar à gauche / 57 % fiches à droite
        self.grille_etape3 = tk.Frame(self.cadre_etape3)
        self.grille_etape3.pack(side="top", fill="both", expand=True)
        self.grille_etape3.columnconfigure(0, weight=43, uniform="etape3_cols")
        self.grille_etape3.columnconfigure(1, weight=57, uniform="etape3_cols")
        self.grille_etape3.rowconfigure(0, weight=1)

        # --- Colonne gauche : Vue polaire Radar 2D ---
        self.cadre_radar = tk.Frame(self.grille_etape3, padx=4, pady=4, highlightthickness=1)
        self.cadre_radar.grid(row=0, column=0, sticky="nsew", padx=(0, 8))

        self.canvas_radar = tk.Canvas(self.cadre_radar, highlightthickness=0)
        self.canvas_radar.pack(fill="both", expand=True)
        self.canvas_radar.bind("<Configure>", self._on_resize_radar)

        # --- Colonne droite : 3 fiches à grille interne fixe ---
        self.col_fiches = tk.Frame(self.grille_etape3)
        self.col_fiches.grid(row=0, column=1, sticky="nsew")
        self.col_fiches.columnconfigure(0, weight=1)

        self.cartes_cibles: list[dict] = []
        for i in range(3):
            self.col_fiches.rowconfigure(i, weight=1, uniform="row_cible")

            carte = tk.Frame(self.col_fiches, padx=10, pady=6, highlightthickness=2)
            carte.grid(row=i, column=0, sticky="nsew", pady=(0 if i == 0 else 5, 0))
            carte.columnconfigure(0, weight=32, uniform=f"card_c_{i}")
            carte.columnconfigure(1, weight=34, uniform=f"card_c_{i}")
            carte.columnconfigure(2, weight=34, uniform=f"card_c_{i}")
            carte.rowconfigure(0, weight=0)
            carte.rowconfigure(1, weight=1)
            carte.rowconfigure(2, weight=1)
            carte.rowconfigure(3, weight=0)

            # Ligne 0 : En-tête fixe de la fiche
            entete_carte = tk.Frame(carte)
            entete_carte.grid(row=0, column=0, columnspan=3, sticky="ew", pady=(0, 3))

            lbl_nom = tk.Label(
                entete_carte, text=f"● Cible {i + 1}", font=("Arial", 10, "bold"),
                fg=COULEURS_CIBLES[i], width=9, anchor="w"
            )
            lbl_nom.pack(side="left")

            lbl_badge = tk.Label(
                entete_carte, text="Libre", font=("Consolas", 7, "bold"),
                width=14, pady=1, anchor="center"
            )
            lbl_badge.pack(side="left", padx=6)

            lbl_hits = tk.Label(
                entete_carte, text="Trames : 00000", font=("Consolas", 7, "bold"),
                width=15, anchor="w"
            )
            lbl_hits.pack(side="left", padx=4)

            lbl_brut = tk.Label(
                entete_carte, text="X:0000 Y:0000 V:0000 G:0000", font=("Consolas", 7),
                width=27, anchor="e"
            )
            lbl_brut.pack(side="right")

            # Ligne 1 : Coordonnée X, Distance radiale, Vitesse
            lbl_x = tk.Label(carte, text="X     :    —  mm", font=("Consolas", 9, "bold"), anchor="w")
            lbl_x.grid(row=1, column=0, sticky="w")

            lbl_dist = tk.Label(
                carte, text="Dist  :  —   m ( —  cm)", font=("Consolas", 9, "bold"), anchor="w"
            )
            lbl_dist.grid(row=1, column=1, sticky="w")

            lbl_vit = tk.Label(
                carte, text="Vit :    —  cm/s (  —  m/s)", font=("Consolas", 9, "bold"), anchor="w"
            )
            lbl_vit.grid(row=1, column=2, sticky="w")

            # Ligne 2 : Coordonnée Y, Angle azimut, Sens
            lbl_y = tk.Label(carte, text="Y     :    —  mm", font=("Consolas", 9), anchor="w")
            lbl_y.grid(row=2, column=0, sticky="w")

            lbl_angle = tk.Label(carte, text="Angle :    —  °", font=("Consolas", 9), anchor="w")
            lbl_angle.grid(row=2, column=1, sticky="w")

            lbl_sens = tk.Label(carte, text="Sens: En attente", font=("Consolas", 9), anchor="w")
            lbl_sens.grid(row=2, column=2, sticky="w")

            # Ligne 3 : Jauge visuelle de distance (0 à 6 m) + résolution gate FFT
            ligne_bas = tk.Frame(carte)
            ligne_bas.grid(row=3, column=0, columnspan=3, sticky="ew", pady=(3, 0))

            lbl_res = tk.Label(
                ligne_bas, text="Gate FFT :  —  mm", font=("Consolas", 7), width=17, anchor="e"
            )
            lbl_res.pack(side="right", padx=(8, 0))

            canvas_jauge = tk.Canvas(ligne_bas, height=10, highlightthickness=0)
            canvas_jauge.pack(side="left", fill="x", expand=True)
            canvas_jauge.bind(
                "<Configure>", lambda e, idx=i: self._dessiner_jauge_distance(idx)
            )

            self.cartes_cibles.append(
                {
                    "carte": carte,
                    "entete": entete_carte,
                    "ligne_bas": ligne_bas,
                    "nom": lbl_nom,
                    "badge": lbl_badge,
                    "hits": lbl_hits,
                    "brut": lbl_brut,
                    "x": lbl_x,
                    "y": lbl_y,
                    "dist": lbl_dist,
                    "angle": lbl_angle,
                    "vit": lbl_vit,
                    "sens": lbl_sens,
                    "res": lbl_res,
                    "jauge": canvas_jauge,
                }
            )

    def _on_resize_radar(self, event):
        if (event.width, event.height) != self._geom_radar[3:]:
            self._dessiner_grille_radar()
            self._dessiner_cibles_radar()

    def _on_changement_orientation(self):
        for hist in self.historique_positions:
            hist.clear()
        self._dessiner_grille_radar()
        if self._derniere_trame is not None:
            self._traiter_trame(
                self._derniere_trame, source=self._derniere_source, incrementer=False
            )
        else:
            self._dessiner_cibles_radar()

    def _on_changement_filtres(self):
        for hist in self.historique_positions:
            hist.clear()
        if self._derniere_trame is not None:
            self._traiter_trame(
                self._derniere_trame, source=self._derniere_source, incrementer=False
            )

    # ==========================================================================
    # Rendu radar 2D bicouche (grille statique cachée + calque cibles 10 Hz)
    # ==========================================================================
    def _dessiner_grille_radar(self):
        c = self.canvas_radar
        t = self.theme
        c.delete("grille")

        w = max(c.winfo_width(), 160)
        h = max(c.winfo_height(), 160)
        c.configure(bg=t["radar_fond"])

        marge_bas = 28
        marge_haut = 24
        marge_lat = 22
        cx = w / 2.0
        cy = h - marge_bas

        sin_60 = math.sin(math.radians(ANGLE_MAX_DEG))
        rayon_max = min((w - 2 * marge_lat) / (2.0 * sin_60), h - marge_bas - marge_haut)
        self._geom_radar = (cx, cy, rayon_max, w, h)
        if rayon_max <= 25:
            return

        # Secteur nominal (-60° à +60°)
        c.create_arc(
            cx - rayon_max,
            cy - rayon_max,
            cx + rayon_max,
            cy + rayon_max,
            start=90 - ANGLE_MAX_DEG,
            extent=2 * ANGLE_MAX_DEG,
            style="pieslice",
            fill=t["panneau"],
            outline=t["radar_axe"],
            width=1.5,
            tags="grille",
        )

        # Zone proche (< 0,75 m) grisée pour matérialiser la distance minimale du datasheet
        r_min = rayon_max * (PORTEE_MIN_M / PORTEE_MAX_M)
        c.create_arc(
            cx - r_min,
            cy - r_min,
            cx + r_min,
            cy + r_min,
            start=90 - ANGLE_MAX_DEG,
            extent=2 * ANGLE_MAX_DEG,
            style="pieslice",
            fill=t["radar_mort"],
            outline=t["radar_axe"],
            dash=(2, 2),
            width=1,
            tags="grille",
        )

        # Arcs de portée (1 m à 6 m)
        ang_bord = math.radians(ANGLE_MAX_DEG)
        for m in range(1, 7):
            r = rayon_max * (m / PORTEE_MAX_M)
            c.create_arc(
                cx - r,
                cy - r,
                cx + r,
                cy + r,
                start=90 - ANGLE_MAX_DEG,
                extent=2 * ANGLE_MAX_DEG,
                style="arc",
                outline=t["radar_grille"] if m < 6 else t["radar_axe"],
                dash=(3, 3) if m < 6 else (),
                width=1,
                tags="grille",
            )
            lx = cx + r * math.sin(ang_bord) + 4
            ly = cy - r * math.cos(ang_bord)
            c.create_text(
                lx, ly, text=f"{m}m", fill=t["secondaire"], font=("Consolas", 7),
                anchor="w", tags="grille"
            )

        # Rayons d'angle (-60°, -30°, 0°, +30°, +60°)
        for ang in (-60, -30, 0, 30, 60):
            rad = math.radians(ang)
            ex = cx + rayon_max * math.sin(rad)
            ey = cy - rayon_max * math.cos(rad)
            c.create_line(
                cx,
                cy,
                ex,
                ey,
                fill=t["radar_axe"] if ang == 0 else t["radar_grille"],
                dash=() if ang == 0 else (2, 3),
                tags="grille",
            )
            tx = cx + (rayon_max + 12) * math.sin(rad)
            ty = cy - (rayon_max + 12) * math.cos(rad)
            lbl_ang = "+Y (0°)" if ang == 0 else f"{ang:+d}°"
            c.create_text(
                tx,
                ty,
                text=lbl_ang,
                fill=t["secondaire"],
                font=("Consolas", 7, "bold" if ang == 0 else "normal"),
                tags="grille",
            )

        # Légendes d'axes physiques selon l'orientation du module
        demi_largeur = rayon_max * sin_60
        if self.var_face_a_moi.get():
            txt_gauche, txt_droite = "GAUCHE (Miroir)", "DROITE (Miroir)"
        else:
            txt_gauche, txt_droite = "GAUCHE (-X)", "DROITE (+X)"

        c.create_text(
            cx - demi_largeur, cy + 12, text=txt_gauche, fill=t["secondaire"],
            font=("Consolas", 7, "bold"), anchor="w", tags="grille"
        )
        c.create_text(
            cx + demi_largeur, cy + 12, text=txt_droite, fill=t["secondaire"],
            font=("Consolas", 7, "bold"), anchor="e", tags="grille"
        )
        c.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=t["accent"], outline="", tags="grille")
        c.create_text(
            cx, cy + 12, text="HLK-LD2450", fill=t["accent"],
            font=("Consolas", 7, "bold"), tags="grille"
        )

    def _dessiner_cibles_radar(self):
        c = self.canvas_radar
        t = self.theme
        c.delete("cibles")

        cx, cy, rayon_max, _, _ = self._geom_radar
        if rayon_max <= 25:
            return

        px_par_m = rayon_max / PORTEE_MAX_M
        for i in range(3):
            couleur = COULEURS_CIBLES[i]
            pts = list(self.historique_positions[i])
            if len(pts) >= 2:
                coords_ligne = []
                for xm, ym in pts:
                    coords_ligne.extend([cx + xm * px_par_m, cy - ym * px_par_m])
                c.create_line(*coords_ligne, fill=couleur, width=1.5, tags="cibles")

            cible = self.cibles_affichees[i]
            if cible is None or cible.get("masquee", False):
                continue

            r_affiche_m = min(cible["dist_m"], PORTEE_MAX_M)
            ang_affiche_rad = math.radians(
                max(-ANGLE_MAX_DEG, min(ANGLE_MAX_DEG, cible["angle_aff"]))
            )
            px = cx + (r_affiche_m * math.sin(ang_affiche_rad)) * px_par_m
            py = cy - (r_affiche_m * math.cos(ang_affiche_rad)) * px_par_m

            # Vecteur vitesse radiale (vers le capteur si V < 0, vers l'extérieur si V > 0)
            v_cm = cible["vit_cm_s"]
            if v_cm != 0:
                longueur_vec = max(12.0, min(32.0, abs(v_cm) * 0.35))
                sens_rad = 1.0 if v_cm > 0 else -1.0
                vx = px + sens_rad * longueur_vec * math.sin(ang_affiche_rad)
                vy = py - sens_rad * longueur_vec * math.cos(ang_affiche_rad)
                c.create_line(
                    px, py, vx, vy, fill=couleur, width=2, arrow=tk.LAST, tags="cibles"
                )

            c.create_oval(
                px - 8, py - 8, px + 8, py + 8, outline=couleur, width=1.5, tags="cibles"
            )
            c.create_oval(
                px - 4, py - 4, px + 4, py + 4, fill=couleur, outline="white", width=1, tags="cibles"
            )

            ancre_txt = "e" if px > cx + rayon_max * 0.35 else "w"
            decal_x = -10 if ancre_txt == "e" else 10
            c.create_text(
                px + decal_x,
                py - 8,
                text=f"C{i + 1} ({cible['dist_m']:.2f}m, {cible['angle_aff']:+.0f}°)",
                fill=t["titre"],
                font=("Consolas", 8, "bold"),
                anchor=ancre_txt,
                tags="cibles",
            )

    def _dessiner_jauge_distance(self, idx: int):
        jauge = self.cartes_cibles[idx]["jauge"]
        t = self.theme
        jauge.delete("all")

        w = max(jauge.winfo_width(), 60)
        h = max(jauge.winfo_height(), 10)
        jauge.configure(bg=t["carte"])

        # Barre de fond + zone morte 0..0,75 m
        jauge.create_rectangle(0, 2, w, h - 2, fill=t["bordure"], outline="")
        x_min = w * (PORTEE_MIN_M / PORTEE_MAX_M)
        jauge.create_rectangle(0, 2, x_min, h - 2, fill=t["radar_mort"], outline="")

        for m in range(1, 6):
            rx = w * (m / PORTEE_MAX_M)
            jauge.create_line(rx, 1, rx, h - 1, fill=t["carte"], width=1)

        cible = self.cibles_affichees[idx]
        if cible is not None and not cible.get("masquee", False):
            ratio = max(0.0, min(1.0, cible["dist_m"] / PORTEE_MAX_M))
            remplissage = max(6, w * ratio)
            jauge.create_rectangle(0, 2, remplissage, h - 2, fill=COULEURS_CIBLES[idx], outline="")

    # ==========================================================================
    # Commandes matérielles (Mode Multi-Cibles 0x0090 & Version Firmware 0x00A0)
    # ==========================================================================
    def _envoyer_commande_config(self, commande: bytes, attente_s: float = 0.06) -> bytes:
        if self._serial is None or not self._serial.is_open:
            return b""
        self._serial.reset_input_buffer()
        self._serial.write(commande)
        self._serial.flush()
        time.sleep(attente_s)
        rep = bytearray()
        fin = time.monotonic() + 0.12
        while time.monotonic() < fin:
            if self._serial.in_waiting > 0:
                rep.extend(self._serial.read(self._serial.in_waiting))
                if b"\xFD\xFC\xFB\xFA" in rep and b"\x04\x03\x02\x01" in rep:
                    break
            time.sleep(0.01)
        return bytes(rep)

    def activer_mode_multi_cibles(self):
        etait_en_continu = self.lecture_continue
        if etait_en_continu:
            self.lecture_continue = False

        ok, info = self._assurer_port_ouvert()
        if not ok:
            self._maj_statut(f"● {info}", alerte=True)
            return

        try:
            ack_open = self._envoyer_commande_config(CMD_ENABLE_CONFIG)
            ack_fw = self._envoyer_commande_config(CMD_READ_VERSION)
            ack_multi = self._envoyer_commande_config(CMD_MULTI_TARGET)
            ack_query = self._envoyer_commande_config(CMD_QUERY_MODE)
            ack_close = self._envoyer_commande_config(CMD_END_CONFIG)

            self._serial.reset_input_buffer()
            self._tampon.clear()

            fw_str = LD2450Protocole.parser_version_firmware(ack_fw)
            info_fw = f" • Firmware {fw_str}" if fw_str else ""
            multi_ok = b"\x90\x01\x00\x00" in ack_multi or b"\x91\x01\x00\x00\x02\x00" in ack_query

            if multi_ok and (b"\xFF\x01\x00\x00" in ack_open or b"\xFE\x01\x00\x00" in ack_close):
                self._maj_statut(
                    f"● Mode Multi-Cibles (3 cibles) confirmé sur {info}{info_fw}.",
                    alerte=False,
                )
            elif len(ack_open) == 0 and len(ack_multi) == 0:
                self._maj_statut(
                    f"● Aucun ACK sur {info} (vérifie Rx radar -> TXD). Le LD2450 suit 3 cibles par défaut.",
                    alerte=True,
                )
            else:
                self._maj_statut(
                    f"● Configuration multi-cibles envoyée sur {info}{info_fw}.",
                    alerte=False,
                )
        except Exception as err:
            self._maj_statut(f"● Erreur de configuration : {err}", alerte=True)
        finally:
            if etait_en_continu:
                self.basculer_lecture_continue(forcer_activation=True)

    # ==========================================================================
    # Acquisition série et détection automatique
    # ==========================================================================
    def _demarrage_automatique(self):
        ports, err_pyserial = lister_ports_serie()
        self.combo_port["values"] = ports

        if err_pyserial or ports[0] == "Aucun port détecté":
            self.var_port.set(ports[0])
            self.charger_exemple(maj_statut=False)
            msg = err_pyserial or "Aucun adaptateur USB-TTL détecté (mode démonstration actif)."
            self._maj_statut(f"● {msg}", alerte=True)
            return

        trouve = self._sonder_ports(ports)
        if trouve:
            libelle, baud, trame = trouve
            self.var_port.set(libelle)
            self.var_baudrate.set(str(baud))
            self._traiter_trame(trame, source=f"{extraire_nom_port(libelle)} ({baud} bauds)")
            self.basculer_lecture_continue(forcer_activation=True)
            return

        self.var_port.set(ports[0])
        self.basculer_lecture_continue(forcer_activation=True)

    def actualiser_ports(self):
        ports, err_pyserial = lister_ports_serie()
        self.combo_port["values"] = ports
        self.var_port.set(ports[0])

        if err_pyserial:
            self._maj_statut(f"● Erreur : {err_pyserial}", alerte=True)
        elif ports[0] == "Aucun port détecté":
            self._maj_statut("● Aucun port USB-TTL détecté.", alerte=True)
        else:
            self._maj_statut(f"● Port sélectionné : {ports[0]}", alerte=False)

    def _on_changement_parametres(self):
        self._fermer_port()
        self._tampon.clear()
        self._historique_temps.clear()
        for hist in self.historique_positions:
            hist.clear()
        if self.lecture_continue:
            self.basculer_lecture_continue(forcer_activation=True)

    def _assurer_port_ouvert(self) -> tuple[bool, str]:
        selection = self.var_port.get().strip()
        if not selection or selection in ("Aucun port détecté", "pyserial non installé"):
            return False, "Aucun port série valide sélectionné."

        port_demande = extraire_nom_port(selection)
        baud_demande = self.baudrate_actif

        if (
            self._serial is not None
            and self._serial.is_open
            and self._serial.port == port_demande
            and self._serial.baudrate == baud_demande
        ):
            return True, port_demande

        self._fermer_port()
        try:
            self._serial = ouvrir_liaison_serie(port_demande, baud_demande)
            self._tampon.clear()
            self.compteur_octets = 0
            return True, port_demande
        except Exception as err:
            self._serial = None
            return False, f"Impossible d'ouvrir {port_demande} ({baud_demande} bauds) : {err}"

    def _fermer_port(self):
        if self._serial is not None:
            try:
                if self._serial.is_open:
                    self._serial.close()
            except Exception:
                pass
            self._serial = None

    def _extraire_trames_tampon(self) -> list[bytes]:
        trames: list[bytes] = []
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
                trames.append(bytes(self._tampon[:TAILLE_TRAME]))
                del self._tampon[:TAILLE_TRAME]
            else:
                del self._tampon[0]
        return trames

    def _sonder_ports(self, ports: list[str]) -> tuple[str, int, bytes] | None:
        for libelle in ports:
            nom_port = extraire_nom_port(libelle)
            for baud_str in BAUDRATES_SUPPORTES:
                baud = int(baud_str)
                try:
                    ser = ouvrir_liaison_serie(nom_port, baud)
                    tampon_scan = bytearray()
                    fin_ecoute = time.monotonic() + 0.25
                    try:
                        while time.monotonic() < fin_ecoute:
                            donnees = ser.read(ser.in_waiting or 1)
                            if donnees:
                                tampon_scan.extend(donnees)
                                idx = tampon_scan.find(ENTETE_TRAME)
                                if idx != -1 and len(tampon_scan) - idx >= TAILLE_TRAME:
                                    candidate = bytes(tampon_scan[idx : idx + TAILLE_TRAME])
                                    if candidate.endswith(FIN_TRAME):
                                        return libelle, baud, candidate
                    finally:
                        ser.close()
                except Exception:
                    continue
        return None

    def detecter_radar_action(self):
        if self.lecture_continue:
            self.basculer_lecture_continue(forcer_activation=False)
        self._fermer_port()

        ports, err_pyserial = lister_ports_serie()
        self.combo_port["values"] = ports
        if err_pyserial or ports[0] == "Aucun port détecté":
            self.var_port.set(ports[0])
            self._maj_statut(f"● {err_pyserial or 'Aucun port série détecté.'}", alerte=True)
            return

        trouve = self._sonder_ports(ports)
        if trouve:
            libelle, baud, trame = trouve
            self.var_port.set(libelle)
            self.var_baudrate.set(str(baud))
            for hist in self.historique_positions:
                hist.clear()
            self._traiter_trame(trame, source=f"{extraire_nom_port(libelle)} ({baud} bauds)")
            self.basculer_lecture_continue(forcer_activation=True)
        else:
            self.var_port.set(ports[0])
            self._maj_statut(
                f"● Carte {ports[0]} détectée, mais aucune trame AA FF 03 00 reçue.",
                alerte=True,
            )

    def lire_une_trame_action(self):
        if self.lecture_continue:
            self.basculer_lecture_continue(forcer_activation=False)

        ok, info = self._assurer_port_ouvert()
        if not ok:
            self._maj_statut(f"● {info}", alerte=True)
            return

        self._serial.reset_input_buffer()
        self._tampon.clear()

        octets_recus = 0
        limite = time.monotonic() + 0.35
        while time.monotonic() < limite:
            donnees = self._serial.read(self._serial.in_waiting or 1)
            if donnees:
                octets_recus += len(donnees)
                self.compteur_octets += len(donnees)
                self._tampon.extend(donnees)
                trames = self._extraire_trames_tampon()
                if trames:
                    derniere = trames[-1]
                    self._traiter_trame(
                        derniere, source=f"{info} ({self.baudrate_actif} bauds)"
                    )
                    nb_actives = sum(
                        1 for c in self.cibles_affichees if c is not None and not c.get("masquee")
                    )
                    self._maj_statut(
                        f"● Radar HLK-LD2450 connecté sur {info} ({self.baudrate_actif} bauds) — {nb_actives}/3 cible(s)",
                        alerte=False,
                    )
                    return

        if octets_recus == 0:
            self._maj_statut(
                f"● Port {info} ouvert ({self.baudrate_actif} bauds), mais 0 octet reçu du radar.",
                alerte=True,
            )
        else:
            self._maj_statut(
                f"● {octets_recus} octets reçus sur {info} sans en-tête valide — essaie l'autre baudrate.",
                alerte=True,
            )

    def basculer_lecture_continue(self, forcer_activation: bool | None = None):
        nouvel_etat = (not self.lecture_continue) if forcer_activation is None else forcer_activation
        self.lecture_continue = nouvel_etat
        t = self.theme

        if self.lecture_continue:
            ok, info = self._assurer_port_ouvert()
            if not ok:
                self.lecture_continue = False
                self.btn_continu.configure(text="⟳ Temps réel", bg=t["bouton_alt"])
                self._maj_statut(f"● {info}", alerte=True)
                return
            self._dernier_temps_trame = time.monotonic()
            self._historique_temps.clear()
            self._alerte_perte_affichee = False
            self.btn_continu.configure(text="■ Arrêter", bg=t["bouton_stop"])
            self._maj_statut(
                f"● Acquisition temps réel active sur {info} ({self.baudrate_actif} bauds)...",
                alerte=False,
            )
            self._boucle_temps_reel()
        else:
            self.btn_continu.configure(text="⟳ Temps réel", bg=t["bouton_alt"])
            self._maj_statut("● Lecture temps réel en pause", alerte=True)

    def _boucle_temps_reel(self):
        if not self.lecture_continue or self._serial is None:
            return
        try:
            maintenant = time.monotonic()
            if self._serial.in_waiting > 0:
                donnees = self._serial.read(self._serial.in_waiting)
                self.compteur_octets += len(donnees)
                self._tampon.extend(donnees)
                trames = self._extraire_trames_tampon()

                if trames:
                    for _ in trames:
                        self._historique_temps.append(maintenant)
                    self._dernier_temps_trame = maintenant
                    self._alerte_perte_affichee = False

                    derniere = trames[-1]
                    cadence = self._calculer_cadence_hz()
                    self._traiter_trame(
                        derniere,
                        source=f"{self._serial.port} ({self._serial.baudrate} bauds • {cadence:4.1f} Hz)",
                    )
                    nb_actives = sum(
                        1 for c in self.cibles_affichees if c is not None and not c.get("masquee")
                    )
                    self._maj_statut(
                        f"● Radar HLK-LD2450 actif sur {self._serial.port} "
                        f"({self._serial.baudrate} bauds • {cadence:4.1f} Hz) — {nb_actives}/3 cible(s)",
                        alerte=False,
                    )
                elif self.compteur_trames == 0 and self.compteur_octets >= 60:
                    self._maj_statut(
                        f"● Flux reçu sur {self._serial.port} sans en-tête AA FF 03 00 — change le baudrate.",
                        alerte=True,
                    )
            elif (
                self._dernier_temps_trame is not None
                and (maintenant - self._dernier_temps_trame) > DELAI_PERTE_SIGNAL_S
                and not self._alerte_perte_affichee
            ):
                self._alerte_perte_affichee = True
                self._maj_statut(
                    f"● Port {self._serial.port} ouvert, en attente de trames du radar...",
                    alerte=True,
                )
        except Exception as err:
            self.lecture_continue = False
            self.btn_continu.configure(text="⟳ Temps réel", bg=self.theme["bouton_alt"])
            self._maj_statut(f"● Connexion série perdue : {err}", alerte=True)
            return

        self.fenetre.after(25, self._boucle_temps_reel)

    def _calculer_cadence_hz(self) -> float:
        if len(self._historique_temps) < 2:
            return 0.0
        duree = self._historique_temps[-1] - self._historique_temps[0]
        return ((len(self._historique_temps) - 1) / duree) if duree > 0 else 0.0

    def charger_exemple(self, maj_statut: bool = True):
        if self.lecture_continue:
            self.basculer_lecture_continue(forcer_activation=False)
        for hist in self.historique_positions:
            hist.clear()
        nom_ex, trame = TRAMES_EXEMPLES[self.index_exemple]
        self.index_exemple = (self.index_exemple + 1) % len(TRAMES_EXEMPLES)
        if maj_statut:
            self._maj_statut("● Mode démonstration (trame officielle datasheet)", alerte=True)
        self._traiter_trame(trame, source=nom_ex)

    # ==========================================================================
    # Mise à jour visuelle cohérente des 3 étapes
    # ==========================================================================
    def _traiter_trame(self, trame: bytes, source: str, incrementer: bool = True):
        self._derniere_trame = trame
        self._derniere_source = source
        if incrementer:
            self.compteur_trames += 1
        heure = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]

        verdict = "Valide" if (trame.startswith(ENTETE_TRAME) and trame.endswith(FIN_TRAME)) else "Invalide"
        self.lbl_info_lecture.config(
            text=(
                f"Source : {source:<28} | Heure : {heure} | "
                f"Trames : {self.compteur_trames:05d} ({self.compteur_octets:07d} octets) | {verdict}"
            )
        )

        for idx, octet in enumerate(trame):
            self.labels_octets[idx].config(
                text=f"{octet:02X}",
                bg=self._couleur_octet(idx, trame),
            )

        t = self.theme
        signe_x = -1 if self.var_face_a_moi.get() else 1
        filtrer_proche = self.var_filtre_proche.get()
        masquer_fixes = self.var_masquer_fixes.get()

        cibles_decodees = LD2450Protocole.decoder_trame(trame)
        preparees: list[dict | None] = []
        nb_visibles = 0

        for i, info in enumerate(cibles_decodees):
            ui = self.cartes_cibles[i]
            if info is None:
                self.historique_positions[i].clear()
                preparees.append(None)
                ui["badge"].config(text="Libre", bg=t["bordure"], fg=t["secondaire"])
                ui["hits"].config(text=f"Trames : {self.compteurs_cibles[i]:05d}", fg=t["secondaire"])
                ui["brut"].config(text="X:0000 Y:0000 V:0000 G:0000", fg=t["secondaire"])
                ui["x"].config(text="X     :    —  mm", fg=t["secondaire"])
                ui["y"].config(text="Y     :    —  mm", fg=t["secondaire"])
                ui["dist"].config(text="Dist  :  —   m ( —  cm)", fg=t["secondaire"])
                ui["angle"].config(text="Angle :    —  °", fg=t["secondaire"])
                ui["vit"].config(text="Vit :    —  cm/s (  —  m/s)", fg=t["secondaire"])
                ui["sens"].config(text="Sens: En attente", fg=t["secondaire"])
                ui["res"].config(text="Gate FFT :  —  mm", fg=t["secondaire"])
                continue

            x_aff = info["x_mm"] * signe_x
            angle_aff = math.degrees(math.atan2(x_aff, info["y_mm"]))
            masquee = (filtrer_proche and info["zone_morte"]) or (masquer_fixes and info["statique"])

            enrichie = dict(info)
            enrichie["x_aff"] = x_aff
            enrichie["angle_aff"] = angle_aff
            enrichie["masquee"] = masquee
            preparees.append(enrichie)

            if masquee:
                self.historique_positions[i].clear()
                raison = "Filtrée <0,75m" if info["zone_morte"] else "Filtrée V=0"
                badge_bg = t["bordure"]
                badge_fg = t["secondaire"]
                txt_fg = t["secondaire"]
            else:
                nb_visibles += 1
                if incrementer:
                    self.compteurs_cibles[i] += 1
                    r_m = min(info["dist_m"], PORTEE_MAX_M)
                    ang_r = math.radians(max(-ANGLE_MAX_DEG, min(ANGLE_MAX_DEG, angle_aff)))
                    self.historique_positions[i].append(
                        (r_m * math.sin(ang_r), r_m * math.cos(ang_r))
                    )
                raison = "Hors cône" if info["hors_cone"] else ("Zone <0,75m" if info["zone_morte"] else "Détectée")
                badge_bg = COULEURS_CIBLES[i]
                badge_fg = "white"
                txt_fg = t["titre"]

            dist_m = info["dist_m"]
            dist_cm = int(round(info["dist_mm"] / 10.0))
            v_cm = info["vit_cm_s"]
            sens = "Immobile" if v_cm == 0 else ("Rapprochement" if v_cm < 0 else "Éloignement")

            ui["badge"].config(text=raison, bg=badge_bg, fg=badge_fg)
            ui["hits"].config(text=f"Trames : {self.compteurs_cibles[i]:05d}", fg=t["texte"])
            ui["brut"].config(text=info["brut"], fg=t["secondaire"])
            ui["x"].config(text=f"X     : {x_aff:+5d} mm", fg=txt_fg)
            ui["y"].config(text=f"Y     : {info['y_mm']:+5d} mm", fg=t["texte"] if not masquee else t["secondaire"])
            ui["dist"].config(text=f"Dist  : {dist_m:4.2f} m ({dist_cm:3d} cm)", fg=txt_fg)
            ui["angle"].config(text=f"Angle : {angle_aff:+5.1f} °", fg=t["texte"] if not masquee else t["secondaire"])
            ui["vit"].config(text=f"Vit : {v_cm:+4d} cm/s ({v_cm / 100.0:+5.2f} m/s)", fg=txt_fg)
            ui["sens"].config(text=f"Sens: {sens:<13}", fg=t["texte"] if not masquee else t["secondaire"])
            ui["res"].config(text=f"Gate FFT : {info['gate_mm']:3d} mm", fg=t["secondaire"])

        self.cibles_affichees = preparees
        self.lbl_compteur_actifs.config(text=f"Actives : {nb_visibles} / 3")

        for i in range(3):
            self._dessiner_jauge_distance(i)
        self._dessiner_cibles_radar()

    def _couleur_octet(self, idx: int, trame: bytes) -> str:
        t = self.theme
        if idx < 4:
            return t["octet_entete"]
        if idx >= 28:
            return t["octet_fin"]
        num_cible = (idx - 4) // 8
        bloc = trame[4 + num_cible * 8 : 4 + (num_cible + 1) * 8]
        return t["octet_vide"] if bloc == b"\x00" * 8 else COULEURS_CIBLES[num_cible]

    def _maj_statut(self, texte: str, alerte: bool):
        t = self.theme
        bg = t["warn_bg"] if alerte else t["ok_bg"]
        fg = t["warn_fg"] if alerte else t["ok_fg"]
        self.cadre_statut.configure(bg=bg, highlightbackground=fg)
        self.lbl_statut.configure(text=texte, bg=bg, fg=fg)

    # ==========================================================================
    # Thèmes et plein écran
    # ==========================================================================
    def basculer_theme(self):
        self.mode_sombre = not self.mode_sombre
        self._appliquer_theme()
        if self._derniere_trame is not None:
            self._traiter_trame(
                self._derniere_trame, source=self._derniere_source, incrementer=False
            )

    def _appliquer_theme(self):
        t = self.theme
        self.fenetre.configure(bg=t["fond"])
        self.cadre_top.configure(bg=t["fond"])
        self.corps.configure(bg=t["fond"])
        self.lbl_app.configure(bg=t["fond"], fg=t["titre"])

        self.btn_refresh.configure(bg=t["panneau"], fg=t["titre"])
        self.btn_detecter.configure(bg=t["bouton_scan"], fg="white")
        self.btn_multi.configure(bg=t["bouton_multi"], fg="white")
        self.btn_lire_une.configure(bg=t["bouton"], fg="white")
        self.btn_continu.configure(
            bg=t["bouton_stop"] if self.lecture_continue else t["bouton_alt"], fg="white"
        )
        self.btn_exemple.configure(bg=t["panneau"], fg=t["titre"])
        self.btn_theme.configure(
            text="☀ Clair" if self.mode_sombre else "☾ Sombre",
            bg=t["panneau"],
            fg=t["titre"],
        )

        alerte_courante = self.lbl_statut.cget("fg") in (
            THEMES["dark"]["warn_fg"],
            THEMES["light"]["warn_fg"],
        )
        self._maj_statut(self.lbl_statut.cget("text"), alerte=alerte_courante)

        for panneau in (self.cadre_etape1, self.cadre_etape2, self.cadre_etape3):
            panneau.configure(bg=t["panneau"], highlightbackground=t["bordure"])

        self.entete_e2.configure(bg=t["panneau"])
        self.cadre_legende.configure(bg=t["panneau"])
        self.cadre_octets.configure(bg=t["panneau"])
        self.entete_e3.configure(bg=t["panneau"])
        self.grille_etape3.configure(bg=t["panneau"])
        self.col_fiches.configure(bg=t["panneau"])
        self.cadre_radar.configure(bg=t["radar_fond"], highlightbackground=t["bordure"])

        for chk in (self.chk_face_a_moi, self.chk_filtre_proche, self.chk_masquer_fixes):
            chk.configure(
                bg=t["panneau"],
                fg=t["titre"],
                selectcolor=t["carte"],
                activebackground=t["panneau"],
                activeforeground=t["titre"],
            )

        for lbl in (self.lbl_t1, self.lbl_t2, self.lbl_t3):
            lbl.configure(bg=t["panneau"], fg=t["accent"])
        self.lbl_info_lecture.configure(bg=t["panneau"], fg=t["texte"])
        self.lbl_compteur_actifs.configure(bg=t["panneau"], fg=t["titre"])

        couleurs_leg = {
            "entete": t["octet_entete"],
            "c1": COULEURS_CIBLES[0],
            "c2": COULEURS_CIBLES[1],
            "c3": COULEURS_CIBLES[2],
            "fin": t["octet_fin"],
        }
        for lbl, role in self.labels_legende:
            lbl.configure(bg=couleurs_leg[role])

        for i, ui in enumerate(self.cartes_cibles):
            ui["carte"].configure(bg=t["carte"], highlightbackground=COULEURS_CIBLES[i])
            for conteneur in ("entete", "ligne_bas"):
                ui[conteneur].configure(bg=t["carte"])
            ui["nom"].configure(bg=t["carte"])
            for cle in ("hits", "brut", "x", "y", "dist", "angle", "vit", "sens", "res"):
                ui[cle].configure(bg=t["carte"])
            self._dessiner_jauge_distance(i)

        self._dessiner_grille_radar()
        self._dessiner_cibles_radar()

    def _basculer_plein_ecran(self):
        self.plein_ecran = not self.plein_ecran
        self.fenetre.attributes("-fullscreen", self.plein_ecran)

    def _quitter_plein_ecran(self):
        if self.plein_ecran:
            self.plein_ecran = False
            self.fenetre.attributes("-fullscreen", False)

    def _fermer(self):
        self.lecture_continue = False
        self._fermer_port()
        self.fenetre.destroy()

    def lancer(self):
        self.fenetre.mainloop()


if __name__ == "__main__":
    IHMTramesLD2450().lancer()