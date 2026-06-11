# ================================================================
#  OPD Acquisition System — Contrôleur Python (Maître)
# ================================================================
#  Ce programme Python est le "cerveau" côté PC. Il se connecte à
#  l'Arduino Mega 2560 via le port série USB et lui envoie des
#  commandes texte. L'Arduino exécute les mesures physiques et
#  renvoie les résultats. Python les parse, les affiche, et les
#  sauvegarde.
#
#  Architecture Maître/Esclave :
#    Python (ce fichier) = MAÎTRE → envoie les ordres
#    Arduino (.ino)      = ESCLAVE → exécute et répond
#
#  Protocole unifié :
#    Toute commande Arduino répond dans le format :
#      START_<CMD>
#      DATA,champ1,champ2,...
#      END_<CMD>
#    Ce qui permet d'utiliser UN SEUL parser générique pour tout
#    (la méthode _send_and_parse).
#
#  Ce fichier contient :
#    1. La classe OPDController — gère la connexion et toutes les commandes
#    2. Le mode interactif — mini terminal pour taper des commandes
# ================================================================

# ── Imports ──────────────────────────────────────────────────
# serial                : bibliothèque pyserial pour la communication série USB
# serial.tools.list_ports : pour lister et auto-détecter les ports COM
# time                  : pour les pauses (sleep) et le chronométrage
# os                    : pour créer des dossiers et gérer les chemins de fichiers
# csv                   : pour écrire les fichiers CSV proprement
# threading             : pour lancer la lecture STREAM dans un thread séparé
# numpy                 : pour les matrices 4×4 et les calculs numériques
# datetime              : pour horodater les fichiers CSV

import serial                                       # communication série USB
import serial.tools.list_ports                      # lister les ports COM disponibles
import time                                         # pauses et chronométrage
import os                                           # gestion fichiers et dossiers
import csv                                          # écriture de fichiers CSV
import threading                                    # exécution parallèle (thread STREAM)
import numpy as np                                  # calcul matriciel (matrice 4×4)
from datetime import datetime                       # horodatage des fichiers


# ================================================================
#  Classe OPDController — Contrôleur principal
# ================================================================
#  Cette classe encapsule TOUTE la communication avec l'Arduino.
#  Elle fournit une méthode Python pour chaque commande Arduino :
#    - ping()       → PING
#    - go()         → GO
#    - scan()       → SCAN
#    - fullscan()   → SET,FULLSCAN,0
#    - start_stream(sec) → SET,STREAM,<sec>
#    - set_dac(val) → SET,DAC,<val>
#    - etc.
#
#  Chaque méthode envoie la commande, attend la réponse START/DATA/END,
#  parse les champs, et retourne un dictionnaire Python structuré.

class OPDController:
    NUM_ANODES = 4                                  # nombre d'anodes (colonnes de la matrice)
    NUM_CANAUX = 4                                  # nombre de canaux TIA (lignes de la matrice)

    # ── Constructeur ─────────────────────────────────────────
    # Initialise tous les attributs de l'objet.
    # Si aucun port n'est spécifié, on auto-détecte l'Arduino.
    # Rien n'est connecté ici — il faut appeler connect() après.

    def __init__(self, port=None, baudrate=115200, timeout=2):
        self.baudrate = baudrate                    # vitesse série (doit matcher l'Arduino)
        self.timeout = timeout                      # timeout de lecture en secondes
        self.ser = None                             # objet Serial (None = pas connecté)

        # ── État du STREAM ──
        # Ces variables sont partagées entre le thread de lecture
        # et le thread principal (GUI/console). Le GIL de Python
        # garantit que les lectures/écritures de ces variables sont atomiques.
        self._busy = False                          # True si un STREAM est en cours
        self._stop_requested = False                # True si on a demandé l'arrêt
        self.last_matrix = np.zeros((self.NUM_CANAUX, self.NUM_ANODES))  # dernière matrice reçue
        self.last_frame_id = 0                      # numéro de la dernière frame
        self.last_time_ms = 0                       # temps écoulé de la dernière frame
        self.history = []                           # historique de toutes les frames

        # ── Callbacks ──
        # Ce sont des fonctions optionnelles que l'utilisateur peut définir.
        # Elles sont appelées automatiquement à chaque événement.
        # on_new_frame(matrix, frame_id, time_ms) : appelée à chaque nouvelle frame
        # on_stream_end(filepath) : appelée quand le STREAM se termine
        self.on_new_frame = None                    # callback nouvelle frame (pour le heatmap)
        self.on_stream_end = None                   # callback fin de stream

        # Auto-détection du port si non spécifié
        if port is None:                            # pas de port donné ?
            port = self._auto_detect_port()         # chercher l'Arduino automatiquement
        self.port = port                            # stocker le port choisi


    # ══════════════════════════════════════════════════════════
    #  CONNEXION
    # ══════════════════════════════════════════════════════════
    #  Ces méthodes gèrent l'ouverture et la fermeture du port série.
    #  L'Arduino Mega fait un reset automatique quand on ouvre le port,
    #  donc il faut attendre que le setup() Arduino se termine avant
    #  d'envoyer des commandes.

    # ── Auto-détection du port ───────────────────────────────
    # Parcourt tous les ports série du PC et cherche un Arduino Mega.
    # D'abord par VID:PID USB (identifiant unique du fabricant),
    # puis par description textuelle, puis prend le premier port trouvé.

    def _auto_detect_port(self):
        ports = serial.tools.list_ports.comports()  # lister tous les ports
        # Chercher par VID:PID (méthode la plus fiable)
        for p in ports:
            vid_pid = (p.hwid or "").upper()        # identifiant USB du périphérique
            # 2341:0042 = Arduino Mega 2560 officiel
            # 2341:0010 = Arduino Mega 2560 (ancien bootloader)
            if "2341:0042" in vid_pid or "2341:0010" in vid_pid:
                print(f"[AUTO] Arduino Mega détecté sur {p.device}")
                return p.device                     # retourner le port (ex: "COM3")
            desc = (p.description or "").lower()    # description textuelle du port
            if "arduino" in desc or "mega" in desc: # chercher par nom
                print(f"[AUTO] Arduino détecté sur {p.device}")
                return p.device
        # Aucun Arduino trouvé → prendre le premier port disponible
        if ports:
            print("[AUTO] Ports disponibles :")
            for p in ports:                         # lister tous les ports pour aider l'user
                print(f"       {p.device} — {p.description}")
            return ports[0].device                  # prendre le premier par défaut
        # Aucun port série du tout
        raise ConnectionError("Aucun port série détecté.")

    # ── Connexion ────────────────────────────────────────────
    # Ouvre le port série, attend le reset Arduino (2.5s),
    # lit les messages de boot jusqu'à "READY", puis nettoie le buffer.

    def connect(self):
        print(f"[SERIAL] Connexion à {self.port} @ {self.baudrate} baud...")
        # Ouvrir le port série avec les paramètres spécifiés
        self.ser = serial.Serial(self.port, self.baudrate, timeout=self.timeout)
        # L'Arduino fait un reset quand le port est ouvert.
        # Son setup() dure environ 2 secondes (init ADC + référence 100ms).
        time.sleep(2.5)                             # attendre le reset + setup Arduino
        # Lire les messages de boot que l'Arduino envoie pendant le setup
        self.ser.timeout = 0.5                      # timeout court pour la lecture rapide
        while True:
            raw = self.ser.readline()               # lire une ligne
            if not raw:                             # timeout = plus rien à lire
                break
            line = raw.decode("ascii", errors="replace").strip()  # décoder en texte
            if line:
                print(f"[BOOT] {line}")             # afficher le message de boot
            if "READY" in line:                     # "READY" = fin du setup Arduino
                break
        self.ser.timeout = self.timeout             # restaurer le timeout normal
        time.sleep(0.5)                             # petit délai supplémentaire de sécurité
        self.ser.reset_input_buffer()               # vider le buffer d'entrée
        print("[SERIAL] Connecté et prêt.")

    # ── Déconnexion ──────────────────────────────────────────
    # Arrête le STREAM si en cours, puis ferme le port série.

    def disconnect(self):
        if self._busy:                              # si un STREAM est en cours
            self.stop_stream()                      # envoyer STOP à l'Arduino
            time.sleep(1)                           # attendre que le thread se termine
        if self.ser and self.ser.is_open:            # si le port est ouvert
            self.ser.close()                        # fermer le port
            print("[SERIAL] Déconnecté.")

    # ── Propriété is_connected ───────────────────────────────
    # Retourne True si le port série est ouvert et utilisable.
    @property
    def is_connected(self):
        return self.ser is not None and self.ser.is_open


    # ══════════════════════════════════════════════════════════
    #  PARSER GÉNÉRIQUE — cœur du protocole
    # ══════════════════════════════════════════════════════════
    #  Ces deux méthodes sont le cœur du système de communication.
    #  _readline() lit une ligne brute depuis le port série.
    #  _send_and_parse() envoie une commande, attend les marqueurs
    #  START/END, et collecte toutes les lignes DATA entre les deux.
    #  Grâce au protocole unifié de l'Arduino, cette SEULE méthode
    #  suffit pour parser TOUTES les commandes.

    # ── Lecture d'une ligne série ────────────────────────────
    # Lit une ligne depuis le port série USB. Retourne None si timeout.
    # Décode les octets en texte ASCII et enlève le \r\n final.

    def _readline(self):
        raw = self.ser.readline()                   # lire jusqu'au \n (ou timeout)
        if not raw:                                 # timeout → pas de données
            return None
        return raw.decode("ascii", errors="replace").rstrip("\r\n")  # décoder et nettoyer

    # ── Parser générique START/DATA/END ──────────────────────
    # C'est LA méthode clé de tout le contrôleur.
    # Elle envoie une commande à l'Arduino et attend la réponse dans
    # le format unifié :
    #   START_<TAG>          ← marqueur de début
    #   DATA,val1,val2,...   ← une ou plusieurs lignes de données
    #   END_<TAG>            ← marqueur de fin
    #
    # Elle retourne une liste de listes : chaque ligne DATA est splitée
    # par virgule, et le préfixe "DATA," est enlevé.
    #
    # Exemple pour FULLSCAN :
    #   Arduino envoie : START_FULLSCAN / DATA,145,3.12,... / END_FULLSCAN
    #   Retour Python  : [["145", "3.12", "-0.72", ...]]
    #
    # Paramètres :
    #   cmd          : la commande à envoyer (ex: "SET,FULLSCAN,0")
    #   expected_tag : le nom du tag (ex: "FULLSCAN"). Si None, déduit de cmd.
    #   max_timeout  : timeout maximum en secondes pour toute la réponse

    def _send_and_parse(self, cmd, expected_tag=None, max_timeout=30):
        """
        Envoie une commande et collecte les lignes DATA entre
        START_<tag> et END_<tag>.

        Returns:
            list de listes (chaque DATA line splitée par virgule,
            sans le préfixe "DATA,")
        """
        if not self.is_connected:                   # vérifier qu'on est connecté
            raise ConnectionError("Non connecté.")

        self.ser.reset_input_buffer()               # vider le buffer avant d'envoyer
        self.ser.write(f"{cmd}\n".encode("ascii"))  # envoyer la commande + \n

        # Deviner le tag si pas spécifié
        # Ex: "SET,FULLSCAN,0" → tag = "SET_FULLSCAN_0"
        # Mais en pratique on spécifie toujours le tag explicitement
        if expected_tag is None:
            expected_tag = cmd.replace(",", "_").replace(" ", "_").upper()

        start_marker = f"START_{expected_tag}"      # ex: "START_FULLSCAN"
        end_marker = f"END_{expected_tag}"          # ex: "END_FULLSCAN"

        data_rows = []                              # liste pour stocker les lignes DATA
        started = False                             # flag : a-t-on vu START ?
        t0 = time.time()                            # temps de départ pour le timeout

        # Boucle de lecture des lignes série
        while time.time() - t0 < max_timeout:       # tant que le timeout n'est pas atteint
            line = self._readline()                 # lire une ligne
            if line is None:                        # timeout sur cette ligne
                continue                            # réessayer

            if not started:                         # on n'a pas encore vu START
                if start_marker in line:            # est-ce START ?
                    started = True                  # oui → commencer à collecter
                continue                            # ignorer les lignes avant START

            if end_marker in line:                  # est-ce END ?
                break                               # oui → on a tout reçu, sortir

            if line.startswith("DATA,"):            # est-ce une ligne DATA ?
                fields = line[5:].split(",")        # enlever "DATA," et spliter par virgule
                data_rows.append(fields)            # ajouter à la liste

        return data_rows                            # retourner toutes les lignes parsées


    # ══════════════════════════════════════════════════════════
    #  COMMANDES DE MESURE
    # ══════════════════════════════════════════════════════════
    #  Chaque méthode ci-dessous correspond à une commande Arduino.
    #  Elles appellent toutes _send_and_parse() puis restructurent
    #  les données dans un format Python pratique (dict, float, etc.).

    # ── PING — test de connexion ─────────────────────────────
    # Cas spécial : PING/PONG n'utilise pas le protocole START/END
    # car c'est une réponse ultra-simple d'un seul mot.
    # Retourne True si l'Arduino répond "PONG" dans les 3 secondes.

    def ping(self):
        """Test de connexion. Retourne True si PONG reçu."""
        self.ser.reset_input_buffer()               # vider le buffer
        self.ser.write(b"PING\n")                   # envoyer PING
        t0 = time.time()                            # noter le temps
        while time.time() - t0 < 3:                 # attendre max 3 secondes
            line = self._readline()                 # lire une ligne
            if line and "PONG" in line:             # si on voit PONG
                return True                         # connexion OK
        return False                                # timeout = pas de réponse

    # ── GO — lecture unique sur le canal 2 ───────────────────
    # Envoie "GO" et retourne le courant mesuré en nA.
    # L'Arduino fait : STOP → INPMUX=CH2 → START → flush → readFresh
    # Sortie Arduino : DATA,<valeur_nA>

    def go(self):
        """GO : lecture unique CH2. Retourne float (nA)."""
        rows = self._send_and_parse("GO", "GO")    # envoyer et parser
        if rows and rows[0][0] != "NaN":            # si on a un résultat valide
            return float(rows[0][0])                # convertir en float et retourner
        return None                                 # erreur → None

    # ── SCAN — balayage rapide des 4 canaux ──────────────────
    # Envoie "SCAN" et retourne les 4 valeurs calibrées + 4 brutes.
    # Sortie Arduino : DATA,time_us,cal0,cal1,cal2,cal3,raw0,raw1,raw2,raw3

    def scan(self):
        """
        SCAN : 4 voies rapide.
        DATA,time_us,cal0,cal1,cal2,cal3,raw0,raw1,raw2,raw3
        """
        rows = self._send_and_parse("SCAN", "SCAN") # envoyer et parser
        if not rows:                                # pas de réponse
            return None
        r = rows[0]                                 # première (et seule) ligne DATA
        return {
            "duration_us": int(r[0]),               # temps total du scan en µs
            "calibrated": [_to_float(r[i]) for i in range(1, 5)],  # 4 valeurs calibrées
            "raw":         [_to_float(r[i]) for i in range(5, 9)], # 4 valeurs brutes
        }

    # ── FULLSCAN — matrice 4×4 (16 pixels) ───────────────────
    # Envoie "SET,FULLSCAN,0" et retourne la matrice complète.
    # Sortie Arduino : DATA,time_ms,v0,...,v15 (ordre mux-major)
    # L'Arduino itère : boucle externe = anode (mux), interne = canal
    # Donc les 16 valeurs sont dans l'ordre [anode][canal].
    # On fait reshape(4,4).T pour obtenir [canal][anode] comme affiché.

    def fullscan(self):
        """
        FULLSCAN : matrice 4×4.
        DATA,time_ms,v0,...,v15 (mux-major)
        """
        rows = self._send_and_parse("SET,FULLSCAN,0", "FULLSCAN")  # envoyer et parser
        if not rows:
            return None
        r = rows[0]                                 # la seule ligne DATA
        duration_ms = float(r[0])                   # temps total en ms
        values = [_to_float(r[i]) for i in range(1, 17)]  # 16 valeurs (nA)
        # Reshape : l'Arduino envoie en ordre [anode][canal]
        # .T (transpose) → [canal][anode], comme on l'affiche
        matrix = np.array(values).reshape(4, 4).T   # matrice 4×4 [canal][anode]
        return {
            "matrix": matrix,                       # matrice numpy 4×4
            "timestamp": datetime.now(),            # horodatage Python
            "duration_ms": duration_ms,             # temps de mesure Arduino
        }

    # ── RUN — 10 échantillons sur un canal ───────────────────
    # Envoie "SET,RUN,<channel>" et retourne la moyenne + 10 valeurs.
    # Sortie Arduino : DATA,time_ms,average,s0,s1,...,s9

    def run(self, channel):
        """
        RUN : 10 échantillons.
        DATA,time_ms,average,s0,...,s9
        """
        rows = self._send_and_parse(f"SET,RUN,{channel}", "RUN")
        if not rows:
            return None
        r = rows[0]
        return {
            "duration_ms": int(r[0]),               # temps total en ms
            "average": float(r[1]),                 # moyenne des 10 échantillons
            "samples": [float(r[i]) for i in range(2, len(r))],  # les 10 valeurs
        }

    # ── TEST — 100 échantillons haute fréquence ──────────────
    # Envoie "SET,TEST,<channel>" et retourne 100 paires (temps, courant).
    # Sortie Arduino : 100 lignes DATA,time_us,current_nA

    def test(self, channel):
        """
        TEST : 100 échantillons.
        Chaque DATA : time_us,current_nA
        """
        rows = self._send_and_parse(f"SET,TEST,{channel}", "TEST", max_timeout=15)
        times = []                                  # liste des timestamps
        currents = []                               # liste des courants
        for r in rows:                              # pour chaque ligne DATA
            if len(r) >= 2:                         # vérifier qu'il y a 2 champs
                times.append(int(r[0]))             # temps en µs
                currents.append(float(r[1]))        # courant en nA
        return {"times_us": times, "currents_nA": currents}

    # ── C2 — diagnostic canal 2 sur une anode ────────────────
    # Envoie "SET,C2,<anode>" et retourne 10 mesures + statistiques.
    # Sortie Arduino : DATA,anode,avg_raw,avg_cal,spread,s0,...,s9

    def c2(self, anode):
        """
        C2 : diagnostic CH2 sur une anode.
        DATA,anode,avg_raw,avg_cal,spread,s0,...,s9
        """
        rows = self._send_and_parse(f"SET,C2,{anode}", "C2")
        if not rows or rows[0][0] == "ERR":         # pas de réponse ou erreur
            return None
        r = rows[0]
        return {
            "anode": int(r[0]),                     # numéro d'anode mesuré
            "avg_raw": float(r[1]),                 # moyenne brute en nA
            "avg_cal": float(r[2]),                 # moyenne calibrée en nA
            "spread": float(r[3]),                  # étendue (max - min) en nA
            "samples": [float(r[i]) for i in range(4, len(r))],  # les 10 échantillons
        }

    # ── C2ALL — sweep canal 2 sur les 4 anodes ──────────────
    # Envoie "SET,C2ALL,0" et retourne les résultats des 4 anodes.
    # Sortie Arduino : 4 lignes DATA,anode,avg_cal,avg_raw,spread

    def c2all(self):
        """
        C2ALL : sweep 4 anodes.
        4 lignes DATA : anode,avg_cal,avg_raw,spread
        """
        rows = self._send_and_parse("SET,C2ALL,0", "C2ALL", max_timeout=15)
        results = []                                # liste de résultats
        for r in rows:                              # pour chaque ligne DATA (une par anode)
            if len(r) >= 4 and r[1] != "ERR":       # vérifier les données
                results.append({
                    "anode": int(r[0]),              # numéro d'anode
                    "calibrated": float(r[1]),       # courant calibré en nA
                    "raw": float(r[2]),              # courant brut en nA
                    "spread": float(r[3]),           # étendue en nA
                })
        return results

    # ── SCAN2 — lecture séquentielle CH2 + CH3 ───────────────
    # Envoie "SET,SCAN2,0" et retourne les courants des deux canaux.
    # Sortie Arduino : DATA,time_ms,ch2_nA,ch3_nA

    def scan2(self):
        """
        SCAN2 : CH2 + CH3 calibrés.
        DATA,time_ms,ch2_nA,ch3_nA
        """
        rows = self._send_and_parse("SET,SCAN2,0", "SCAN2")
        if not rows:
            return None
        r = rows[0]
        return {
            "duration_ms": int(r[0]),               # temps total en ms
            "ch2_nA": float(r[1]),                  # courant CH2 (32.8 kΩ)
            "ch3_nA": float(r[2]),                  # courant CH3 (100 kΩ)
        }


    # ══════════════════════════════════════════════════════════
    #  COMMANDES DE CONFIGURATION
    # ══════════════════════════════════════════════════════════
    #  Ces méthodes changent des paramètres de l'Arduino :
    #  la tension de bias (DAC), l'anode active (MUX), etc.

    # ── SET,DAC — changer la valeur du DAC ───────────────────
    # Envoie "SET,DAC,<value>" et retourne la valeur corrigée.
    # L'Arduino ajoute le biasOffset (29) à la valeur envoyée.
    # Sortie Arduino : DATA,<valeur_corrigée>

    def set_dac(self, value):
        """SET,DAC : retourne la valeur corrigée."""
        rows = self._send_and_parse(f"SET,DAC,{value}", "DAC")
        if rows:
            return int(rows[0][0])                  # valeur corrigée par l'Arduino
        return None

    # ── set_bias_mv — appliquer une tension en mV ────────────
    # Méthode de haut niveau : convertit des mV en valeur DAC
    # en utilisant la formule de calibration empirique :
    #   DAC = (V_mV + 2000) / 2.54
    # Puis envoie la commande SET,DAC.

    def set_bias_mv(self, mv):
        dac = int((mv + 2000) / 2.54)              # formule calibration DAC
        dac = max(0, min(4095, dac))                # limiter à la plage 12 bits
        return self.set_dac(dac)                    # envoyer au DAC

    # ── SET,MUX — changer l'anode active ─────────────────────
    # Envoie "SET,MUX,<anode>" pour piloter le MUX externe ADG1604.
    # Sortie Arduino : DATA,<numéro_anode>

    def set_mux(self, anode):
        rows = self._send_and_parse(f"SET,MUX,{anode}", "MUX")
        if rows:
            return int(rows[0][0])                  # numéro d'anode confirmé
        return None

    # ── STATUS — lire le registre d'état de l'ADC ────────────
    # Envoie "SET,STATUS,0" et retourne les 8 bits décodés.
    # Sortie Arduino : DATA,hex,LOCK,CRCERR,PGAL,PGAH,REFL,DRDY,CLOCK,RESET

    def status(self):
        """
        STATUS : bits ADS1261.
        DATA,hex,LOCK,CRCERR,PGAL,PGAH,REFL,DRDY,CLOCK,RESET
        """
        rows = self._send_and_parse("SET,STATUS,0", "STATUS")
        if not rows:
            return None
        r = rows[0]
        return {
            "raw_hex": r[0],                        # valeur brute en hex (ex: "0x4")
            "LOCK": int(r[1]),                      # bit 7 : verrouillage SPI
            "CRCERR": int(r[2]),                    # bit 6 : erreur CRC
            "PGAL": int(r[3]),                      # bit 5 : PGA saturation basse
            "PGAH": int(r[4]),                      # bit 4 : PGA saturation haute
            "REFL": int(r[5]),                      # bit 3 : référence basse
            "DRDY": int(r[6]),                      # bit 2 : donnée prête
            "CLOCK": int(r[7]),                     # bit 1 : source d'horloge
            "RESET": int(r[8]),                     # bit 0 : flag reset
        }

    # ── SCANDAC — scanner le bus I2C ─────────────────────────
    # Envoie "SET,SCANDAC,0" et retourne les adresses I2C trouvées.
    # Sortie Arduino : une ligne DATA par adresse (ex: DATA,0x64)

    def scan_dac(self):
        """SCANDAC : adresses I2C trouvées."""
        rows = self._send_and_parse("SET,SCANDAC,0", "SCANDAC")
        return [r[0] for r in rows]                 # liste d'adresses hex

    # ── read — lire un registre ADS1261 ──────────────────────
    # Envoie "read,<reg>" et retourne l'adresse et la valeur.
    # Sortie Arduino : DATA,0x<adresse>,0x<valeur>

    def read_register(self, reg):
        """read,<reg> : retourne (reg_hex, val_hex)."""
        if isinstance(reg, int):                    # si reg est un nombre
            reg = f"{reg:02X}"                      # convertir en hex (ex: 17 → "11")
        rows = self._send_and_parse(f"read,{reg}", "READ")
        if rows:
            return {"register": rows[0][0], "value": rows[0][1]}  # dict adresse+valeur
        return None

    # ── write — écrire un registre ADS1261 ───────────────────
    # Envoie "write,<reg>,<val>" pour écrire directement dans l'ADC.
    # Sortie Arduino : DATA,0x<adresse>,0x<valeur>

    def write_register(self, reg, val):
        if isinstance(reg, int):                    # convertir en hex si nécessaire
            reg = f"{reg:02X}"
        if isinstance(val, int):
            val = f"{val:02X}"
        rows = self._send_and_parse(f"write,{reg},{val}", "WRITE")
        return rows


    # ══════════════════════════════════════════════════════════
    #  COMMANDES DE CALIBRATION
    # ══════════════════════════════════════════════════════════
    #  Deux types de calibration :
    #  1. Logicielle (RAM) : ZERO_CH2/3 et CAL_CH2/3
    #     → calcule offset et gain dans le firmware, stockés en RAM Arduino
    #     → perdus au redémarrage
    #  2. Hardware : SYOCAL et GANCAL
    #     → l'ADC fait la calibration en interne et stocke dans ses registres
    #     → perdus aussi au redémarrage (registres volatiles)

    # ── ZERO_CH2 — calibration offset canal 2 ───────────────
    # Met le bias à ~0V et mesure le courant résiduel.
    # Ce courant est stocké dans soft_offset[2] de l'Arduino.
    # Retourne la valeur de l'offset en nA.

    def zero_ch2(self):
        """ZERO_CH2 : retourne l'offset en nA."""
        rows = self._send_and_parse("SET,ZERO_CH2,0", "ZERO_CH2", max_timeout=15)
        return float(rows[0][0]) if rows else None  # offset en nA

    # ── ZERO_CH3 — calibration offset canal 3 ───────────────
    def zero_ch3(self):
        rows = self._send_and_parse("SET,ZERO_CH3,0", "ZERO_CH3", max_timeout=15)
        return float(rows[0][0]) if rows else None

    # ── CAL_CH2 — calibration gain canal 2 ───────────────────
    # Applique une tension connue et mesure le courant.
    # Calcule le facteur de gain : attendu / (mesuré - offset)
    # Retourne : courant attendu, mesuré, et facteur de gain.

    def cal_ch2(self, voltage_mv):
        """CAL_CH2 : retourne {expected, measured, gain}."""
        rows = self._send_and_parse(f"SET,CAL_CH2,{voltage_mv}", "CAL_CH2", max_timeout=15)
        if not rows:
            return None
        r = rows[0]
        return {
            "expected_nA": float(r[0]),             # courant théorique
            "measured_nA": float(r[1]),             # courant mesuré brut
            "gain": float(r[2]),                    # facteur de correction
        }

    # ── CAL_CH3 — calibration gain canal 3 ───────────────────
    def cal_ch3(self, voltage_mv):
        rows = self._send_and_parse(f"SET,CAL_CH3,{voltage_mv}", "CAL_CH3", max_timeout=15)
        if not rows:
            return None
        r = rows[0]
        return {
            "expected_nA": float(r[0]),
            "measured_nA": float(r[1]),
            "gain": float(r[2]),
        }

    # ── SYOCAL — calibration offset système (hardware ADC) ──
    # L'ADC fait sa propre calibration d'offset interne.
    # Retourne les 3 octets des registres OFCAL.

    def syocal(self, channel):
        rows = self._send_and_parse(f"SET,SYOCAL,{channel}", "SYOCAL", max_timeout=25)
        return rows[0] if rows else None            # [ofcal2, ofcal1, ofcal0]

    # ── GANCAL — calibration gain système (hardware ADC) ─────
    def gancal(self, channel):
        rows = self._send_and_parse(f"SET,GANCAL,{channel}", "GANCAL", max_timeout=25)
        return rows[0] if rows else None            # [fscal2, fscal1, fscal0]

    # ── SYOCAL_MANUAL — écriture manuelle des registres offset
    def syocal_manual(self, hex_val):
        rows = self._send_and_parse(f"SET,SYOCAL_MANUAL,{hex_val}", "SYOCAL_MANUAL")
        return rows[0] if rows else None

    # ── GANCAL_MANUAL — écriture manuelle des registres gain ─
    def gancal_manual(self, hex_val):
        rows = self._send_and_parse(f"SET,GANCAL_MANUAL,{hex_val}", "GANCAL_MANUAL")
        return rows[0] if rows else None

    # ── FSCAL — calibration pleine échelle ───────────────────
    # Calibration à deux points : on connaît la tension et la résistance,
    # donc le courant attendu. L'ADC mesure le courant réel et calcule
    # un facteur de correction écrit dans les registres FSCAL.
    # Retourne : courant attendu, mesuré, facteur hex, et registres.

    def fscal(self, voltage_mv):
        """FSCAL : retourne {expected, measured, gain_hex, fscal2/1/0}."""
        rows = self._send_and_parse(f"SET,FSCAL,{voltage_mv}", "FSCAL", max_timeout=15)
        if not rows:
            return None
        r = rows[0]
        if r[0] == "ERR":                           # signal trop faible
            return {"error": r[1]}                  # retourner l'erreur
        return {
            "expected_nA": float(r[0]),             # courant théorique
            "measured_nA": float(r[1]),             # courant mesuré
            "gain_hex": r[2],                       # facteur de gain en hex
            "fscal2": r[3],                         # registre FSCAL2
            "fscal1": r[4],                         # registre FSCAL1
            "fscal0": r[5],                         # registre FSCAL0
        }


    # ══════════════════════════════════════════════════════════
    #  STREAM — Mesure continue temporisée
    # ══════════════════════════════════════════════════════════
    #  Le STREAM est la commande utilisée pour les mesures longues
    #  (plusieurs minutes). Contrairement aux autres commandes qui
    #  sont synchrones (on envoie, on attend, on reçoit), le STREAM
    #  est ASYNCHRONE :
    #
    #  1. start_stream() envoie "SET,STREAM,<sec>" à l'Arduino
    #  2. L'Arduino boucle en autonome et envoie DATA à chaque frame
    #  3. Un thread Python lit les DATA en arrière-plan
    #  4. Le thread principal (GUI) lit last_matrix pour afficher
    #  5. stop_stream() envoie "STOP" pour interrompre
    #
    #  La communication thread ↔ GUI se fait via les attributs partagés :
    #    last_matrix, last_frame_id, last_time_ms, history

    # ── start_stream — lancer une mesure continue ────────────
    # Crée le fichier CSV, lance le thread de lecture, et retourne
    # immédiatement (non-bloquant). Le chemin du CSV est retourné.

    def start_stream(self, duration_seconds, save_dir=None):
        if self._busy:                              # vérifier qu'on n'est pas déjà en STREAM
            print("[ERREUR] Mesure déjà en cours.")
            return None

        # Créer le dossier de sauvegarde s'il n'existe pas
        if save_dir is None:
            save_dir = os.path.join(os.getcwd(), "mesures")  # ./mesures/ par défaut
        os.makedirs(save_dir, exist_ok=True)        # créer si nécessaire

        # Nom du fichier CSV avec timestamp
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")  # ex: "20260611_143200"
        filepath = os.path.join(save_dir, f"opd_stream_{ts}_{duration_seconds}s.csv")

        # Réinitialiser l'état
        self._busy = True                           # marquer comme occupé
        self._stop_requested = False                # pas encore demandé d'arrêt
        self.history = []                           # vider l'historique
        self.last_frame_id = 0                      # reset du compteur

        # Lancer le thread de lecture en arrière-plan
        # daemon=True → le thread se termine quand le programme principal se termine
        thread = threading.Thread(
            target=self._stream_loop,               # fonction à exécuter
            args=(duration_seconds, filepath),       # arguments
            daemon=True,                            # thread daemon
        )
        thread.start()                              # démarrer le thread
        print(f"[STREAM] Lancé : {duration_seconds}s → {filepath}")
        return filepath                             # retourner le chemin du CSV

    # ── stop_stream — arrêter la mesure en cours ─────────────
    # Envoie "STOP" à l'Arduino pour interrompre le STREAM.
    # L'Arduino répond "ABORTED_BY_USER" puis "END_STREAM".

    def stop_stream(self):
        if not self._busy:                          # rien à arrêter
            return
        print("[STREAM] Envoi STOP...")
        self._stop_requested = True                 # marquer la demande
        self.ser.write(b"STOP\n")                   # envoyer STOP à l'Arduino

    # ── Propriété is_busy ────────────────────────────────────
    # Retourne True si un STREAM est en cours.
    @property
    def is_busy(self):
        return self._busy

    # ── _stream_loop — boucle de lecture (thread) ────────────
    # Cette fonction tourne dans un thread séparé.
    # Elle envoie la commande STREAM, attend START_STREAM,
    # puis lit chaque ligne DATA, la parse, met à jour les attributs
    # partagés, écrit dans le CSV, et appelle le callback.
    # Se termine quand elle reçoit END_STREAM.

    def _stream_loop(self, duration_seconds, filepath):
        try:
            # Envoyer la commande STREAM à l'Arduino
            self.ser.reset_input_buffer()            # vider le buffer
            self.ser.write(f"SET,STREAM,{duration_seconds}\n".encode("ascii"))

            # Attendre le marqueur START_STREAM
            while True:
                line = self._readline()
                if line and "START_STREAM" in line:  # Arduino a commencé
                    print("[STREAM] Arduino streaming...")
                    break

            # Ouvrir le fichier CSV et écrire l'en-tête
            with open(filepath, "w", newline="") as f:
                writer = csv.writer(f)
                # En-tête : frame, time_ms, puis les 16 pixels nommés
                header = ["frame", "time_ms"]
                for a in range(4):                  # pour chaque anode
                    for c in range(4):              # pour chaque canal
                        header.append(f"A{a}_C{c}") # ex: "A0_C0", "A0_C1", ...
                writer.writerow(header)             # écrire l'en-tête

                # Boucle de lecture des lignes DATA
                while True:
                    line = self._readline()         # lire une ligne
                    if line is None:                # timeout
                        continue

                    if line.startswith("DATA,"):    # c'est une ligne de données
                        parts = line[5:].split(",") # enlever "DATA," et spliter
                        if len(parts) < 18:         # vérifier qu'il y a assez de champs
                            continue                # ligne incomplète → ignorer

                        # Parser les champs
                        frame_id = int(parts[0])    # numéro de frame
                        time_ms = int(parts[1])     # temps écoulé en ms
                        # Les 16 valeurs suivantes sont les courants des pixels
                        values = [_to_float(parts[i]) for i in range(2, 18)]
                        # Reshape : l'Arduino envoie en ordre [anode][canal]
                        # .T → [canal][anode] pour correspondre à l'affichage
                        matrix = np.array(values).reshape(4, 4).T

                        # Mettre à jour les attributs partagés
                        # (lus par le thread principal / GUI / heatmap)
                        self.last_matrix = matrix   # dernière matrice
                        self.last_frame_id = frame_id  # numéro de frame
                        self.last_time_ms = time_ms # temps écoulé
                        self.history.append({       # ajouter à l'historique
                            "frame": frame_id,
                            "time_ms": time_ms,
                            "matrix": matrix,
                        })

                        # Écrire dans le CSV
                        row = [frame_id, time_ms]
                        for a in range(4):          # pour chaque anode
                            for c in range(4):      # pour chaque canal
                                row.append(f"{matrix[c, a]:.2f}")  # valeur formatée
                        writer.writerow(row)        # écrire la ligne
                        f.flush()                   # forcer l'écriture sur disque

                        # Appeler le callback si défini (pour le heatmap)
                        if self.on_new_frame:
                            self.on_new_frame(matrix, frame_id, time_ms)

                    elif "END_STREAM" in line:       # fin du STREAM
                        print(f"[STREAM] Terminé — {self.last_frame_id} frames.")
                        break                       # sortir de la boucle
                    elif "ABORTED_BY_USER" in line: # arrêt demandé par STOP
                        print("[STREAM] Arrêté.")   # on continue à lire jusqu'à END_STREAM

        except Exception as e:
            print(f"[ERREUR] {e}")                  # afficher l'erreur
        finally:
            # Ce bloc s'exécute toujours, même en cas d'erreur
            self._busy = False                      # marquer comme terminé
            if self.on_stream_end:                  # si un callback fin est défini
                self.on_stream_end(filepath)         # l'appeler
            print(f"[STREAM] Fichier : {filepath}") # afficher le chemin du CSV


# ══════════════════════════════════════════════════════════════
#  Fonction utilitaire : conversion texte → float
# ══════════════════════════════════════════════════════════════
#  Convertit une chaîne de caractères en float.
#  Gère les cas spéciaux "NaN", "ERR", et chaînes vides
#  en retournant float("nan") (Not a Number).

def _to_float(s):
    s = s.strip()                                   # enlever les espaces
    if s == "NaN" or s == "ERR" or s == "":         # valeur invalide
        return float("nan")                         # retourner NaN
    return float(s)                                 # conversion normale


# ══════════════════════════════════════════════════════════════
#  Fonction utilitaire : affichage console de la matrice
# ══════════════════════════════════════════════════════════════
#  Affiche une matrice 4×4 numpy de manière formatée dans le terminal,
#  avec les noms des canaux et anodes alignés en colonnes.

def print_matrix(matrix, title=""):
    if title:
        print(f"\n── {title} ──")                   # titre encadré
    # En-tête des colonnes
    print(f"{'':>10} {'Anode0':>10} {'Anode1':>10} {'Anode2':>10} {'Anode3':>10}")
    for ch in range(4):                             # pour chaque canal (ligne)
        # Formater les 4 valeurs avec 2 décimales, alignées à droite
        vals = "".join(f"{matrix[ch, a]:>10.2f}" for a in range(4))
        print(f"Canal{ch}    {vals}")


# ══════════════════════════════════════════════════════════════
#  MODE INTERACTIF
# ══════════════════════════════════════════════════════════════
#  Quand on lance "python opd_controller.py", cette fonction s'exécute.
#  Elle ouvre un mini terminal interactif où l'utilisateur peut taper
#  des commandes comme dans le Serial Monitor d'Arduino, mais avec
#  le parsing automatique des résultats.
#
#  C'est utile pour :
#    - Tester la connexion (ping)
#    - Faire des mesures rapides (go, scan, fullscan)
#    - Changer la configuration (dac, mux, bias)
#    - Lancer un STREAM avec affichage console
#    - Diagnostiquer des problèmes (status, read/write registres)

def interactive():
    # Créer le contrôleur (auto-détection du port)
    ctrl = OPDController()
    try:
        # Se connecter à l'Arduino
        ctrl.connect()

        # Test de connexion avec PING
        if ctrl.ping():
            print("[OK] PING → PONG")               # Arduino répond
        else:
            print("[WARN] PING sans réponse — on continue quand même.")

        # Afficher le menu des commandes disponibles
        print(f"\n{'='*55}")
        print("  Mode interactif OPD")
        print("  Commandes : ping, go, scan, fullscan, c2 <anode>,")
        print("    c2all, scan2, run <ch>, test <ch>, status,")
        print("    dac <val>, mux <anode>, bias <mV>,")
        print("    stream <sec>, stop, quit")
        print(f"{'='*55}\n")

        # Boucle principale : lire une commande, l'exécuter, afficher le résultat
        while True:
            try:
                cmd = input(">>> ").strip()         # lire la commande de l'utilisateur
            except (EOFError, KeyboardInterrupt):   # Ctrl+C ou fin de fichier
                break                               # sortir proprement

            if not cmd:                             # ligne vide → ignorer
                continue
            if cmd == "quit":                       # quitter le programme
                break

            # Séparer la commande de son argument
            # Ex: "c2 3" → name="c2", arg=3
            parts = cmd.split()                     # séparer par espaces
            name = parts[0].lower()                 # nom de la commande (en minuscules)
            arg = int(parts[1]) if len(parts) > 1 else 0  # argument (défaut = 0)

            try:
                # ── Commandes de mesure ──
                if name == "ping":
                    print("  PONG" if ctrl.ping() else "  TIMEOUT")

                elif name == "go":
                    v = ctrl.go()                   # lecture unique CH2
                    print(f"  {v:.4f} nA" if v else "  ERR")

                elif name == "scan":
                    r = ctrl.scan()                 # 4 voies rapide
                    if r:
                        print(f"  Temps : {r['duration_us']} µs")
                        for i in range(4):
                            print(f"  CH{i} = {r['calibrated'][i]:.2f} nA  (raw {r['raw'][i]:.2f})")

                elif name == "fullscan":
                    r = ctrl.fullscan()             # matrice 4×4
                    if r:
                        print_matrix(r["matrix"], f"FULLSCAN ({r['duration_ms']} ms)")

                elif name == "c2":
                    r = ctrl.c2(arg)                # diagnostic CH2 sur une anode
                    if r:
                        print(f"  Anode {r['anode']} : cal={r['avg_cal']:.2f}  raw={r['avg_raw']:.2f}  spread={r['spread']:.2f}")
                        for i, s in enumerate(r["samples"]):
                            print(f"    s{i} = {s:.2f} nA")

                elif name == "c2all":
                    results = ctrl.c2all()          # sweep CH2 sur 4 anodes
                    for r in results:
                        print(f"  A{r['anode']} = {r['calibrated']:.2f} nA  (raw {r['raw']:.2f}, spread {r['spread']:.2f})")

                elif name == "scan2":
                    r = ctrl.scan2()                # CH2 + CH3 calibrés
                    if r:
                        print(f"  CH2 = {r['ch2_nA']:.2f} nA  |  CH3 = {r['ch3_nA']:.2f} nA  ({r['duration_ms']} ms)")

                elif name == "run":
                    r = ctrl.run(arg)               # 10 échantillons sur un canal
                    if r:
                        print(f"  Moyenne : {r['average']:.2f} nA ({r['duration_ms']} ms)")
                        for i, s in enumerate(r["samples"]):
                            print(f"    s{i} = {s:.2f}")

                elif name == "test":
                    r = ctrl.test(arg)              # 100 échantillons haute fréquence
                    print(f"  {len(r['times_us'])} échantillons capturés")
                    # Afficher les 5 premiers
                    for t, c in zip(r["times_us"][:5], r["currents_nA"][:5]):
                        print(f"    {t} µs → {c:.2f} nA")
                    # Indiquer combien il en reste
                    if len(r["times_us"]) > 5:
                        print(f"    ... ({len(r['times_us'])-5} de plus)")

                # ── Commandes de diagnostic ──
                elif name == "status":
                    r = ctrl.status()               # registre STATUS de l'ADC
                    if r:
                        print(f"  STATUS = {r['raw_hex']}")
                        for k in ["LOCK","CRCERR","PGAL","PGAH","REFL","DRDY","CLOCK","RESET"]:
                            print(f"    {k} = {r[k]}")

                # ── Commandes de configuration ──
                elif name == "dac":
                    v = ctrl.set_dac(arg)           # changer la valeur DAC
                    print(f"  DAC corrigé = {v}")

                elif name == "bias":
                    ctrl.set_bias_mv(arg)           # appliquer une tension en mV
                    print(f"  Bias = {arg} mV")

                elif name == "mux":
                    ctrl.set_mux(arg)               # changer l'anode active
                    print(f"  MUX = anode {arg}")

                # ── STREAM ──
                elif name == "stream":
                    secs = arg if arg > 0 else 10   # durée (défaut 10s)
                    # Définir le callback pour afficher chaque frame dans la console
                    ctrl.on_new_frame = lambda m, f, t: print_matrix(m, f"Frame {f} | {t/1000:.1f}s")
                    ctrl.start_stream(secs)         # lancer le STREAM (non-bloquant)

                elif name == "stop":
                    ctrl.stop_stream()              # arrêter le STREAM en cours

                # ── Commande inconnue ──
                else:
                    print(f"  Commande inconnue : {name}")

            except Exception as e:
                print(f"  [ERREUR] {e}")            # afficher l'erreur sans crasher

    finally:
        # Ce bloc s'exécute toujours, même si on quitte avec Ctrl+C
        ctrl.disconnect()                           # fermer le port série proprement


# ══════════════════════════════════════════════════════════════
#  Point d'entrée du programme
# ══════════════════════════════════════════════════════════════
#  Ce bloc s'exécute seulement quand on lance le fichier directement :
#    python opd_controller.py
#  Il ne s'exécute PAS quand on importe le fichier comme module :
#    from opd_controller import OPDController
#  Cela permet d'utiliser la classe dans d'autres programmes
#  (comme opd_live_heatmap.py) sans lancer le mode interactif.

if __name__ == "__main__":
    interactive()                                   # lancer le mode interactif