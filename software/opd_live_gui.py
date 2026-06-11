# ================================================================
#  OPD Live GUI — Heatmap temps réel + contrôle de bias
# ================================================================
#  Ce programme affiche une interface graphique en temps réel pour
#  le système d'acquisition OPD. Il combine deux fonctionnalités :
#
#  1. VISUALISATION : un heatmap 4×4 qui montre le courant de chaque
#     pixel, mis à jour en continu (~3-7 fps), avec un graphique
#     d'historique des pixels les plus actifs.
#
#  2. CONTRÔLE : un slider permet de changer la tension de bias
#     (polarisation) en temps réel pendant la mesure. C'est essentiel
#     pour la caractérisation I(V) des OPD.
#
#  Différence avec opd_live_heatmap.py :
#    - heatmap utilise la commande STREAM (Arduino boucle seul)
#    - live_gui utilise des FULLSCAN répétés par Python, ce qui
#      permet d'injecter des commandes DAC entre les scans
#
#  Architecture :
#    Thread principal (main) : matplotlib + animation + slider
#    Thread secondaire (daemon) : boucle FULLSCAN + DAC + CSV
#    Communication : via attributs partagés (GIL Python = thread-safe)
#
#  Usage :
#    python opd_live_gui.py                → 60s, auto-detect port
#    python opd_live_gui.py 120            → 120s
#    python opd_live_gui.py 120 COM3       → 120s, port COM3
#    python opd_live_gui.py 0              → infini (fermer fenêtre)
# ================================================================

# ── Imports ──────────────────────────────────────────────────
# sys       : arguments de la ligne de commande + sys.exit()
# os        : création de dossiers pour les fichiers CSV
# csv       : écriture formatée des fichiers CSV
# time      : chronométrage et pauses (sleep)
# threading : lancer la boucle de mesure dans un thread séparé
# numpy     : matrices 4×4 et calculs (max, abs, etc.)
# matplotlib: affichage graphique (heatmap, courbes, animation)
# Slider    : widget slider interactif pour la tension
# Button    : widget bouton (réservé pour usage futur)
# datetime  : horodatage des fichiers CSV
# OPDController : notre classe de communication avec l'Arduino

import sys                                          # arguments ligne de commande
import os                                           # gestion fichiers/dossiers
import csv                                          # écriture CSV
import time                                         # chronométrage
import threading                                    # threads pour la mesure
import numpy as np                                  # calcul matriciel
import matplotlib.pyplot as plt                     # graphiques
import matplotlib.animation as animation            # animation temps réel
from matplotlib.widgets import Slider, Button       # widgets interactifs
from datetime import datetime                       # horodatage
from opd_controller import OPDController            # communication Arduino


# ================================================================
#  Classe OPDLiveGUI — Interface graphique temps réel
# ================================================================
#  Cette classe gère tout : la connexion Arduino, la boucle de mesure,
#  l'affichage graphique, le slider de tension, et la sauvegarde CSV.
#
#  Flux d'exécution :
#    1. __init__() : initialise les variables
#    2. start()    : connecte, crée la GUI, lance le thread, plt.show()
#    3. Thread mesure : boucle FULLSCAN + DAC (en arrière-plan)
#    4. Animation : met à jour le heatmap (dans le thread principal)
#    5. Fermeture : arrête le thread, ferme le CSV, déconnecte

class OPDLiveGUI:

    # ── Constructeur ─────────────────────────────────────────
    # Initialise toutes les variables d'état. Rien n'est connecté
    # ni affiché ici — tout se passe dans start().

    def __init__(self, duration_seconds=60, port=None):
        self.duration = duration_seconds            # durée de la mesure en secondes
        self.port = port                            # port COM (None = auto-détection)

        # ── État partagé entre threads ──
        # Ces variables sont lues par le thread GUI (animation) et
        # écrites par le thread de mesure. Le GIL Python garantit
        # que les opérations simples (affectation) sont atomiques.
        self.current_matrix = np.zeros((4, 4))      # dernière matrice 4×4 mesurée
        self.current_voltage_mv = 0                 # tension de bias actuelle en mV
        self.target_voltage_mv = 0                  # tension demandée par le slider
        self.voltage_changed = False                # flag : le slider a bougé
        self.frame_count = 0                        # nombre de frames acquises
        self.running = False                        # flag : mesure en cours
        self.elapsed_s = 0.0                        # temps écoulé en secondes

        # ── Historique pour les graphiques et le CSV ──
        # On stocke l'historique complet pour pouvoir tracer les courbes
        # temporelles et sauvegarder toutes les données.
        self.time_history = []                      # timestamps de chaque frame
        self.voltage_history = []                   # tension à chaque frame
        # Dictionnaire {(canal, anode): [valeurs]} pour les 16 pixels
        self.pixel_history = {(c, a): [] for c in range(4) for a in range(4)}

        # ── Fichier CSV ──
        # Le fichier est ouvert dans start() et fermé à la fin.
        self.csv_filepath = None                    # chemin du fichier CSV
        self.csv_file = None                        # objet fichier ouvert
        self.csv_writer = None                      # objet csv.writer


    # ══════════════════════════════════════════════════════════
    #  start() — Point d'entrée principal
    # ══════════════════════════════════════════════════════════
    #  Cette méthode fait tout dans l'ordre :
    #  1. Se connecte à l'Arduino
    #  2. Prépare le fichier CSV
    #  3. Construit l'interface graphique (heatmap + slider)
    #  4. Lance le thread de mesure en arrière-plan
    #  5. Affiche la fenêtre matplotlib (BLOQUANT jusqu'à fermeture)
    #  6. Nettoie tout après la fermeture

    def start(self):
        """Point d'entrée principal."""

        # ── Étape 1 : Connexion à l'Arduino ──
        self.ctrl = OPDController(port=self.port)   # créer le contrôleur
        self.ctrl.connect()                         # ouvrir le port série

        # Test de connexion (optionnel, ne bloque pas si ça échoue)
        if self.ctrl.ping():                        # envoyer PING
            print("[OK] PING → PONG")               # Arduino a répondu
        else:
            print("[WARN] PING timeout — on continue.")  # pas de réponse, pas grave

        # Initialiser les tensions à 0 mV
        # Note : l'Arduino a déjà mis DAC=500 dans son setup() → ~-730 mV
        # On commence à 0 mV pour le slider
        self.current_voltage_mv = 0                 # tension actuelle
        self.target_voltage_mv = 0                  # tension cible (slider)

        # ── Étape 2 : Préparer le fichier CSV ──
        # Le CSV est créé dans le dossier ./mesures/ avec un nom horodaté
        save_dir = os.path.join(os.getcwd(), "mesures")  # dossier de sauvegarde
        os.makedirs(save_dir, exist_ok=True)        # créer si n'existe pas
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")  # timestamp (ex: 20260611_143200)
        self.csv_filepath = os.path.join(save_dir, f"opd_sweep_{ts}.csv")  # chemin complet
        self.csv_file = open(self.csv_filepath, "w", newline="")  # ouvrir en écriture
        self.csv_writer = csv.writer(self.csv_file)  # créer l'écrivain CSV

        # Écrire l'en-tête du CSV
        # Colonnes : frame, temps, tension, puis les 16 pixels
        header = ["frame", "time_s", "bias_mV"]     # colonnes de base
        for a in range(4):                          # pour chaque anode
            for c in range(4):                      # pour chaque canal
                header.append(f"A{a}_C{c}")         # ex: "A0_C0", "A0_C1", ...
        self.csv_writer.writerow(header)            # écrire l'en-tête

        # ── Étape 3 : Construire l'interface graphique ──
        self._build_gui()                           # crée la fenêtre matplotlib

        # ── Étape 4 : Lancer le thread de mesure ──
        # Le thread tourne en arrière-plan et fait des FULLSCAN en boucle.
        # daemon=True → il se termine automatiquement quand le programme principal s'arrête.
        self.running = True                         # activer la boucle de mesure
        self.measure_thread = threading.Thread(
            target=self._measurement_loop,          # fonction à exécuter
            daemon=True,                            # thread daemon
        )
        self.measure_thread.start()                 # démarrer le thread

        # ── Étape 5 : Afficher la fenêtre matplotlib ──
        # plt.show() est BLOQUANT — le programme reste ici jusqu'à ce que
        # l'utilisateur ferme la fenêtre. Pendant ce temps, FuncAnimation
        # appelle _update_display() toutes les 250 ms, et le thread de
        # mesure tourne en arrière-plan.
        print("[GUI] Fenêtre ouverte — utilise le slider pour changer la tension.")
        print(f"[GUI] Fichier CSV : {self.csv_filepath}")
        plt.show()                                  # BLOQUANT — attend fermeture fenêtre

        # ── Étape 6 : Nettoyage après fermeture ──
        # On arrive ici seulement après la fermeture de la fenêtre
        self.running = False                        # arrêter la boucle de mesure
        time.sleep(0.5)                             # laisser le thread se terminer

        # Fermer le fichier CSV proprement
        if self.csv_file:
            self.csv_file.close()                   # fermer le fichier

        # Afficher le résumé dans le terminal
        print(f"\n[FIN] {self.frame_count} frames enregistrées")
        print(f"[FIN] CSV : {self.csv_filepath}")
        self.ctrl.disconnect()                      # fermer le port série


    # ══════════════════════════════════════════════════════════
    #  THREAD DE MESURE (arrière-plan)
    # ══════════════════════════════════════════════════════════
    #  Cette fonction tourne dans un thread séparé. Elle fait une
    #  boucle infinie qui :
    #    1. Vérifie si la durée est écoulée → arrêt
    #    2. Vérifie si le slider a bougé → change le DAC
    #    3. Fait un FULLSCAN → reçoit la matrice 4×4
    #    4. Stocke les résultats dans l'historique et le CSV
    #
    #  Le thread principal (matplotlib) lit les attributs partagés
    #  (current_matrix, frame_count, etc.) pour mettre à jour l'affichage.
    #
    #  Avantage par rapport à STREAM : on peut envoyer des commandes
    #  DAC entre chaque scan, ce que STREAM ne permet pas (il n'écoute
    #  que "STOP" pendant le streaming).

    def _measurement_loop(self):
        """Boucle : [changer DAC si besoin] → FULLSCAN → stocker → répéter."""
        t0 = time.time()                            # temps de référence

        while self.running:                         # tant que la mesure est active
            # ── Vérifier la durée ──
            # Si une durée est spécifiée (> 0), on arrête quand elle est écoulée
            self.elapsed_s = time.time() - t0       # calculer le temps écoulé
            if self.duration > 0 and self.elapsed_s >= self.duration:  # durée atteinte ?
                self.running = False                # arrêter la boucle
                break

            # ── Changer le DAC si le slider a bougé ──
            # voltage_changed est mis à True par le callback du slider.
            # On envoie la nouvelle tension à l'Arduino avant le prochain scan.
            if self.voltage_changed:                # le slider a bougé ?
                self.current_voltage_mv = self.target_voltage_mv  # mettre à jour
                self.ctrl.set_bias_mv(self.current_voltage_mv)    # envoyer au DAC
                time.sleep(0.05)                    # 50 ms pour que le bias se stabilise
                self.voltage_changed = False         # reset du flag

            # ── FULLSCAN ──
            # Envoie "SET,FULLSCAN,0" à l'Arduino, reçoit la matrice 4×4
            result = self.ctrl.fullscan()           # faire un FULLSCAN complet
            if result is None:                      # si erreur (timeout, etc.)
                continue                            # réessayer

            # ── Stocker les résultats ──
            self.current_matrix = result["matrix"]  # mettre à jour la matrice partagée
            self.frame_count += 1                   # incrémenter le compteur
            t_now = time.time() - t0                # temps actuel relatif

            # Ajouter à l'historique (pour les graphiques temporels)
            self.time_history.append(t_now)         # timestamp
            self.voltage_history.append(self.current_voltage_mv)  # tension
            for c in range(4):                      # pour chaque canal
                for a in range(4):                  # pour chaque anode
                    self.pixel_history[(c, a)].append(self.current_matrix[c, a])  # courant

            # ── Écrire dans le CSV ──
            # Chaque ligne : frame, temps, tension, puis les 16 courants
            row = [self.frame_count, f"{t_now:.2f}", self.current_voltage_mv]
            for a in range(4):                      # pour chaque anode
                for c in range(4):                  # pour chaque canal
                    row.append(f"{self.current_matrix[c, a]:.2f}")  # courant formaté
            self.csv_writer.writerow(row)           # écrire la ligne
            self.csv_file.flush()                   # forcer l'écriture sur disque


    # ══════════════════════════════════════════════════════════
    #  INTERFACE GRAPHIQUE — Construction
    # ══════════════════════════════════════════════════════════
    #  Cette méthode crée la fenêtre matplotlib avec tous ses éléments :
    #  - Heatmap 4×4 coloré (en haut à gauche)
    #  - Graphique d'historique des pixels actifs (en haut à droite)
    #  - Slider de tension de bias (en bas à gauche)
    #  - Barre d'information (en bas à droite)
    #  - Animation qui rafraîchit l'affichage toutes les 250 ms

    def _build_gui(self):
        """Construit la fenêtre matplotlib avec heatmap + slider + historique."""

        # Créer la figure principale (fenêtre)
        self.fig = plt.figure(figsize=(15, 8))      # 15×8 pouces
        self.fig.canvas.manager.set_window_title("OPD Live — Heatmap + Bias Control")

        # ── Disposition de la fenêtre (GridSpec) ──
        # 2 lignes × 2 colonnes :
        #   Ligne 0 (ratio 6) : heatmap (gauche) + historique (droite)
        #   Ligne 1 (ratio 1) : slider (gauche) + info (droite)
        gs = self.fig.add_gridspec(
            2, 2,                                   # 2 lignes, 2 colonnes
            height_ratios=[6, 1],                   # ligne 0 = 6× plus haute
            width_ratios=[1.2, 1],                  # colonne gauche = 1.2× plus large
            hspace=0.35,                            # espace vertical
            wspace=0.3,                             # espace horizontal
            left=0.08, right=0.95,                  # marges horizontales
            top=0.92, bottom=0.08,                  # marges verticales
        )

        # Créer les 4 sous-zones
        self.ax_heat = self.fig.add_subplot(gs[0, 0])  # heatmap (haut gauche)
        self.ax_hist = self.fig.add_subplot(gs[0, 1])  # historique (haut droite)
        ax_slider = self.fig.add_subplot(gs[1, 0])     # slider (bas gauche)
        ax_btn = self.fig.add_subplot(gs[1, 1])        # info (bas droite)

        # Titre principal de la fenêtre
        self.fig.suptitle("OPD Acquisition System — Live", fontsize=14, fontweight="bold")

        # ── Configuration du heatmap ──
        # imshow() affiche une matrice 2D comme une image colorée.
        # cmap="RdBu_r" : rouge (positif) → blanc (zéro) → bleu (négatif)
        self.im = self.ax_heat.imshow(
            np.zeros((4, 4)),                       # matrice initiale (zéros)
            cmap="RdBu_r",                          # palette rouge-blanc-bleu
            aspect="equal",                         # cases carrées
            interpolation="nearest",                # pas de lissage
        )
        # Barre de couleur à droite du heatmap
        self.cbar = self.fig.colorbar(self.im, ax=self.ax_heat, label="nA", shrink=0.85)

        # Labels des axes du heatmap
        self.ax_heat.set_xticks(range(4))           # positions X
        self.ax_heat.set_xticklabels([f"Anode {i}" for i in range(4)], fontsize=9)
        self.ax_heat.set_yticks(range(4))           # positions Y
        self.ax_heat.set_yticklabels([f"Canal {i}" for i in range(4)], fontsize=9)

        # ── Annotations textuelles dans les cases ──
        # Un texte par case pour afficher la valeur numérique du courant
        self.texts = []                             # liste 2D des objets texte
        for i in range(4):                          # pour chaque canal (ligne)
            row = []
            for j in range(4):                      # pour chaque anode (colonne)
                t = self.ax_heat.text(
                    j, i,                           # position (x=anode, y=canal)
                    "—",                            # texte initial (tiret)
                    ha="center", va="center",       # centré dans la case
                    fontsize=9, fontweight="bold",   # police grasse
                    color="black",                  # couleur du texte
                )
                row.append(t)
            self.texts.append(row)

        # ── Configuration du graphique d'historique ──
        # Affiche l'évolution temporelle des 4 pixels les plus actifs
        self.ax_hist.set_xlabel("Temps (s)")        # label axe X
        self.ax_hist.set_ylabel("Courant (nA)")     # label axe Y
        self.ax_hist.set_title("Pixels actifs", fontsize=11)  # titre
        self.ax_hist.grid(True, alpha=0.3)          # grille légère

        # ── Slider de tension de bias ──
        # C'est un widget matplotlib interactif : l'utilisateur peut
        # glisser le curseur pour changer la tension de -500 à +2500 mV.
        # À chaque changement, _on_slider_change() est appelée.
        self.slider = Slider(
            ax_slider,                              # axes du slider
            "Bias (mV)",                            # label affiché
            valmin=-500,                            # valeur minimale
            valmax=2500,                            # valeur maximale
            valinit=0,                              # valeur initiale
            valstep=10,                             # pas de 10 mV
            color="#3498db",                         # couleur bleue
        )
        self.slider.on_changed(self._on_slider_change)  # connecter le callback

        # ── Zone d'information en bas à droite ──
        # On cache le subplot du bouton et on utilise un texte libre
        ax_btn.set_visible(False)                   # cacher la zone bouton
        self.info_text = self.fig.text(
            0.75, 0.04,                             # position (droite, bas)
            "En attente...",                         # texte initial
            ha="center", fontsize=10, style="italic",
        )

        # ── Gestion de la fermeture de la fenêtre ──
        # Quand l'utilisateur ferme la fenêtre, on arrête la mesure
        self.fig.canvas.mpl_connect("close_event", self._on_close)

        # ── Animation ──
        # FuncAnimation appelle _update_display() toutes les 250 ms.
        # C'est ce qui fait que le heatmap se met à jour en temps réel.
        self._last_drawn_frame = 0                  # dernière frame dessinée
        self.ani = animation.FuncAnimation(
            self.fig,                               # la figure à animer
            self._update_display,                   # fonction appelée à chaque tick
            interval=250,                           # intervalle en ms (4 refresh/s)
            blit=False,                             # redessiner tout
            cache_frame_data=False,                 # pas de cache
        )


    # ══════════════════════════════════════════════════════════
    #  CALLBACKS — Réactions aux événements utilisateur
    # ══════════════════════════════════════════════════════════

    # ── Callback du slider ───────────────────────────────────
    # Appelée automatiquement chaque fois que l'utilisateur bouge le slider.
    # Ne fait PAS directement la commande DAC (ce serait dans le thread
    # principal et bloquerait la GUI). Au lieu de ça, on met un flag
    # que le thread de mesure vérifiera avant le prochain FULLSCAN.

    def _on_slider_change(self, val):
        """Callback du slider — demande le changement de tension."""
        self.target_voltage_mv = int(val)           # stocker la valeur demandée
        self.voltage_changed = True                 # signaler au thread de mesure

    # ── Callback de fermeture ────────────────────────────────
    # Appelée quand l'utilisateur ferme la fenêtre matplotlib.
    # Met running=False pour que le thread de mesure s'arrête proprement.

    def _on_close(self, event):
        """Quand on ferme la fenêtre."""
        self.running = False                        # arrêter la boucle de mesure


    # ══════════════════════════════════════════════════════════
    #  MISE À JOUR DE L'AFFICHAGE (appelée par FuncAnimation)
    # ══════════════════════════════════════════════════════════
    #  Cette fonction est appelée toutes les 250 ms par FuncAnimation.
    #  Elle vérifie s'il y a une nouvelle frame (en comparant frame_count
    #  avec _last_drawn_frame), et si oui, met à jour :
    #    - Les couleurs et les textes du heatmap
    #    - Le graphique d'historique des pixels actifs
    #    - La barre d'information en bas

    def _update_display(self, _frame_num):
        """Mise à jour de l'affichage (appelée par FuncAnimation)."""

        # Vérifier s'il y a une nouvelle frame à dessiner
        if self.frame_count == self._last_drawn_frame:  # pas de nouvelle frame
            return                                  # rien à faire

        # Nouvelle frame disponible !
        self._last_drawn_frame = self.frame_count   # mémoriser
        matrix = self.current_matrix.copy()         # copier la matrice (thread-safe)

        # ── Mise à jour du heatmap ──
        # vmax = la valeur absolue maximale, pour centrer l'échelle autour de 0
        vmax = max(np.nanmax(np.abs(matrix)), 1.0)  # minimum 1.0 pour éviter /0
        self.im.set_data(matrix)                    # mettre à jour les données
        self.im.set_clim(-vmax, vmax)               # ajuster l'échelle de couleurs

        # Mettre à jour les annotations (valeurs dans les cases)
        for i in range(4):                          # pour chaque canal
            for j in range(4):                      # pour chaque anode
                val = matrix[i, j]                  # valeur du pixel
                # Format : entier si >1000 nA, sinon 1 décimale
                txt = f"{val:.0f}" if abs(val) > 1000 else f"{val:.1f}"
                self.texts[i][j].set_text(txt)      # mettre à jour le texte
                # Blanc sur fond foncé, noir sur fond clair
                self.texts[i][j].set_color("white" if abs(val) > vmax * 0.5 else "black")

        # Mettre à jour le titre avec la tension actuelle
        title = f"Matrice 4×4 — Bias = {self.current_voltage_mv} mV"
        self.ax_heat.set_title(title, fontsize=11)

        # ── Mise à jour du graphique d'historique ──
        # On affiche les 4 pixels avec la plus grande amplitude récente
        if len(self.time_history) > 2:              # au moins 3 points pour tracer
            # Calculer l'amplitude de chaque pixel sur les 50 dernières frames
            amplitudes = {}
            for key, vals in self.pixel_history.items():
                if vals:
                    amplitudes[key] = max(abs(v) for v in vals[-50:])

            # Trier par amplitude et garder les 4 plus grands
            top_pixels = sorted(amplitudes, key=amplitudes.get, reverse=True)[:4]

            # Effacer et redessiner le graphique
            self.ax_hist.cla()                      # effacer
            self.ax_hist.set_xlabel("Temps (s)")    # remettre le label X
            self.ax_hist.set_ylabel("Courant (nA)") # remettre le label Y
            self.ax_hist.set_title("Pixels actifs", fontsize=11)  # titre
            self.ax_hist.grid(True, alpha=0.3)      # grille

            # Tracer les 4 courbes avec des couleurs distinctes
            colors = ["#e74c3c", "#3498db", "#2ecc71", "#f39c12"]  # rouge, bleu, vert, orange
            for idx, key in enumerate(top_pixels):
                c, a = key                          # canal et anode du pixel
                # Limiter à 100 points pour la performance
                t = self.time_history[-100:]         # timestamps
                v = self.pixel_history[key][-100:]   # courants
                self.ax_hist.plot(
                    t, v,                           # données X, Y
                    color=colors[idx],               # couleur
                    linewidth=1.5,                  # épaisseur
                    label=f"C{c}-A{a}",             # légende (ex: "C2-A1")
                )

            # Légende compacte
            self.ax_hist.legend(loc="upper right", fontsize=8)

        # ── Mise à jour de la barre d'information ──
        # Affiche : état, frame, temps, fps, et tension
        fps = self.frame_count / max(self.elapsed_s, 0.1)  # frames par seconde
        duration_str = f"/ {self.duration}s" if self.duration > 0 else "(∞)"  # durée ou infini
        status = "●" if self.running else "■"       # ● = en cours, ■ = arrêté
        self.info_text.set_text(
            f"{status} Frame {self.frame_count} | "         # numéro de frame
            f"t = {self.elapsed_s:.1f}s {duration_str} | "   # temps écoulé
            f"{fps:.1f} fps | "                              # vitesse
            f"Bias = {self.current_voltage_mv} mV"           # tension actuelle
        )


# ══════════════════════════════════════════════════════════════
#  Point d'entrée du programme
# ══════════════════════════════════════════════════════════════
#  Ce bloc s'exécute quand on lance "python opd_live_gui.py".
#  Il lit les arguments de la ligne de commande :
#    argv[1] = durée en secondes (optionnel, défaut 60)
#    argv[2] = port COM (optionnel, auto-détecté par défaut)
#
#  Validation : la durée doit être un entier. Si l'utilisateur
#  tape "1.2" ou "abc", on affiche un message d'erreur clair
#  au lieu de crasher avec un traceback Python incompréhensible.

if __name__ == "__main__":
    duration = 60                                   # durée par défaut : 60 secondes
    port = None                                     # port par défaut : auto-détection

    # Lire le premier argument (durée)
    if len(sys.argv) > 1:                           # si un argument est donné
        try:
            duration = int(sys.argv[1])             # essayer de convertir en entier
        except ValueError:                          # échec (ex: "1.2", "abc")
            # Afficher un message d'erreur clair
            print(f"[ERREUR] La durée doit être un nombre entier (int), reçu : '{sys.argv[1]}'")
            print(f"  Exemples valides : python opd_live_gui.py 60")
            print(f"                     python opd_live_gui.py 120 COM3")
            sys.exit(1)                             # quitter avec code d'erreur

    # Lire le deuxième argument (port COM)
    if len(sys.argv) > 2:                           # si un 2ème argument est donné
        port = sys.argv[2]                          # l'utiliser comme port

    # Afficher la configuration choisie
    print(f"[CONFIG] Durée = {duration}s" + (f" | Port = {port}" if port else " (auto)"))

    # Créer l'interface et la lancer
    gui = OPDLiveGUI(duration_seconds=duration, port=port)  # créer l'objet GUI
    gui.start()                                     # lancer (bloquant jusqu'à fermeture)