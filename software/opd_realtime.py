# ================================================================
#  OPD Live Heatmap — Visualisation temps réel pendant STREAM
# ================================================================
#  Ce programme Python se connecte à l'Arduino via le port série USB
#  et lance une commande STREAM pour recevoir des mesures en continu.
#  Il affiche deux choses en temps réel :
#    1. Un heatmap 4×4 coloré (courant de chaque pixel en nA)
#    2. Quatre graphiques temporels (un par canal, montrant l'évolution
#       du courant sur les 4 anodes au fil du temps)
#  Toutes les données sont automatiquement sauvegardées dans un CSV.
#
#  Usage :
#    python opd_live_heatmap.py              → 60 secondes par défaut
#    python opd_live_heatmap.py 120          → 120 secondes
#    python opd_live_heatmap.py 0            → infini (fermer la fenêtre pour arrêter)
# ================================================================

# ── Imports ──────────────────────────────────────────────────
# Ce sont les bibliothèques externes nécessaires au fonctionnement.
# sys          : pour lire les arguments de la ligne de commande (durée, port)
# time         : pour les pauses (time.sleep) en attendant la fin du stream
# numpy        : pour manipuler la matrice 4×4 de données (calculs, reshape)
# matplotlib   : pour dessiner le heatmap et les graphiques en temps réel
# animation    : sous-module de matplotlib qui permet de rafraîchir l'affichage
# datetime     : pour horodater les fichiers CSV (non utilisé directement ici)
# OPDController: notre classe maison qui gère la communication série avec l'Arduino

import sys                                          # arguments ligne de commande
import time                                         # fonctions de temporisation
import numpy as np                                  # calcul matriciel
import matplotlib.pyplot as plt                     # création de figures et graphiques
import matplotlib.animation as animation            # animation temps réel des graphiques
from datetime import datetime                       # horodatage (utilisé dans OPDController)
from opd_controller import OPDController          # notre contrôleur Arduino

# ── Constante de résistance ──────────────────────────────────
# C'est la résistance de test branchée sur le canal 2.
# Elle sert à calculer la tension : V = I × R
# 32.5 kΩ = 32500 Ω. On la garde en kΩ pour simplifier le calcul.
R_KOHM = 32.5  # résistance de test en kilo-ohms


# ================================================================
#  Fonction utilitaire : affichage console de la matrice
# ================================================================
# Cette fonction affiche une matrice 4×4 dans le terminal de manière
# formatée, avec les noms des canaux (lignes) et anodes (colonnes).
# Elle est appelée à la fin du programme pour montrer la dernière
# frame mesurée avant la déconnexion.

def print_matrix(matrix, title=""):
    """Affiche une matrice 4×4 formatée comme l'Arduino."""
    if title:                                       # si un titre est donné
        print(f"\n── {title} ──")                   # afficher le titre encadré
    # En-tête des colonnes : Anode0, Anode1, Anode2, Anode3
    print(f"{'':>10} {'Anode0':>10} {'Anode1':>10} {'Anode2':>10} {'Anode3':>10}")
    for ch in range(4):                             # pour chaque canal (ligne)
        # Formater les 4 valeurs de la ligne avec 2 décimales, alignées à droite
        vals = "".join(f"{matrix[ch, a]:>10.2f}" for a in range(4))
        print(f"Canal{ch}    {vals}")               # afficher la ligne


# ================================================================
#  Fonction principale : heatmap en temps réel
# ================================================================
# C'est le cœur du programme. Elle fait dans l'ordre :
#   1. Se connecte à l'Arduino
#   2. Crée la fenêtre matplotlib avec le heatmap et les graphiques
#   3. Lance le STREAM (l'Arduino envoie des mesures en boucle)
#   4. Met à jour l'affichage à chaque nouvelle frame reçue
#   5. Quand c'est fini, affiche le résumé et se déconnecte

def run_live_heatmap(duration_seconds=60, port=None):

    # ── Étape 1 : Connexion à l'Arduino ───────────────────
    # On crée un objet OPDController qui gère toute la communication.
    # Si aucun port n'est spécifié, il détecte automatiquement l'Arduino.
    ctrl = OPDController(port=port)                 # créer le contrôleur
    ctrl.connect()                                  # ouvrir le port série + attendre READY

    # Test PING : on vérifie que l'Arduino répond avant de commencer.
    # Ce n'est pas obligatoire (on continue même si ça échoue).
    if ctrl.ping():                                 # envoyer PING, attendre PONG
        print("[OK] PING → PONG")                   # Arduino a répondu
    else:
        print("[WARN] PING sans réponse — on continue.")  # pas de réponse, pas grave

    # ── Étape 2 : Créer la fenêtre matplotlib ─────────────
    # On crée une figure de 16×9 pouces (grande fenêtre) avec un titre.
    fig = plt.figure(figsize=(16, 9))               # créer la fenêtre
    fig.canvas.manager.set_window_title("OPD Live — 16 pixels")  # titre de la fenêtre OS

    # Disposition de la fenêtre avec GridSpec :
    # - 4 lignes, 2 colonnes
    # - Colonne gauche (ratio 1)   : le heatmap, qui occupe les 4 lignes
    # - Colonne droite (ratio 1.5) : 4 sous-graphes, un par ligne (un par canal)
    gs = fig.add_gridspec(
        4, 2,                                       # 4 lignes × 2 colonnes
        width_ratios=[1, 1.5],                      # droite 1.5× plus large que gauche
        hspace=0.4,                                 # espace vertical entre sous-graphes
        wspace=0.3,                                 # espace horizontal entre colonnes
        left=0.06, right=0.97,                      # marges horizontales
        top=0.93, bottom=0.07,                      # marges verticales
    )

    # Le heatmap occupe TOUTE la colonne gauche (les 4 lignes fusionnées)
    ax_heat = fig.add_subplot(gs[:, 0])             # gs[:, 0] = toutes les lignes, colonne 0

    # Les 4 sous-graphes temporels occupent chacun une ligne de la colonne droite
    ax_ch = [fig.add_subplot(gs[i, 1]) for i in range(4)]  # Canal 0, 1, 2, 3

    # Titre principal de la figure
    fig.suptitle("OPD Acquisition — Live (16 pixels)", fontsize=14, fontweight="bold")

    # ── Configuration du heatmap ──────────────────────────
    # imshow() affiche une matrice 2D comme une image colorée.
    # cmap="RdBu_r" = colormap Rouge-Blanc-Bleu inversé :
    #   - rouge = valeurs positives (courant positif)
    #   - blanc = zéro
    #   - bleu  = valeurs négatives (courant négatif)
    matrix = np.zeros((4, 4))                       # matrice initiale remplie de zéros
    im = ax_heat.imshow(                            # créer l'image heatmap
        matrix,                                     # données initiales
        cmap="RdBu_r",                              # palette de couleurs
        aspect="equal",                             # cases carrées
        interpolation="nearest",                    # pas de lissage entre cases
    )
    # Barre de couleur à droite du heatmap pour lire l'échelle
    cbar = fig.colorbar(im, ax=ax_heat, label="Courant (nA)", shrink=0.8)

    # Labels des axes du heatmap
    ax_heat.set_xticks(range(4))                    # positions des ticks en X
    ax_heat.set_xticklabels([f"Anode {i}" for i in range(4)], fontsize=9)  # noms
    ax_heat.set_yticks(range(4))                    # positions des ticks en Y
    ax_heat.set_yticklabels([f"Canal {i}" for i in range(4)], fontsize=9)  # noms
    ax_heat.set_title("Matrice 4×4")                # titre du heatmap

    # ── Annotations textuelles dans les cases du heatmap ──
    # On place un texte au centre de chaque case pour afficher la valeur numérique.
    # texts[i][j] correspond à la case Canal i, Anode j.
    texts = []                                      # liste 2D des objets texte
    for i in range(4):                              # pour chaque canal (ligne)
        row = []                                    # une ligne de textes
        for j in range(4):                          # pour chaque anode (colonne)
            t = ax_heat.text(                       # créer un texte dans la case
                j, i,                               # position (x=anode, y=canal)
                "—",                                # texte initial (tiret = pas de données)
                ha="center", va="center",           # centré horizontalement et verticalement
                fontsize=9, fontweight="bold",       # police grasse taille 9
                color="black",                      # couleur du texte
            )
            row.append(t)                           # ajouter à la ligne
        texts.append(row)                           # ajouter la ligne à la liste 2D

    # ── Configuration des 4 sous-graphes temporels ────────
    # Chaque sous-graphe montre l'évolution temporelle des 4 anodes
    # pour un canal donné. Les couleurs sont fixes :
    #   rouge  = Anode 0
    #   bleu   = Anode 1
    #   vert   = Anode 2
    #   orange = Anode 3
    colors_anode = ["#e74c3c", "#3498db", "#2ecc71", "#f39c12"]

    for ch in range(4):                             # pour chaque canal
        ax_ch[ch].set_ylabel("nA", fontsize=8)      # label axe Y (unité)
        ax_ch[ch].set_title(                        # titre du sous-graphe
            f"Canal {ch}",
            fontsize=10, fontweight="bold", loc="left",  # aligné à gauche
        )
        ax_ch[ch].grid(True, alpha=0.3)             # grille légère pour la lisibilité
        ax_ch[ch].tick_params(labelsize=8)          # taille des chiffres sur les axes
        if ch < 3:                                  # pour les 3 premiers sous-graphes
            ax_ch[ch].set_xticklabels([])           # masquer les labels X (éviter la répétition)
        else:                                       # pour le dernier sous-graphe (Canal 3)
            ax_ch[ch].set_xlabel("Temps (s)", fontsize=9)  # afficher "Temps (s)"

    # ── Structures de données pour l'historique ───────────
    # pixel_history stocke l'historique de chaque pixel (16 au total).
    # La clé est un tuple (canal, anode), la valeur est une liste de floats.
    # time_history stocke les timestamps correspondants.
    pixel_history = {(c, a): [] for c in range(4) for a in range(4)}  # 16 listes vides
    time_history = []                               # liste des temps en secondes

    # ── Barre d'information en bas de la fenêtre ─────────
    # Ce texte est mis à jour à chaque frame pour montrer :
    # le numéro de frame, le temps écoulé, le fps, et la tension calculée.
    info_text = fig.text(
        0.5, 0.01,                                  # position (centré en X, tout en bas)
        f"Durée : {duration_seconds}s | En attente...",  # texte initial
        ha="center", fontsize=10, style="italic",   # centré, italique
    )

    # ── Étape 3 : Lancer le STREAM ────────────────────────
    # start_stream() envoie "SET,STREAM,<secondes>" à l'Arduino.
    # L'Arduino commence à envoyer des lignes DATA en boucle.
    # La lecture se fait dans un thread séparé (en arrière-plan).
    # filepath = le chemin du fichier CSV créé automatiquement.
    filepath = ctrl.start_stream(duration_seconds)  # lancer le streaming

    # ── Étape 4 : Animation — mise à jour de l'affichage ──
    # FuncAnimation appelle la fonction update() toutes les 250 ms.
    # À chaque appel, on vérifie s'il y a une nouvelle frame et on
    # met à jour le heatmap et les graphiques.
    frame_counter = [0]                             # compteur de la dernière frame dessinée
    MAX_POINTS = 200                                # nb max de points affichés (performance)

    def update(frame_num):
        """Fonction appelée par FuncAnimation à chaque rafraîchissement."""

        # ── Vérifier si le stream est terminé ──
        # Si le stream est fini ET qu'on a déjà dessiné au moins une frame,
        # on affiche le message de fin et on arrête de mettre à jour.
        if not ctrl.is_busy and frame_counter[0] > 0:
            info_text.set_text(                     # mettre à jour le texte d'info
                f"Terminé — {ctrl.last_frame_id} frames | Fichier : {filepath}"
            )
            return                                  # ne rien faire de plus

        # ── Vérifier s'il y a une nouvelle frame ──
        # ctrl.last_frame_id est mis à jour par le thread de lecture.
        # Si c'est le même numéro que la dernière fois, pas de nouvelle donnée.
        current_frame = ctrl.last_frame_id          # lire le numéro de frame actuel
        if current_frame == frame_counter[0]:       # si pas de changement
            return                                  # rien à faire

        # ── Nouvelle frame disponible ! ──
        frame_counter[0] = current_frame            # mémoriser le numéro
        mat = ctrl.last_matrix.copy()               # copier la matrice 4×4 (thread-safe)
        elapsed = ctrl.last_time_ms / 1000.0        # temps écoulé en secondes

        # ── Mise à jour du heatmap ──
        # vmax = la valeur absolue maximale dans la matrice.
        # On l'utilise pour centrer l'échelle de couleurs autour de 0.
        vmax = max(np.nanmax(np.abs(mat)), 1.0)     # au minimum 1.0 pour éviter /0
        im.set_data(mat)                            # mettre à jour les données de l'image
        im.set_clim(-vmax, vmax)                    # ajuster l'échelle de couleurs

        # Mettre à jour les annotations (valeurs numériques dans chaque case)
        for i in range(4):                          # pour chaque canal
            for j in range(4):                      # pour chaque anode
                val = mat[i, j]                     # valeur du pixel
                # Formater : entier si > 1000, sinon 1 décimale
                txt = f"{val:.0f}" if abs(val) > 1000 else f"{val:.1f}"
                texts[i][j].set_text(txt)           # mettre à jour le texte
                # Couleur du texte : blanc sur fond foncé, noir sur fond clair
                texts[i][j].set_color("white" if abs(val) > vmax * 0.5 else "black")

        # ── Mise à jour de l'historique ──
        # On ajoute le temps actuel et les 16 valeurs de la frame.
        time_history.append(elapsed)                # ajouter le timestamp
        for c in range(4):                          # pour chaque canal
            for a in range(4):                      # pour chaque anode
                pixel_history[(c, a)].append(mat[c, a])  # ajouter la valeur

        # Limiter le nombre de points affichés pour garder la fluidité.
        # On ne garde que les MAX_POINTS derniers points.
        t_plot = time_history[-MAX_POINTS:]         # timestamps à afficher

        # ── Redessiner les 4 sous-graphes ──
        # On efface (cla) et redessine à chaque frame. C'est simple mais
        # un peu lent. Pour un affichage plus rapide, on pourrait utiliser
        # set_data() sur des lignes pré-créées, mais c'est plus complexe.
        for ch in range(4):                         # pour chaque canal
            ax_ch[ch].cla()                         # effacer le graphe
            ax_ch[ch].set_title(                    # remettre le titre
                f"Canal {ch}",
                fontsize=10, fontweight="bold", loc="left",
            )
            ax_ch[ch].grid(True, alpha=0.3)         # remettre la grille
            ax_ch[ch].tick_params(labelsize=8)      # taille des labels

            # Dessiner les 4 courbes (une par anode) pour ce canal
            for a in range(4):                      # pour chaque anode
                data = pixel_history[(ch, a)][-MAX_POINTS:]  # données à afficher
                ax_ch[ch].plot(                     # tracer la courbe
                    t_plot,                         # axe X = temps
                    data,                           # axe Y = courant en nA
                    color=colors_anode[a],           # couleur de l'anode
                    linewidth=1.2,                  # épaisseur de la ligne
                    label=f"A{a}",                  # étiquette pour la légende
                )

            # Légende compacte en haut à droite du sous-graphe
            ax_ch[ch].legend(
                loc="upper right",                  # position
                fontsize=7,                         # petite police
                ncol=4,                             # 4 colonnes (A0 A1 A2 A3 sur une ligne)
                framealpha=0.7,                     # fond semi-transparent
                handlelength=1,                     # petits traits de couleur
                columnspacing=0.8,                  # espacement entre colonnes
            )

            # Masquer les labels X sauf pour le dernier sous-graphe
            if ch < 3:                              # Canal 0, 1, 2
                ax_ch[ch].set_xticklabels([])       # pas de labels X
            else:                                   # Canal 3 (le dernier)
                ax_ch[ch].set_xlabel("Temps (s)", fontsize=9)  # afficher "Temps (s)"

        # ── Calcul de la tension mesurée ──
        # On prend le Canal 2 (là où la résistance 32.5 kΩ est branchée).
        # On cherche l'anode avec le courant le plus fort (c'est celle
        # connectée à la résistance). Puis on calcule V = I × R.
        # Formule : V (mV) = |I (nA)| × R (kΩ) / 1000
        i_ch2 = mat[2, :]                          # ligne Canal 2, toutes les anodes
        idx_max = np.argmax(np.abs(i_ch2))          # index de l'anode la plus active
        i_nA = i_ch2[idx_max]                       # courant en nA de cette anode
        v_mV = abs(i_nA) * R_KOHM / 1000.0         # tension calculée en mV

        # ── Mise à jour de la barre d'info ──
        # On affiche : numéro de frame, temps, fps, et tension calculée
        info_text.set_text(
            f"Frame {current_frame} | "                         # numéro de frame
            f"t = {elapsed:.1f}s / {duration_seconds}s | "      # temps écoulé / total
            f"~{current_frame / max(elapsed, 0.1):.1f} fps | "  # frames par seconde
            f"V = {v_mV:.2f} mV  "                              # tension calculée
            f"(C2-A{idx_max}: {i_nA:.1f} nA × {R_KOHM} kΩ)"    # détail du calcul
        )
    # ── Fin de la fonction update() ──

    # ── Lancer l'animation ────────────────────────────────
    # FuncAnimation appelle update() toutes les 250 ms (4 fois par seconde).
    # blit=False signifie qu'on redessine tout à chaque frame (plus simple).
    # cache_frame_data=False évite de stocker les frames en mémoire.
    ani = animation.FuncAnimation(
        fig,                                        # la figure à animer
        update,                                     # la fonction à appeler
        interval=250,                               # intervalle en ms entre chaque appel
        blit=False,                                 # redessiner tout (pas de cache)
        cache_frame_data=False,                     # ne pas cacher les données
    )

    # ── Gestion de la fermeture de la fenêtre ─────────────
    # Quand l'utilisateur ferme la fenêtre, on envoie STOP à l'Arduino
    # pour qu'il arrête le STREAM proprement.
    def on_close(event):
        """Appelée automatiquement quand la fenêtre est fermée."""
        if ctrl.is_busy:                            # si le stream est encore actif
            ctrl.stop_stream()                      # envoyer STOP à l'Arduino

    fig.canvas.mpl_connect("close_event", on_close) # connecter l'événement

    # ── Afficher la fenêtre (bloquant) ────────────────────
    # plt.show() bloque ici jusqu'à ce que l'utilisateur ferme la fenêtre.
    # Pendant ce temps, FuncAnimation appelle update() en boucle.
    print("[HEATMAP] Fenêtre ouverte — fermer pour arrêter.")
    plt.show()                                      # BLOQUANT — attend la fermeture

    # ── Étape 5 : Nettoyage après fermeture ───────────────
    # On attend que le thread de lecture série se termine proprement.
    while ctrl.is_busy:                             # tant que le stream tourne
        time.sleep(0.5)                             # attendre 500 ms

    # Afficher le résumé dans le terminal
    print(f"\n[RÉSULTAT] {ctrl.last_frame_id} frames enregistrées")
    print(f"[RÉSULTAT] CSV : {filepath}")

    # Afficher la dernière matrice mesurée dans le terminal
    if ctrl.last_frame_id > 0:                      # si au moins une frame a été reçue
        print_matrix(ctrl.last_matrix, "Dernière frame")

    ctrl.disconnect()                               # fermer le port série


# ================================================================
#  Point d'entrée du programme
# ================================================================
# Ce bloc s'exécute seulement quand on lance le fichier directement
# (pas quand on l'importe comme module dans un autre fichier).
# Il lit les arguments de la ligne de commande :
#   argv[1] = durée en secondes (optionnel, défaut 60)
#   argv[2] = port COM (optionnel, auto-détecté par défaut)

if __name__ == "__main__":
    duration = 60                                   # durée par défaut : 60 secondes
    port = None                                     # port par défaut : auto-détection

    # Lire le premier argument (durée)
    if len(sys.argv) > 1:                           # si un argument est donné
        try:
            duration = int(sys.argv[1])             # essayer de le convertir en entier
        except ValueError:                          # si ça échoue (ex: "1.2", "abc")
            # Afficher un message d'erreur clair et quitter
            print(f"[ERREUR] La durée doit être un nombre entier (int), reçu : '{sys.argv[1]}'")
            print(f"  Exemples : python opd_live_heatmap.py 60")
            sys.exit(1)                             # quitter avec code d'erreur 1

    # Lire le deuxième argument (port COM)
    if len(sys.argv) > 2:                           # si un deuxième argument est donné
        port = sys.argv[2]                          # l'utiliser comme port (ex: "COM3")

    # Afficher la configuration choisie
    print(f"[CONFIG] Durée = {duration}s" + (f" | Port = {port}" if port else " (auto)"))

    # Lancer le programme principal
    run_live_heatmap(duration_seconds=duration, port=port)
