# ================================================================
#  OPD Acquisition GUI v3
# ================================================================
#  - Heatmap gris (blanc=lumière, noir=pas de lumière)
#  - 4 graphes séparés (un par canal C0..C3), chacun avec A0..A3
#  - Start/Stop reprend là où on s'est arrêté (temps cumulatif)
#  - Sauvegarde manuelle via bouton Save
#
#  Usage :  python opd_gui_tk.py
# ================================================================

import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import os, csv, time, threading
import numpy as np
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from datetime import datetime
from opd_controller import OPDController

CHANNEL_COLORS = ["#e74c3c", "#3498db", "#2ecc71", "#9b59b6"]
ANODE_COLORS = {
    0: ["#e74c3c", "#c0392b", "#ff6b6b", "#a93226"],
    1: ["#3498db", "#2980b9", "#5dade2", "#1f618d"],
    2: ["#2ecc71", "#27ae60", "#58d68d", "#1e8449"],
    3: ["#9b59b6", "#8e44ad", "#bb8fce", "#6c3483"],
}
LINE_STYLES = ["-", "--", "-.", ":"]


class OPDAcquisitionGUI:

    def __init__(self, root):
        self.root = root
        self.root.title("OPD Acquisition System")
        self.root.protocol("WM_DELETE_WINDOW", self._on_quit)
        self.root.minsize(1350, 800)

        # ── État ──
        self.ctrl = None
        self.running = False
        self.connected = False
        self.frame_count = 0
        self.elapsed_s = 0.0              # temps CUMULATIF (survit au Stop)
        self.current_matrix = np.zeros((4, 4))
        self.current_voltage_mv = 0
        self.target_voltage_mv = 0
        self.voltage_changed = False
        self.time_history = []
        self.voltage_history = []
        self.pixel_history = {(c, a): [] for c in range(4) for a in range(4)}
        self._update_job = None
        self._last_drawn_frame = 0

        # ── Tkinter vars ──
        self.var_folder   = tk.StringVar(value=os.path.join(os.getcwd(), "mesures"))
        self.var_filename = tk.StringVar(value="opd_acquisition")
        self.var_bias     = tk.StringVar(value="0")
        self.var_interval = tk.StringVar(value="150")
        self.var_duration = tk.StringVar(value="60")
        self.var_status   = tk.StringVar(value="Déconnecté")

        self._build_gui()

    # ══════════════════════════════════════════════════════════
    #  GUI
    # ══════════════════════════════════════════════════════════

    def _build_gui(self):
        style = ttk.Style()
        style.configure("Status.TLabel", font=("Arial", 10))

        main = ttk.PanedWindow(self.root, orient=tk.HORIZONTAL)
        main.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        left  = ttk.Frame(main, width=320)
        right = ttk.Frame(main)
        main.add(left,  weight=0)
        main.add(right, weight=1)

        row = 0

        # ── Connexion ──
        f = ttk.LabelFrame(left, text="Connexion", padding=8)
        f.grid(row=row, column=0, sticky="ew", padx=5, pady=(5,2)); row += 1
        self.btn_connect = ttk.Button(f, text="Connecter Arduino",
                                       command=self._on_connect)
        self.btn_connect.pack(fill=tk.X)
        self.lbl_conn = ttk.Label(f, text="⊘ Déconnecté", foreground="gray")
        self.lbl_conn.pack(pady=(4,0))

        # ── Fichier ──
        f = ttk.LabelFrame(left, text="Fichier de sortie", padding=8)
        f.grid(row=row, column=0, sticky="ew", padx=5, pady=2); row += 1
        ttk.Label(f, text="Dossier :").pack(anchor="w")
        fr = ttk.Frame(f); fr.pack(fill=tk.X, pady=(0,4))
        ttk.Entry(fr, textvariable=self.var_folder, width=25).pack(
            side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Button(fr, text="Parcourir", command=self._on_browse, width=9).pack(
            side=tk.RIGHT, padx=(4,0))
        ttk.Label(f, text="Nom du fichier (.csv) :").pack(anchor="w")
        ttk.Entry(f, textvariable=self.var_filename).pack(fill=tk.X)

        # ── Paramètres ──
        f = ttk.LabelFrame(left, text="Paramètres d'acquisition", padding=8)
        f.grid(row=row, column=0, sticky="ew", padx=5, pady=2); row += 1

        ttk.Label(f, text="Tension de bias (mV) :").grid(row=0, column=0, sticky="w")
        ttk.Label(f, text="−2500 à +2500", foreground="gray",
                  font=("Arial",8)).grid(row=0, column=1, sticky="e")
        ttk.Entry(f, textvariable=self.var_bias, width=12).grid(
            row=1, column=0, columnspan=2, sticky="ew", pady=(0,4))
        ttk.Button(f, text="Appliquer bias", command=self._on_apply_bias).grid(
            row=2, column=0, columnspan=2, sticky="ew", pady=(0,6))
        ttk.Separator(f, orient="horizontal").grid(
            row=3, column=0, columnspan=2, sticky="ew", pady=4)

        ttk.Label(f, text="Intervalle entre scans (ms) :").grid(
            row=4, column=0, sticky="w")
        ttk.Label(f, text="min : 150", foreground="gray",
                  font=("Arial",8)).grid(row=4, column=1, sticky="e")
        ttk.Entry(f, textvariable=self.var_interval, width=12).grid(
            row=5, column=0, columnspan=2, sticky="ew", pady=(0,4))

        ttk.Label(f, text="Durée d'acquisition (s) :").grid(
            row=6, column=0, sticky="w")
        ttk.Label(f, text="0 = infini", foreground="gray",
                  font=("Arial",8)).grid(row=6, column=1, sticky="e")
        ttk.Entry(f, textvariable=self.var_duration, width=12).grid(
            row=7, column=0, columnspan=2, sticky="ew")
        f.columnconfigure(0, weight=1)
        f.columnconfigure(1, weight=1)

        # ── Contrôle ──
        f = ttk.LabelFrame(left, text="Contrôle", padding=8)
        f.grid(row=row, column=0, sticky="ew", padx=5, pady=2); row += 1

        self.btn_start = ttk.Button(f, text="▶  Démarrer", command=self._on_start)
        self.btn_start.pack(fill=tk.X, pady=(0,4))
        self.btn_stop = ttk.Button(f, text="■  Arrêter", command=self._on_stop,
                                    state="disabled")
        self.btn_stop.pack(fill=tk.X, pady=(0,4))
        self.btn_reset = ttk.Button(f, text="↺  Nouvelle mesure",
                                     command=self._on_reset)
        self.btn_reset.pack(fill=tk.X, pady=(0,4))

        ttk.Separator(f, orient="horizontal").pack(fill=tk.X, pady=4)

        self.btn_save = ttk.Button(f, text="💾  Sauvegarder CSV",
                                    command=self._on_save)
        self.btn_save.pack(fill=tk.X, pady=(0,4))

        ttk.Separator(f, orient="horizontal").pack(fill=tk.X, pady=4)

        ttk.Button(f, text="✕  Quitter", command=self._on_quit).pack(fill=tk.X)

        # ── État ──
        f = ttk.LabelFrame(left, text="État", padding=8)
        f.grid(row=row, column=0, sticky="ew", padx=5, pady=2); row += 1
        ttk.Label(f, textvariable=self.var_status, wraplength=280,
                  style="Status.TLabel").pack(fill=tk.X)

        left.columnconfigure(0, weight=1)

        # ══════════════════════════════════════════════════════
        #  GRAPHIQUES : heatmap (gauche) + 4 plots C0..C3 (droite)
        # ══════════════════════════════════════════════════════
        self.fig = Figure(figsize=(11, 8), dpi=100)
        self.fig.set_facecolor("#f0f0f0")

        gs = self.fig.add_gridspec(
            4, 2, width_ratios=[1, 1.6],
            hspace=0.45, wspace=0.30,
            left=0.06, right=0.97, top=0.93, bottom=0.06)

        # Heatmap : colonne gauche, 4 lignes fusionnées
        self.ax_heat = self.fig.add_subplot(gs[:, 0])

        # 4 plots : un par canal, colonne droite
        self.ax_ch = [self.fig.add_subplot(gs[i, 1]) for i in range(4)]

        self.fig.suptitle("OPD Acquisition — Temps réel", fontsize=13,
                          fontweight="bold")

        # ── Heatmap gris ──
        self.im = self.ax_heat.imshow(
            np.zeros((4, 4)), cmap="gray", aspect="equal",
            interpolation="nearest", vmin=0, vmax=1)
        self.cbar = self.fig.colorbar(self.im, ax=self.ax_heat,
                                       label="| I | (nA)", shrink=0.75)
        self.ax_heat.set_xticks(range(4))
        self.ax_heat.set_xticklabels([f"A{i}" for i in range(4)], fontsize=9)
        self.ax_heat.set_yticks(range(4))
        self.ax_heat.set_yticklabels([f"C{i}" for i in range(4)], fontsize=9)
        self.ax_heat.set_title("Matrice 4×4", fontsize=11)

        self.texts = []
        for i in range(4):
            rr = []
            for j in range(4):
                t = self.ax_heat.text(j, i, "—", ha="center", va="center",
                                       fontsize=9, fontweight="bold", color="lime")
                rr.append(t)
            self.texts.append(rr)

        # ── 4 sous-graphes C0..C3 ──
        for ch in range(4):
            ax = self.ax_ch[ch]
            ax.set_title(f"Canal {ch}", fontsize=10, fontweight="bold", loc="left",
                         color=CHANNEL_COLORS[ch])
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
            if ch < 3:
                ax.set_xticklabels([])
            else:
                ax.set_xlabel("Temps (s)", fontsize=9)

        # Info
        self.info_text = self.fig.text(0.5, 0.01, "En attente...",
                                        ha="center", fontsize=9,
                                        style="italic", color="gray")

        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        self.canvas.draw()

    # ══════════════════════════════════════════════════════════
    #  CALLBACKS
    # ══════════════════════════════════════════════════════════

    def _on_connect(self):
        if self.connected:
            if self.running: self._on_stop(); time.sleep(0.5)
            if self.ctrl: self.ctrl.disconnect()
            self.connected = False; self.ctrl = None
            self.btn_connect.config(text="Connecter Arduino")
            self.lbl_conn.config(text="⊘ Déconnecté", foreground="gray")
            self.var_status.set("Déconnecté."); return

        self.var_status.set("Connexion en cours..."); self.root.update()
        try:
            self.ctrl = OPDController()
            self.ctrl.connect()
            pong = None
            if hasattr(self.ctrl, 'ping'):
                try:    pong = self.ctrl.ping()
                except: pong = False
            self.connected = True
            self.btn_connect.config(text="Déconnecter")
            if pong:
                self.lbl_conn.config(text="● Connecté — PONG OK", foreground="green")
            elif pong is None:
                self.lbl_conn.config(text="● Connecté", foreground="green")
            else:
                self.lbl_conn.config(text="● Connecté — PING timeout",
                                      foreground="orange")
            self.var_status.set(f"Connecté sur {self.ctrl.port}.")
        except Exception as e:
            messagebox.showerror("Erreur de connexion", str(e))
            self.var_status.set(f"Erreur : {e}"); self.ctrl = None

    def _on_browse(self):
        d = filedialog.askdirectory(initialdir=self.var_folder.get())
        if d: self.var_folder.set(d)

    def _send_bias(self, mv):
        if hasattr(self.ctrl, 'set_bias_mv'):
            self.ctrl.set_bias_mv(mv)
        else:
            self.ctrl.set_dac(max(0, min(4095, int((mv + 2000) / 2.54))))

    def _on_apply_bias(self):
        if not self.connected:
            messagebox.showwarning("Non connecté", "Connectez d'abord."); return
        try:    mv = float(self.var_bias.get())
        except: messagebox.showerror("Erreur", "Nombre requis."); return
        if not -2500 <= mv <= 2500:
            messagebox.showerror("Hors plage", "−2500 à +2500 mV."); return
        mv = int(mv)
        self.target_voltage_mv = mv
        if self.running:
            self.voltage_changed = True
            self.var_status.set(f"Bias → {mv} mV (prochain scan).")
        else:
            try:
                self._send_bias(mv); self.current_voltage_mv = mv
                self.var_status.set(f"Bias appliqué : {mv} mV.")
            except Exception as e:
                messagebox.showerror("Erreur DAC", str(e))

    # ── START (reprend là où on s'est arrêté) ──
    def _on_start(self):
        if not self.connected:
            messagebox.showwarning("Non connecté", "Connectez d'abord."); return
        if self.running: return

        # Valider
        try:    interval_ms = int(self.var_interval.get())
        except: messagebox.showerror("Erreur", "Intervalle : entier requis."); return
        if interval_ms < 150:
            messagebox.showerror("Trop court", "Minimum 150 ms."); return

        try:    duration_s = float(self.var_duration.get())
        except: messagebox.showerror("Erreur", "Durée : nombre requis."); return

        try:    bias_mv = float(self.var_bias.get())
        except: messagebox.showerror("Erreur", "Bias : nombre requis."); return
        if not -2500 <= bias_mv <= 2500:
            messagebox.showerror("Hors plage", "−2500 à +2500 mV."); return

        # Vérifier si la durée est déjà atteinte
        if duration_s > 0 and self.elapsed_s >= duration_s:
            messagebox.showinfo(
                "Durée atteinte",
                f"Les {duration_s}s sont déjà écoulées ({self.elapsed_s:.1f}s).\n"
                "Cliquez «Nouvelle mesure» pour recommencer à zéro,\n"
                "ou augmentez la durée.")
            return

        # Appliquer bias
        bias_mv = int(bias_mv)
        try:    self._send_bias(bias_mv)
        except: pass
        self.current_voltage_mv = bias_mv
        self.target_voltage_mv = bias_mv

        # NE PAS réinitialiser les données — on continue
        self.voltage_changed = False
        self._last_drawn_frame = self.frame_count
        self._interval_ms = interval_ms
        self._duration_s = duration_s

        # UI
        self.running = True
        self.btn_start.config(state="disabled")
        self.btn_stop.config(state="normal")
        self.btn_connect.config(state="disabled")

        self.measure_thread = threading.Thread(
            target=self._measurement_loop, daemon=True)
        self.measure_thread.start()
        self._schedule_update()

        remaining = duration_s - self.elapsed_s if duration_s > 0 else 0
        if self.frame_count > 0:
            self.var_status.set(
                f"Reprise à {self.elapsed_s:.1f}s — "
                f"{remaining:.0f}s restantes" if duration_s > 0 else
                f"Reprise à {self.elapsed_s:.1f}s")
        else:
            self.var_status.set("Acquisition en cours...")

    # ── STOP (pause, garde les données) ──
    def _on_stop(self):
        if not self.running: return
        self.running = False
        if hasattr(self, 'measure_thread') and self.measure_thread.is_alive():
            self.measure_thread.join(timeout=2.0)
        if self._update_job:
            self.root.after_cancel(self._update_job)
            self._update_job = None

        self.btn_start.config(state="normal")
        self.btn_stop.config(state="disabled")
        self.btn_connect.config(state="normal")

        self.var_status.set(
            f"Pause à {self.elapsed_s:.1f}s — {self.frame_count} frames. "
            f"▶ pour reprendre, ↺ pour recommencer.")

    # ── RESET (nouvelle mesure, remet tout à zéro) ──
    def _on_reset(self):
        if self.running:
            self._on_stop()
            time.sleep(0.2)

        # Confirmer si données existantes
        if self.frame_count > 0:
            ok = messagebox.askyesno(
                "Nouvelle mesure",
                f"{self.frame_count} frames en mémoire seront effacées.\n"
                "Continuer ?")
            if not ok: return

        # Tout remettre à zéro
        self.frame_count = 0
        self.elapsed_s = 0.0
        self.time_history = []
        self.voltage_history = []
        self.pixel_history = {(c, a): [] for c in range(4) for a in range(4)}
        self.current_matrix = np.zeros((4, 4))
        self._last_drawn_frame = 0

        # Rafraîchir les graphiques
        self._reset_plots()
        self.var_status.set("Mémoire effacée. Prêt pour une nouvelle mesure.")
        self.btn_start.config(state="normal")

    def _reset_plots(self):
        """Remet les graphiques à leur état initial."""
        self.im.set_data(np.zeros((4, 4)))
        self.im.set_clim(0, 1)
        for i in range(4):
            for j in range(4):
                self.texts[i][j].set_text("—")
                self.texts[i][j].set_color("lime")
        self.ax_heat.set_title("Matrice 4×4", fontsize=11)

        for ch in range(4):
            self.ax_ch[ch].cla()
            self.ax_ch[ch].set_title(f"Canal {ch}", fontsize=10,
                                      fontweight="bold", loc="left",
                                      color=CHANNEL_COLORS[ch])
            self.ax_ch[ch].grid(True, alpha=0.3)
            self.ax_ch[ch].tick_params(labelsize=8)
            if ch < 3: self.ax_ch[ch].set_xticklabels([])
            else:       self.ax_ch[ch].set_xlabel("Temps (s)", fontsize=9)

        self.info_text.set_text("En attente...")
        self.info_text.set_color("gray")
        try: self.canvas.draw_idle()
        except: pass

    # ── SAVE ──
    def _on_save(self):
        if self.frame_count == 0:
            messagebox.showinfo("Rien à sauvegarder", "Aucune donnée en mémoire.")
            return

        name = self.var_filename.get().strip() or "opd_acquisition"
        if not name.endswith(".csv"): name += ".csv"

        filepath = filedialog.asksaveasfilename(
            initialdir=self.var_folder.get(), initialfile=name,
            title="Sauvegarder les mesures", defaultextension=".csv",
            filetypes=[("CSV", "*.csv"), ("Tous", "*.*")])
        if not filepath: return

        try:
            with open(filepath, "w", newline="") as fh:
                w = csv.writer(fh)
                header = ["frame", "time_s", "bias_mV"]
                for c in range(4):
                    for a in range(4):
                        header.append(f"C{c}A{a}")
                w.writerow(header)

                n = len(self.time_history)
                for i in range(n):
                    r = [i+1, f"{self.time_history[i]:.3f}",
                         self.voltage_history[i]]
                    for c in range(4):
                        for a in range(4):
                            v = self.pixel_history[(c, a)]
                            r.append(f"{v[i]:.2f}" if i < len(v) else "")
                    w.writerow(r)

            self.var_status.set(f"Sauvegardé : {filepath} ({n} frames)")
            messagebox.showinfo("OK", f"{n} frames → {filepath}")
        except Exception as e:
            messagebox.showerror("Erreur", str(e))

    # ── QUITTER ──
    def _on_quit(self):
        if self.running: self._on_stop(); time.sleep(0.3)
        if self.frame_count > 0:
            if messagebox.askyesno("Données non sauvegardées",
                                    f"{self.frame_count} frames en mémoire.\n"
                                    "Sauvegarder avant de quitter ?"):
                self._on_save()
        if self.connected and self.ctrl:
            try: self.ctrl.disconnect()
            except: pass
        plt.close("all")
        self.root.destroy()

    # ══════════════════════════════════════════════════════════
    #  THREAD DE MESURE
    # ══════════════════════════════════════════════════════════

    def _measurement_loop(self):
        # t0 est calculé pour que (time.time() - t0) = temps cumulatif
        t0 = time.time() - self.elapsed_s

        while self.running:
            loop_start = time.time()

            self.elapsed_s = time.time() - t0
            if self._duration_s > 0 and self.elapsed_s >= self._duration_s:
                self.running = False
                self.root.after(0, self._on_stop)
                break

            if self.voltage_changed:
                self.current_voltage_mv = self.target_voltage_mv
                try: self._send_bias(self.current_voltage_mv)
                except: pass
                time.sleep(0.05)
                self.voltage_changed = False

            try:    result = self.ctrl.fullscan()
            except: result = None
            if result is None: continue

            self.current_matrix = result["matrix"]
            self.frame_count += 1
            t_now = time.time() - t0

            self.time_history.append(t_now)
            self.voltage_history.append(self.current_voltage_mv)
            for c in range(4):
                for a in range(4):
                    self.pixel_history[(c, a)].append(
                        self.current_matrix[c, a])

            wait = self._interval_ms - (time.time() - loop_start) * 1000
            if wait > 0: time.sleep(wait / 1000.0)

    # ══════════════════════════════════════════════════════════
    #  AFFICHAGE
    # ══════════════════════════════════════════════════════════

    def _schedule_update(self):
        if self.running:
            self._update_display()
            self._update_job = self.root.after(300, self._schedule_update)

    def _update_display(self):
        if self.frame_count == 0 or self.frame_count == self._last_drawn_frame:
            return
        self._last_drawn_frame = self.frame_count
        mat = self.current_matrix.copy()

        # ── Heatmap gris (|courant|) ──
        absm = np.abs(mat)
        vmax = max(np.nanmax(absm), 1.0)
        self.im.set_data(absm)
        self.im.set_clim(0, vmax)

        for i in range(4):
            for j in range(4):
                v = absm[i, j]
                txt = f"{v:.0f}" if v > 1000 else f"{v:.1f}"
                self.texts[i][j].set_text(txt)
                bright = v / vmax if vmax > 0 else 0
                self.texts[i][j].set_color(
                    "black" if bright > 0.55 else "lime")

        self.ax_heat.set_title(
            f"Matrice 4×4 — Bias = {self.current_voltage_mv} mV",
            fontsize=11)

        # ── 4 graphes séparés (un par canal) ──
        MAX_PTS = 200
        if len(self.time_history) > 1:
            t_plot = self.time_history[-MAX_PTS:]

            for ch in range(4):
                ax = self.ax_ch[ch]
                ax.cla()
                ax.set_title(f"Canal {ch}", fontsize=10, fontweight="bold",
                             loc="left", color=CHANNEL_COLORS[ch])
                ax.grid(True, alpha=0.3)
                ax.tick_params(labelsize=8)

                for a in range(4):
                    data = self.pixel_history[(ch, a)][-MAX_PTS:]
                    ax.plot(t_plot, data,
                            color=ANODE_COLORS[ch][a],
                            linestyle=LINE_STYLES[a],
                            linewidth=1.2,
                            label=f"A{a}")

                ax.legend(loc="upper right", fontsize=7, ncol=4,
                          framealpha=0.7, handlelength=1.2,
                          columnspacing=0.6)

                if ch < 3:
                    ax.set_xticklabels([])
                else:
                    ax.set_xlabel("Temps (s)", fontsize=9)

        # ── Info ──
        fps = self.frame_count / max(self.elapsed_s, 0.1)
        dur = f"/ {self._duration_s}s" if hasattr(self, '_duration_s') and self._duration_s > 0 else "(∞)"
        self.info_text.set_text(
            f"● Frame {self.frame_count} | "
            f"t = {self.elapsed_s:.1f}s {dur} | "
            f"{fps:.1f} fps | "
            f"Bias = {self.current_voltage_mv} mV")
        self.info_text.set_color("black")

        try: self.canvas.draw_idle()
        except: pass


if __name__ == "__main__":
    root = tk.Tk()
    app = OPDAcquisitionGUI(root)
    root.mainloop()
