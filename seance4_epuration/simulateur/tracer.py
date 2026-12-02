"""Génère les figures du dossier de vérification à partir des traces res/*.csv."""
import pandas as pd, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
BLEU, ORANGE, GRIS, TEXTE = "#257de0", "#f47230", "#9c9c9c", "#333333"
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": GRIS, "axes.labelcolor": TEXTE, "xtick.color": TEXTE, "ytick.color": TEXTE,
                     "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6, "lines.linewidth": 1.6,
                     "legend.frameon": False, "figure.dpi": 130})
L = lambda v, s: pd.read_csv(f"res/{v}_{s}.csv")

def evts(ax, liste):
    for t, lab in liste:
        ax.axvline(t, color=GRIS, lw=0.8, ls=":")
        ax.text(t, 1.0, f" {lab}", transform=ax.get_xaxis_transform(), color=TEXTE, fontsize=8, va="top")

def origine_vs_epure(scen, cols, titres, fichier, titre, evenements=(), tmin=0):
    o, e = L("o", scen), L("e", scen)
    fig, axs = plt.subplots(len(cols), 1, figsize=(8, 2.3 * len(cols)), sharex=True)
    for ax, c, yl in zip(axs, cols, titres):
        ax.plot(o.t[o.t >= tmin], o[c][o.t >= tmin], color=BLEU, lw=3.2, alpha=0.45, label="firmware d'origine")
        ax.plot(e.t[e.t >= tmin], e[c][e.t >= tmin], color=ORANGE, lw=1.2, ls="--", label="firmware épuré")
        ax.set_ylabel(yl); evts(ax, evenements)
    axs[0].legend(loc="lower right", ncol=2, fontsize=8)
    axs[-1].set_xlabel("temps (s)")
    fig.suptitle(titre, x=0.02, ha="left", fontsize=11, color=TEXTE)
    fig.tight_layout(); fig.savefig(f"figures/{fichier}.png"); plt.close(fig)

import os; os.makedirs("figures", exist_ok=True)
origine_vs_epure("equilibre", ["theta_reel", "x", "pwm_moy"], ["inclinaison (°)", "position (m)", "PWM moyenne"],
                 "fig1_EX1_equilibre_statique", "EX1 — Équilibre statique 67 s (robot lâché à 2,5 s) : traces superposées, identiques", [(2.5, "lâché")], tmin=2.5)
origine_vs_epure("poussee", ["theta_reel", "x"], ["inclinaison (°)", "position (m)"],
                 "fig2_poussee", "Poussées de 100 ms : 4 N à 6 s (rattrapée), 6 N à 12 s (chute -> arrêt moteurs)", [(6, "+4 N"), (12, "−6 N")], tmin=2.5)
origine_vs_epure("deplacements", ["v", "lacet", "theta_reel"], ["vitesse (m/s)", "cap (°)", "inclinaison (°)"],
                 "fig3_deplacements", "Ordres série : avancer, reculer, tourner à gauche, à droite", [(5, "f"), (8, "s"), (10, "b"), (13, "s"), (15, "l"), (17, "s"), (19, "i"), (21, "s")], tmin=2.5)
origine_vs_epure("rebond", ["theta_reel", "pwm_moy", "x"], ["inclinaison (°)", "PWM moyenne", "position (m)"],
                 "fig4_rebond_relevage", "Mode rebond '4' puis démarrage '5' depuis la position couchée (hypothèse : repos à 75°)", [(5, "'4'"), (9, "'5'")])
origine_vs_epure("virage_puis_avance", ["lacet", "v"], ["cap (°)", "vitesse (m/s)"],
                 "fig5_correction_A3_virage", "Anomalie A3 corrigée : 'l' puis 'f' — l'origine continue de tourner en avançant", [(5, "l"), (7, "f"), (10, "s")])

# Angle estimé par le Kalman vs angle réel (une seule version : elles sont identiques)
e = L("e", "deplacements"); w = e[(e.t > 4) & (e.t < 12)]
fig, ax = plt.subplots(figsize=(8, 2.6))
ax.plot(w.t, w.theta_reel, color=BLEU, label="angle réel (modèle)")
ax.plot(w.t, w.angle_firmware, color=ORANGE, lw=1.1, label="angle estimé par le firmware (Kalman)")
ax.set_xlabel("temps (s)"); ax.set_ylabel("inclinaison (°)"); ax.legend(fontsize=8, loc="lower left")
fig.suptitle("Filtre de Kalman : estimation de l'angle pendant les déplacements", x=0.02, ha="left", fontsize=11, color=TEXTE)
fig.tight_layout(); fig.savefig("figures/fig6_kalman.png"); plt.close(fig)
print("ok")
