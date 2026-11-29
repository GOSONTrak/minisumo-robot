"""Trace un journal CSV de cerveau_minisumo pour régler le PID et vérifier l'EKF.

Usage :  python outils/analyse_journal.py journaux/robot_a_essai_pid.csv
Produit une image PNG à côté du CSV et affiche quelques indicateurs (dépassement, temps de réponse, erreur EKF).
"""
import math
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

chemin = sys.argv[1] if len(sys.argv) > 1 else "journaux/robot_a_essai_pid.csv"
d = pd.read_csv(chemin)
t = d["t"].to_numpy()

# indicateurs sur le premier échelon positif de la roue gauche
cible = d["cible_g"].to_numpy(); w = d["w_g"].to_numpy()
idx = np.where(np.diff(cible) > 1.0)[0]
if len(idx):
    i0 = idx[0] + 1; c = cible[i0]
    fen = slice(i0, min(len(t), i0 + int(1.5 / max(1e-3, t[1] - t[0]))))
    pic = np.max(w[fen]); depassement = max(0.0, (pic - c) / c * 100)
    atteint = np.where(w[fen] >= 0.9 * c)[0]
    t90 = (t[fen][atteint[0]] - t[i0]) * 1000 if len(atteint) else float("nan")
    print(f"Échelon {c:.1f} rad/s : dépassement {depassement:.1f} %, temps de montée à 90 % : {t90:.0f} ms")

err_pos = np.hypot(d["ekf_x"] - d["vrai_x"], d["ekf_y"] - d["vrai_y"])
err_ang = np.degrees(np.arctan2(np.sin(d["ekf_th"] - d["vrai_th"]), np.cos(d["ekf_th"] - d["vrai_th"])))
print(f"EKF : erreur de position max {err_pos.max() * 1000:.1f} mm, erreur d'angle max {np.abs(err_ang).max():.1f}°")

fig, ax = plt.subplots(2, 2, figsize=(13, 8))
ax[0, 0].plot(t, d["cible_g"], "k--", label="consigne"); ax[0, 0].plot(t, d["w_g"], label="roue gauche"); ax[0, 0].plot(t, d["w_d"], label="roue droite", alpha=0.7)
ax[0, 0].set(title="Vitesse des roues (rad/s)", xlabel="t (s)"); ax[0, 0].legend(); ax[0, 0].grid(alpha=0.3)
ax[0, 1].plot(t, d["rapport_g"], label="gauche"); ax[0, 1].plot(t, d["rapport_d"], label="droite")
ax[0, 1].set(title="Rapport cyclique PWM", xlabel="t (s)", ylim=(-1.1, 1.1)); ax[0, 1].legend(); ax[0, 1].grid(alpha=0.3)
ax[1, 0].plot(d["vrai_x"], d["vrai_y"], "k", label="vérité terrain"); ax[1, 0].plot(d["ekf_x"], d["ekf_y"], "--", label="EKF")
ax[1, 0].set(title="Trajectoire (m)", aspect="equal"); ax[1, 0].legend(); ax[1, 0].grid(alpha=0.3)
ax[1, 1].plot(t, err_pos * 1000, label="position (mm)"); ax[1, 1].plot(t, err_ang, label="angle (°)")
if "patinage" in d:
    ax[1, 1].fill_between(t, 0, d["patinage"] * max(1.0, err_pos.max() * 1000), color="red", alpha=0.15, label="patinage détecté")
ax[1, 1].set(title="Erreur de l'EKF", xlabel="t (s)"); ax[1, 1].legend(); ax[1, 1].grid(alpha=0.3)
fig.tight_layout()
png = chemin.rsplit(".", 1)[0] + ".png"
fig.savefig(png, dpi=120)
print("Graphique :", png)
plt.show()
