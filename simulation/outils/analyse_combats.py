"""Analyse les combats enregistrés par l'évaluation de l'IA (entrainement_ia --evaluer).

Pour chaque manche : issue, durée, angle d'attaque au premier contact (face, flanc, dos de l'adversaire),
contournement avant le contact (longueur du trajet / distance en ligne droite), direction de poussée
par rapport au bord le plus proche, soulèvement de l'adversaire. Produit une planche de trajectoires PNG.

Usage :  python outils/analyse_combats.py [journaux/evaluation_trajectoires.csv]
"""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import pandas as pd  # noqa: E402

RACINE = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
chemin = sys.argv[1] if len(sys.argv) > 1 else os.path.join(RACINE, "journaux", "evaluation_trajectoires.csv")
d = pd.read_csv(chemin)
res_path = os.path.join(os.path.dirname(chemin), "evaluation_resultats.csv")
res = pd.read_csv(res_path).set_index("manche") if os.path.exists(res_path) else None
CONTACT, R = 0.12, 0.385


def angle_diff(a):
    return math.degrees(math.atan2(math.sin(a), math.cos(a)))


lignes = []
for m, g in d.groupby("manche"):
    g = g.reset_index(drop=True)
    dist = ((g.x - g.adv_x) ** 2 + (g.y - g.adv_y) ** 2) ** 0.5
    contact = dist[dist < CONTACT].index
    info = {"manche": m, "issue": res.loc[m, "issue"] if res is not None and m in res.index else "?",
            "duree_s": round(g.t.iloc[-1], 1)}
    if len(contact):
        i = contact[0]
        # angle d'attaque : où je suis par rapport à l'avant de l'adversaire (0° = face à face, 180° = dans son dos)
        vers_moi = math.atan2(g.y[i] - g.adv_y[i], g.x[i] - g.adv_x[i])
        info["angle_attaque_deg"] = round(abs(angle_diff(vers_moi - g.adv_cap[i])))
        # contournement : trajet parcouru avant contact / déplacement en ligne droite
        seg = g.iloc[: i + 1]
        trajet = ((seg.x.diff() ** 2 + seg.y.diff() ** 2) ** 0.5).sum()
        direct = math.hypot(seg.x.iloc[-1] - seg.x.iloc[0], seg.y.iloc[-1] - seg.y.iloc[0])
        info["contournement"] = round(trajet / direct, 2) if direct > 0.01 else float("nan")
        info["t_contact_s"] = round(g.t[i], 2)
        # poussée : déplacement de l'adversaire pendant le contact, comparé à la direction du bord le plus proche
        c = g[dist < CONTACT * 1.2]
        dx, dy = c.adv_x.iloc[-1] - c.adv_x.iloc[0], c.adv_y.iloc[-1] - c.adv_y.iloc[0]
        rx, ry = c.adv_x.iloc[0], c.adv_y.iloc[0]
        n1, n2 = math.hypot(dx, dy), math.hypot(rx, ry)
        info["poussee_vers_bord"] = round((dx * rx + dy * ry) / (n1 * n2), 2) if n1 > 0.01 and n2 > 0.01 else float("nan")
        info["soulevement_mm"] = round((g.adv_z.max() - 0.0254) * 1000, 1)
    lignes.append(info)

t = pd.DataFrame(lignes)
pd.set_option("display.width", 160)
print(t.to_string(index=False))
print()
print("Issues :", t.issue.value_counts().to_dict())
if "angle_attaque_deg" in t:
    a = t.angle_attaque_deg.dropna()
    print(f"Angle d'attaque : face (<45°) {sum(a < 45)}, biais (45-135°) {sum((a >= 45) & (a <= 135))}, dos (>135°) {sum(a > 135)}")
    print(f"Contournement médian : {t.contournement.median():.2f} (1 = ligne droite)")
    print(f"Poussée vers le bord (cos moyen, 1 = droit vers le bord) : {t.poussee_vers_bord.mean():.2f}")
    print(f"Soulèvement médian de l'adversaire : {t.soulevement_mm.median():.1f} mm")

n = d.manche.nunique()
cols = 5
fig, axes = plt.subplots(math.ceil(n / cols), cols, figsize=(3 * cols, 3 * math.ceil(n / cols)))
for ax, (m, g) in zip(axes.flat, d.groupby("manche")):
    ax.add_patch(plt.Circle((0, 0), R, color="0.85"))
    ax.add_patch(plt.Circle((0, 0), R - 0.025, color="0.15"))
    ax.plot(g.adv_x, g.adv_y, color="#4a8fe7", lw=1.2, label="adversaire")
    ax.plot(g.x, g.y, color="#f26b1d", lw=1.2, label="IA")
    ax.plot(g.x.iloc[0], g.y.iloc[0], "o", color="#f26b1d", ms=4)
    ax.plot(g.adv_x.iloc[0], g.adv_y.iloc[0], "o", color="#4a8fe7", ms=4)
    issue = t.set_index("manche").loc[m, "issue"]
    ax.set_title(f"Manche {m} : {issue}", fontsize=9)
    ax.set_xlim(-0.45, 0.45); ax.set_ylim(-0.45, 0.45); ax.set_aspect("equal"); ax.axis("off")
for ax in list(axes.flat)[n:]:
    ax.axis("off")
axes.flat[0].legend(fontsize=7, loc="lower left")
fig.tight_layout()
png = os.path.join(os.path.dirname(chemin), "evaluation_trajectoires.png")
fig.savefig(png, dpi=110)
print("Trajectoires :", png)
