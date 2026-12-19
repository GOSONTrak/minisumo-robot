"""Arbitre mini-sumo (superviseur Webots).

Place les robots, donne le signal de départ (les robots attendent 5 s, comme en compétition),
détecte la sortie du dohyo, compte les points et enregistre les résultats dans journaux/resultats_combats.csv.
Arguments : --manches=N  --duree=S (durée max d'une manche)  --aleatoire (positions de départ variées)
"""
import csv
import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "commun_py"))
from controller import Supervisor  # noqa: E402
from commun import RACINE, hors_dohyo  # noqa: E402

args = {a.split("=")[0]: (a.split("=")[1] if "=" in a else True) for a in sys.argv[1:]}
MANCHES = int(args.get("--manches", 10))
DUREE = float(args.get("--duree", 60))
ALEATOIRE = "--aleatoire" in args
DELAI_DEPART = 5.0

sup = Supervisor()
pas = int(sup.getBasicTimeStep()) * 4
emetteur = sup.getDevice("emetteur")
robots = {"robot_a": sup.getFromDef("ROBOT_A"), "robot_b": sup.getFromDef("ROBOT_B")}


def envoyer(texte):
    emetteur.send(texte.encode("utf-8") + b"\x00")


def placer(manche):
    if ALEATOIRE:
        d = random.uniform(0.10, 0.20)
        a = random.uniform(-math.pi, math.pi)
        poses = {
            "robot_a": (-d * math.cos(a), -d * math.sin(a), a + random.uniform(-1.2, 1.2)),
            "robot_b": (d * math.cos(a), d * math.sin(a), a + math.pi + random.uniform(-1.2, 1.2)),
        }
    else:  # face à face derrière les lignes, en alternant les côtés
        s = 1 if manche % 2 == 0 else -1
        poses = {"robot_a": (-0.15 * s, 0, 0 if s > 0 else math.pi), "robot_b": (0.15 * s, 0, math.pi if s > 0 else 0)}
    for nom, (x, y, th) in poses.items():
        n = robots[nom]
        n.getField("translation").setSFVec3f([x, y, 0.0254])
        n.getField("rotation").setSFRotation([0, 0, 1, th])
        n.resetPhysics()


chemin = os.path.join(RACINE, "journaux", "resultats_combats.csv")
os.makedirs(os.path.dirname(chemin), exist_ok=True)
fichier = open(chemin, "w", newline="", encoding="utf-8")
ecrivain = csv.writer(fichier)
ecrivain.writerow(["manche", "vainqueur", "duree_s", "raison"])
score = {"robot_a": 0, "robot_b": 0, "nul": 0}

for manche in range(1, MANCHES + 1):
    placer(manche)
    sup.step(pas)
    envoyer(f"START {DELAI_DEPART}")
    t0 = sup.getTime()
    vainqueur, raison = "nul", "temps écoulé"
    while sup.step(pas) != -1:
        t = sup.getTime() - t0
        dehors = [nom for nom, n in robots.items() if hors_dohyo(n.getPosition())]
        if dehors:
            if len(dehors) == 2:
                vainqueur, raison = "nul", "sortis tous les deux"
            else:
                vainqueur = "robot_b" if dehors[0] == "robot_a" else "robot_a"
                raison = f"{dehors[0]} hors du dohyo"
            break
        if t > DELAI_DEPART + DUREE:
            break
    else:
        break
    envoyer("STOP")
    duree = round(sup.getTime() - t0 - DELAI_DEPART, 2)
    score[vainqueur] += 1
    ecrivain.writerow([manche, vainqueur, duree, raison])
    fichier.flush()
    print(f"Manche {manche} : {vainqueur} ({raison}, {duree} s) | score A {score['robot_a']} - B {score['robot_b']} - nuls {score['nul']}")
    for _ in range(int(1.0 / (pas / 1000))):  # 1 s de pause entre les manches
        sup.step(pas)

fichier.close()
print(f"Résultat final : A {score['robot_a']} - B {score['robot_b']} - nuls {score['nul']}  ({chemin})")
sup.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
