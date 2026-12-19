"""Entraînement d'une IA de combat par renforcement (PPO, stable-baselines3).

Le robot A (superviseur) apprend contre le robot B (cerveau C++, stratégie au choix).
Observation : 12 valeurs (6 ToF, 3 lignes, 2 vitesses de roues, gyro), identiques à minisumo_core.
Action : 2 rapports cycliques [-1, 1], appliqués toutes les 32 ms.

Apprentissage progressif (curriculum) : adversaire immobile, puis « prudente », puis « attaque », puis un mélange
(prudente, attaque, défenseur qui fait toujours face). On passe au niveau suivant à 70 % de victoires sur 100 combats.
Observation : 16 valeurs (capteurs + pose EKF) x 4 derniers instants = 64. Adhérence et bruit des capteurs aléatoires.
Récompenses : approche, orientation, poussée vers l'extérieur, soulèvement, bonus d'attaque de flanc,
pénalité de blocage frontal, danger près du bord.
20 % des épisodes rejouent un niveau déjà maîtrisé, pour ne pas l'oublier.
La progression est écrite dans journaux/progression_ia.csv.

Arguments :
  --pas=1000000       nombre de pas d'entraînement
  --reprendre         repart du dernier modèle enregistré
  --evaluer           joue avec le modèle entraîné, sans apprendre
Le modèle est enregistré dans modeles/ppo_minisumo.zip ; outils/export_politique.py le convertit
ensuite en en-tête C++ pour Webots et l'ESP32.
"""
import math
import os
import random
import sys
from collections import deque

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "commun_py"))
from controller import Supervisor  # noqa: E402
from commun import (NOMS_LIGNE, NOMS_TOF, RACINE, TAILLE_OBS, TAILLE_OBS_BASE, NB_PILE, construire_observation,  # noqa: E402
                    couple_moteur, hors_dohyo, lire_parametres)

try:
    import gymnasium as gym
    import numpy as np
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import CheckpointCallback
except ImportError:
    sys.exit("entrainement_ia : installer les paquets (pip install -r requirements.txt) puis relancer.")

args = {a.split("=")[0]: (a.split("=")[1] if "=" in a else True) for a in sys.argv[1:]}
DOSSIER_MODELES = os.path.join(RACINE, "modeles")
CHEMIN_MODELE = os.path.join(DOSSIER_MODELES, "ppo_minisumo")


class EnvSumo(gym.Env):
    metadata = {"render_modes": []}
    REPETITION = 4            # 4 x 8 ms = une décision toutes les 32 ms
    DUREE_MAX = 30.0          # s par épisode

    def __init__(self, sup, p):
        super().__init__()
        self.sup, self.p = sup, p
        base = int(sup.getBasicTimeStep())
        self.pas = max(base, int(round(p["periode_commande"] * 1000 / base)) * base)
        self.dt = self.pas / 1000.0 * self.REPETITION
        self.moi, self.adv = sup.getSelf(), sup.getFromDef("ROBOT_B")
        self.m_g, self.m_d = sup.getDevice("moteur_gauche"), sup.getDevice("moteur_droit")
        for m in (self.m_g, self.m_d):
            m.setPosition(float("inf")); m.setVelocity(0)
        self.e_g, self.e_d = sup.getDevice("encodeur_gauche"), sup.getDevice("encodeur_droit")
        self.e_g.enable(self.pas); self.e_d.enable(self.pas)
        self.tof = [sup.getDevice(n) for n in NOMS_TOF]
        self.lig = [sup.getDevice(n) for n in NOMS_LIGNE]
        for d in self.tof:
            d.enable(20)
        for d in self.lig:
            d.enable(self.pas)
        self.gyro = sup.getDevice("gyro"); self.gyro.enable(self.pas)
        self.tx = sup.getDevice("emetteur")
        self.observation_space = gym.spaces.Box(-1.5, 1.5, (TAILLE_OBS,), np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (2,), np.float32)
        self.victoires = self.defaites = self.episodes = 0
        self.niveau = 0                       # 0 immobile, 1 prudente, 2 attaque, 3 mélange
        self.pile = deque(maxlen=NB_PILE)
        self.contact_depuis = None            # instant du début du contact courant
        self.r_adv_hist = deque(maxlen=32)    # rayon de l'adversaire sur ~1 s
        self.frottement = None
        try:                                  # ContactProperties dohyo/pneu (1er élément) pour varier l'adhérence
            racine = sup.getRoot().getField("children")
            for i in range(racine.getCount()):
                n = racine.getMFNode(i)
                if n.getTypeName() == "WorldInfo":
                    self.frottement = n.getField("contactProperties").getMFNode(0).getField("coulombFriction")
        except Exception as e:
            print("Adhérence fixe :", e)
        self.niveau_episode = 0
        self.historique = []                  # issues (1 victoire, 0 sinon) au niveau courant
        self.journal = open(os.path.join(RACINE, "journaux", "progression_ia.csv"), "a", encoding="utf-8")
        if self.journal.tell() == 0:
            self.journal.write("episode,niveau,adversaire,issue,recompense,duree_s,taux_victoire_100\n")

    NIVEAUX = ["immobile", "prudente", "attaque", "melange"]

    def _choisir_adversaire(self, niveau):
        if niveau < 3:
            return self.NIVEAUX[niveau]
        return random.choices(["immobile", "prudente", "attaque", "defenseur"], weights=[1, 3, 3, 3])[0]

    def _commande_adversaire(self, nom):
        if nom == "immobile":
            msg = "CMD robot_b strategie=manuel g=0 d=0 directe=1"
        else:
            msg = f"CMD robot_b strategie={nom}"
        self.tx.send((msg + "\x00").encode("utf-8"))

    def _angle_attaque_cos(self):
        """cos α, α = angle entre l'avant de l'adversaire et la direction où je me trouve (1 = de face, -1 = de dos)."""
        m = self.adv.getOrientation(); fx, fy = m[0], m[3]
        a, b = self.moi.getPosition(), self.adv.getPosition()
        dx, dy = a[0] - b[0], a[1] - b[1]
        n = math.hypot(dx, dy) * math.hypot(fx, fy) or 1e-6
        return (fx * dx + fy * dy) / n

    def _cap_vers_adversaire(self):
        """cos de l'angle entre l'avant du robot et la direction de l'adversaire."""
        m = self.moi.getOrientation()          # matrice 3x3 ligne par ligne ; colonne 0 = axe x (avant)
        ax, ay = m[0], m[3]
        a, b = self.moi.getPosition(), self.adv.getPosition()
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy) or 1e-6
        return (ax * dx + ay * dy) / (math.hypot(ax, ay) * n)

    # ------------------------------------------------------------------ outils
    def _avancer(self, n):
        for _ in range(n):
            if self.sup.step(self.pas) == -1:
                sys.exit(0)

    def _obs(self):
        ag, ad = self.e_g.getValue(), self.e_d.getValue()
        wg, wd = (ag - self.ang[0]) / self.dt, (ad - self.ang[1]) / self.dt
        self.ang = (ag, ad)
        self.ligne_brute = [d.getValue() for d in self.lig]
        tof_m = [d.getValue() / 1000.0 + random.gauss(0, 0.01) for d in self.tof]
        a = self.moi.getPosition(); m = self.moi.getOrientation()
        x = a[0] + random.gauss(0, 0.01); y = a[1] + random.gauss(0, 0.01)       # imite l'erreur de l'EKF
        th = math.atan2(m[3], m[0]) + random.gauss(0, 0.05)
        base = construire_observation(tof_m, self.ligne_brute, wg, wd, self.gyro.getValues()[2], self.p, x, y, th)
        if not self.pile:
            for _ in range(NB_PILE):
                self.pile.append(base)
        else:
            self.pile.append(base)
        return np.array([v for o in self.pile for v in o], dtype=np.float32)

    def _distance(self):
        a, b = self.moi.getPosition(), self.adv.getPosition()
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def _placer(self):
        d = random.uniform(0.10, 0.25)
        a = random.uniform(-math.pi, math.pi)
        poses = [(self.moi, -d * math.cos(a), -d * math.sin(a), a + random.uniform(-math.pi, math.pi)),
                 (self.adv, d * math.cos(a), d * math.sin(a), a + math.pi + random.uniform(-1.5, 1.5))]
        for n, x, y, th in poses:
            n.getField("translation").setSFVec3f([x, y, 0.0254])
            n.getField("rotation").setSFRotation([0, 0, 1, th])
            n.resetPhysics()

    def _fin_episode(self, issue):
        self.episodes += 1
        taux = None
        if self.niveau_episode == self.niveau and getattr(self, "adversaire_force", None) is None:
            self.historique.append(1 if issue == "victoire" else 0)
            self.historique = self.historique[-100:]
            taux = sum(self.historique) / len(self.historique)
            if len(self.historique) >= 100 and taux >= 0.7 and self.niveau < 3:
                self.niveau += 1
                self.historique = []
                print(f"[IA] *** Niveau suivant : adversaire « {self.NIVEAUX[self.niveau]} » (épisode {self.episodes}) ***")
        self.journal.write(f"{self.episodes},{self.niveau_episode},{self.adversaire_nom},{issue},"
                           f"{self.recompense_totale:.2f},{self.sup.getTime() - self.t0:.1f},{'' if taux is None else round(taux, 3)}\n")
        self.journal.flush()
        if self.episodes % 50 == 0:
            t = sum(self.historique) / max(1, len(self.historique))
            print(f"[IA] épisodes {self.episodes} | niveau {self.NIVEAUX[self.niveau]} | victoires (100 derniers) {t:.0%}")

    # ------------------------------------------------------------------ API gym
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.m_g.setTorque(0); self.m_d.setTorque(0)
        self._placer()
        self._avancer(2)
        if getattr(self, "adversaire_force", None) is not None:
            self.niveau_episode, self.adversaire_nom = self.niveau, self.adversaire_force
        else:
            self.niveau_episode = self.niveau if (self.niveau == 0 or random.random() > 0.2) else random.randint(0, self.niveau - 1)
            self.adversaire_nom = self._choisir_adversaire(self.niveau_episode)
        self._commande_adversaire(self.adversaire_nom)
        if self.frottement is not None and getattr(self, "adversaire_force", None) is None:
            self.frottement.setMFFloat(0, random.uniform(0.9, 1.3))     # adhérence pneu/dohyo variable
        self.pile.clear(); self.r_adv_hist.clear(); self.contact_depuis = None
        self.tx.send(b"START 0\x00")          # l'adversaire démarre sans délai pendant l'entraînement
        self.recompense_totale = 0.0
        self.ang = (self.e_g.getValue(), self.e_d.getValue())
        self.t0 = self.sup.getTime()
        self.dist_prec = self._distance()
        b = self.adv.getPosition(); self.r_adv_prec = math.hypot(b[0], b[1])
        return self._obs(), {}

    def step(self, action):
        g, d = float(action[0]), float(action[1])
        self.m_g.setTorque(couple_moteur(self.p, g))
        self.m_d.setTorque(couple_moteur(self.p, d))
        self._avancer(self.REPETITION)
        obs = self._obs()

        dist = self._distance()
        a = self.moi.getPosition(); b = self.adv.getPosition()
        r_moi, r_adv = math.hypot(a[0], a[1]), math.hypot(b[0], b[1])
        cap = self._cap_vers_adversaire()

        r = -0.002                                            # chaque pas coûte un peu : il faut conclure vite
        r += 1.0 * (self.dist_prec - dist)                    # se rapprocher de l'adversaire
        r += 0.01 * cap                                       # rester face à lui
        self.r_adv_hist.append(r_adv)
        en_contact = dist < 0.13 and cap > 0.7
        if en_contact:
            if self.contact_depuis is None:
                self.contact_depuis = self.sup.getTime()
            r += 0.02 * (1.0 - self._angle_attaque_cos())       # bonus d'attaque de flanc ou de dos (0 de face)
            if self.sup.getTime() - self.contact_depuis > 1.0 and r_adv - self.r_adv_hist[0] < 0.002:
                r -= 0.02                                         # blocage : pousser dans le vide ne sert à rien
        else:
            self.contact_depuis = None
        if en_contact:
            r += 0.01 + 5.0 * (r_adv - self.r_adv_prec)       # contact frontal et poussée vers l'extérieur
            soulevement = b[2] - 0.0254                       # hauteur gagnée par l'adversaire (lame dessous)
            if soulevement > 0.001:
                r += 0.05 * min(1.0, soulevement / 0.006)     # le passer sous la lame et le soulever
        if r_moi > 0.28:
            r -= 0.04 * (r_moi - 0.28) / 0.105                # danger croissant près du bord
        if any(v > self.p["seuil_ligne"] for v in self.ligne_brute):
            r -= 0.05                                         # capteur de ligne sur la bordure blanche
        self.dist_prec, self.r_adv_prec = dist, r_adv

        terminated, info, issue = False, {}, None
        if hors_dohyo(a):
            r -= 10.0; terminated = True; self.defaites += 1; issue = "defaite"
        elif hors_dohyo(b):
            r += 10.0; terminated = True; self.victoires += 1; issue = "victoire"
        truncated = (not terminated) and (self.sup.getTime() - self.t0) > self.DUREE_MAX
        if truncated:
            r -= 2.0; issue = "nul"                           # un nul vaut mieux qu'une défaite, mais pas plus
        self.recompense_totale += r
        if issue:
            info["issue"] = issue
            self._fin_episode(issue)
        return obs, r, terminated, truncated, info


sup = Supervisor()
p = lire_parametres()
env = EnvSumo(sup, p)
os.makedirs(DOSSIER_MODELES, exist_ok=True)

if any("evaluer" in a for a in sys.argv[1:]):
    import time
    import torch
    torch.set_num_threads(1)
    diag = open(os.path.join(RACINE, "journaux", "evaluation_diag.txt"), "w", encoding="utf-8")
    def trace(m):
        diag.write(f"{time.strftime('%H:%M:%S')} {m}\n"); diag.flush()
    trace("chargement du modèle")
    modele = PPO.load(CHEMIN_MODELE, device="cpu")
    trace("modèle chargé")
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_REAL_TIME)
    obs, _ = env.reset()
    trace("premier reset fait")
    manches = int(next((a.split("=")[1] for a in sys.argv[1:] if a.startswith("--manches=")), 20))
    nom_adv = next((a.split("=")[1] for a in sys.argv[1:] if a.startswith("--adversaire=")), "attaque")
    env.adversaire_force = nom_adv
    rapide = any("rapide" in a for a in sys.argv[1:])
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_FAST if rapide else Supervisor.SIMULATION_MODE_REAL_TIME)
    traj = open(os.path.join(RACINE, "journaux", "evaluation_trajectoires.csv"), "w", encoding="utf-8")
    traj.write("manche,t,x,y,cap,adv_x,adv_y,adv_cap,adv_z,action_g,action_d\n")
    res = open(os.path.join(RACINE, "journaux", "evaluation_resultats.csv"), "w", encoding="utf-8")
    res.write("manche,adversaire,issue,duree_s\n")
    lacet = lambda n: math.atan2(n.getOrientation()[3], n.getOrientation()[0])
    score = {"victoire": 0, "defaite": 0, "nul": 0}
    for manche in range(1, manches + 1):
        obs, _ = env.reset()
        while True:
            action, _ = modele.predict(obs, deterministic=True)
            obs, _, fin, coupe, info = env.step(action)
            a, b = env.moi.getPosition(), env.adv.getPosition()
            traj.write(f"{manche},{env.sup.getTime() - env.t0:.3f},{a[0]:.4f},{a[1]:.4f},{lacet(env.moi):.4f},"
                       f"{b[0]:.4f},{b[1]:.4f},{lacet(env.adv):.4f},{b[2]:.4f},{action[0]:.3f},{action[1]:.3f}\n")
            if fin or coupe:
                issue = info.get("issue", "nul")
                score[issue] = score.get(issue, 0) + 1
                res.write(f"{manche},{nom_adv},{issue},{env.sup.getTime() - env.t0:.2f}\n"); res.flush(); traj.flush()
                print(f"Manche {manche}/{manches} contre « {nom_adv} » : {issue} | score {score}")
                break
    trace(f"évaluation terminée : {score}")
    print("Évaluation terminée :", score, "-> python outils/analyse_combats.py")
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
else:
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_FAST)
    total = int(args.get("--pas", 1000000))
    if "--reprendre" in args and os.path.exists(CHEMIN_MODELE + ".zip"):
        modele = PPO.load(CHEMIN_MODELE, env=env)
    else:
        # Réseau 12 -> 64 -> 64 -> 2 (tanh) : assez petit pour l'ESP32-S3
        modele = PPO("MlpPolicy", env, n_steps=2048, batch_size=256, learning_rate=3e-4, gamma=0.99,
                     ent_coef=0.005, verbose=1, tensorboard_log=os.path.join(RACINE, "journaux", "tensorboard"),
                     policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[64, 64])))
    sauvegarde = CheckpointCallback(save_freq=50000, save_path=DOSSIER_MODELES, name_prefix="ppo_minisumo")
    modele.learn(total_timesteps=total, callback=sauvegarde, reset_num_timesteps="--reprendre" not in args)
    modele.save(CHEMIN_MODELE)
    print(f"Modèle enregistré : {CHEMIN_MODELE}.zip -> lancer outils/export_politique.py pour l'ESP32.")
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
