"""Entraînement d'une IA de combat par renforcement (PPO, stable-baselines3).

Le robot A (superviseur) apprend contre le robot B (cerveau C++, stratégie au choix).
Observation : 12 valeurs (6 ToF, 3 lignes, 2 vitesses de roues, gyro), identiques à minisumo_core.
Action : 2 rapports cycliques [-1, 1], appliqués toutes les 32 ms.

Apprentissage progressif (curriculum) : l'adversaire est d'abord immobile, puis « prudente », puis « attaque ».
On passe au niveau suivant quand l'IA gagne au moins 70 % des 100 derniers combats du niveau courant.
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

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "commun_py"))
from controller import Supervisor  # noqa: E402
from commun import (NOMS_LIGNE, NOMS_TOF, RACINE, TAILLE_OBS, construire_observation,  # noqa: E402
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
        self.niveau = 0                       # 0 immobile, 1 prudente, 2 attaque
        self.niveau_episode = 0
        self.historique = []                  # issues (1 victoire, 0 sinon) au niveau courant
        self.journal = open(os.path.join(RACINE, "journaux", "progression_ia.csv"), "a", encoding="utf-8")
        if self.journal.tell() == 0:
            self.journal.write("episode,niveau,adversaire,issue,recompense,duree_s,taux_victoire_100\n")

    NIVEAUX = ["immobile", "prudente", "attaque"]

    def _commande_adversaire(self, niveau):
        if niveau == 0:
            msg = "CMD robot_b strategie=manuel g=0 d=0 directe=1"
        else:
            msg = f"CMD robot_b strategie={self.NIVEAUX[niveau]}"
        self.tx.send((msg + "\x00").encode("utf-8"))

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
        tof_m = [d.getValue() / 1000.0 for d in self.tof]
        return np.array(construire_observation(tof_m, self.ligne_brute, wg, wd, self.gyro.getValues()[2], self.p), dtype=np.float32)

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
        if self.niveau_episode == self.niveau:
            self.historique.append(1 if issue == "victoire" else 0)
            self.historique = self.historique[-100:]
            taux = sum(self.historique) / len(self.historique)
            if len(self.historique) >= 100 and taux >= 0.7 and self.niveau < 2:
                self.niveau += 1
                self.historique = []
                print(f"[IA] *** Niveau suivant : adversaire « {self.NIVEAUX[self.niveau]} » (épisode {self.episodes}) ***")
        self.journal.write(f"{self.episodes},{self.niveau_episode},{self.NIVEAUX[self.niveau_episode]},{issue},"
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
        self.niveau_episode = self.niveau if (self.niveau == 0 or random.random() > 0.2) else random.randint(0, self.niveau - 1)
        self._commande_adversaire(self.niveau_episode)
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
        if dist < 0.13 and cap > 0.7:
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
    n = 0
    while True:
        action, _ = modele.predict(obs, deterministic=True)
        n += 1
        if n in (1, 2, 10, 100) or n % 1000 == 0:
            trace(f"pas {n}, action {action}")
        obs, _, fin, coupe, info = env.step(action)
        if fin or coupe:
            print("Fin de manche :", info.get("issue", "temps écoulé"))
            obs, _ = env.reset()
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
