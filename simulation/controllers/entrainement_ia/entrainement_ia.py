"""Entraînement d'une IA de combat par renforcement (PPO, stable-baselines3).

Le robot A (superviseur) apprend contre le robot B (cerveau C++, stratégie au choix).
Observation : 12 valeurs (6 ToF, 3 lignes, 2 vitesses de roues, gyro), identiques à minisumo_core.
Action : 2 rapports cycliques [-1, 1], appliqués toutes les 32 ms.

Arguments :
  --pas=300000        nombre de pas d'entraînement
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
    DUREE_MAX = 20.0          # s par épisode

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

    # ------------------------------------------------------------------ API gym
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.m_g.setTorque(0); self.m_d.setTorque(0)
        self._placer()
        self._avancer(2)
        self.tx.send(b"START 0\x00")          # l'adversaire démarre sans délai pendant l'entraînement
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
        b = self.adv.getPosition(); r_adv = math.hypot(b[0], b[1])
        r = -0.002                                            # chaque pas coûte un peu : il faut conclure vite
        r += 1.0 * (self.dist_prec - dist)                    # se rapprocher de l'adversaire
        if dist < 0.13:
            r += 3.0 * (r_adv - self.r_adv_prec)              # le pousser vers l'extérieur
        if any(v > self.p["seuil_ligne"] for v in self.ligne_brute):
            r -= 0.02                                         # mordre la bordure blanche est dangereux
        self.dist_prec, self.r_adv_prec = dist, r_adv

        terminated, info = False, {}
        if hors_dohyo(self.moi.getPosition()):
            r -= 10.0; terminated = True; self.defaites += 1; info["issue"] = "defaite"
        elif hors_dohyo(b):
            r += 10.0; terminated = True; self.victoires += 1; info["issue"] = "victoire"
        truncated = (self.sup.getTime() - self.t0) > self.DUREE_MAX
        if terminated or truncated:
            self.episodes += 1
            if self.episodes % 50 == 0:
                print(f"[IA] épisodes {self.episodes} : victoires {self.victoires}, défaites {self.defaites}")
        return obs, r, terminated, truncated, info


sup = Supervisor()
p = lire_parametres()
env = EnvSumo(sup, p)
os.makedirs(DOSSIER_MODELES, exist_ok=True)

if "--evaluer" in args:
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_REAL_TIME)
    modele = PPO.load(CHEMIN_MODELE)
    obs, _ = env.reset()
    while True:
        action, _ = modele.predict(obs, deterministic=True)
        obs, _, fin, coupe, info = env.step(action)
        if fin or coupe:
            print("Fin de manche :", info.get("issue", "temps écoulé"))
            obs, _ = env.reset()
else:
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_FAST)
    total = int(args.get("--pas", 300000))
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
