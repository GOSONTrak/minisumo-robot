"""Outils Python partagés par les contrôleurs (arbitre, entraînement IA, pont ESP32, passerelle MQTT).

Ce module reproduit exactement les conventions de minisumo_core (C++) :
mêmes paramètres, même observation pour l'IA, même modèle de moteur.
"""
import math
import os

ICI = os.path.dirname(os.path.abspath(__file__))
RACINE = os.path.abspath(os.path.join(ICI, "..", ".."))

NOMS_TOF = ["tof_avant_gauche", "tof_avant_droit", "tof_gauche", "tof_droit", "tof_arriere_gauche", "tof_arriere_droit"]
NOMS_LIGNE = ["ligne_avant_gauche", "ligne_avant_droit", "ligne_arriere"]
TAILLE_OBS_BASE = 16   # 6 ToF, 3 lignes, 2 roues, gyro, x, y, cos θ, sin θ
NB_PILE = 4            # mémoire courte : 4 derniers instants, du plus ancien au plus récent
TAILLE_OBS = TAILLE_OBS_BASE * NB_PILE

RAYON_DOHYO = 0.385
HAUTEUR_DOHYO = 0.0254


def lire_parametres(chemin=None):
    """Lit config/parametres.txt -> dict (valeurs numériques en float, autres en str)."""
    chemin = chemin or os.path.join(RACINE, "config", "parametres.txt")
    p = {}
    with open(chemin, encoding="utf-8") as f:
        for ligne in f:
            ligne = ligne.split("#", 1)[0].strip()
            if "=" not in ligne:
                continue
            cle, val = (s.strip() for s in ligne.split("=", 1))
            try:
                p[cle] = float(val)
            except ValueError:
                p[cle] = val
    return p


def omega_max(p):
    return p["moteur_vitesse_vide_tr_min"] * 2 * math.pi / 60 * p["batterie_tension"] / p["moteur_tension_nominale"]


def couple_moteur(p, rapport):
    """Partie « tension » du couple moteur ; la partie « -b.omega » est l'amortissement du HingeJoint (PROTO)."""
    rapport = max(-1.0, min(1.0, rapport))
    return p["moteur_couple_blocage"] * rapport * p["batterie_tension"] / p["moteur_tension_nominale"]


def construire_observation(tof_m, ligne, w_g, w_d, gyro_z, p, x, y, theta):
    """Identique à minisumo::construire_observation (C++). Retourne TAILLE_OBS_BASE flottants.
    x, y, theta : pose sur le dohyo (estimée par l'EKF sur le robot)."""
    om = omega_max(p)
    b = lambda v, a, c: max(a, min(c, v))
    obs = [b(d, 0.0, 1.0) for d in tof_m]
    obs += [1.0 if v > p["seuil_ligne"] else 0.0 for v in ligne]
    obs += [b(w_g / om, -1.5, 1.5), b(w_d / om, -1.5, 1.5), b(gyro_z / 10.0, -1.5, 1.5)]
    obs += [b(x / RAYON_DOHYO, -1.5, 1.5), b(y / RAYON_DOHYO, -1.5, 1.5), math.cos(theta), math.sin(theta)]
    return obs


def hors_dohyo(position):
    """Vrai si le robot est tombé ou a quitté la surface du dohyo."""
    x, y, z = position
    return z < HAUTEUR_DOHYO - 0.006 or math.hypot(x, y) > RAYON_DOHYO + 0.015


def message_texte(recepteur):
    """Lit le paquet courant d'un Receiver Webots en texte, quelle que soit la version de l'API."""
    try:
        return recepteur.getString().rstrip("\x00")
    except Exception:
        return bytes(recepteur.getBytes()).decode("utf-8", "ignore").rstrip("\x00")
