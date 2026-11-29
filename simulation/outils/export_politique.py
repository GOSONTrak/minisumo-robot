"""Convertit le modèle PPO entraîné (modeles/ppo_minisumo.zip) en en-tête C++ minisumo_core/politique_poids.hpp.

Le même en-tête sert au contrôleur Webots (recompiler cerveau_minisumo) et au firmware ESP32.
Usage :  python outils/export_politique.py [chemin_du_modele.zip]
"""
import os
import sys

import numpy as np
from stable_baselines3 import PPO

RACINE = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
chemin = sys.argv[1] if len(sys.argv) > 1 else os.path.join(RACINE, "modeles", "ppo_minisumo.zip")
sortie = os.path.join(RACINE, "minisumo_core", "politique_poids.hpp")

modele = PPO.load(chemin, device="cpu")
pol = modele.policy
couches = [m for m in pol.mlp_extractor.policy_net if hasattr(m, "weight")] + [pol.action_net]
activations = [type(m).__name__ for m in pol.mlp_extractor.policy_net if not hasattr(m, "weight")]
if any(a != "Tanh" for a in activations):
    sys.exit(f"Activation non prise en charge : {activations} (attendu : Tanh)")

tailles = [couches[0].in_features] + [c.out_features for c in couches]
if max(tailles) > 128:
    sys.exit("Couches trop larges pour PolitiqueMLP::LARGEUR_MAX (128).")


def tableau(nom, v):
    v = np.asarray(v, dtype=np.float32).ravel()
    lignes = [", ".join(f"{x:.7g}f" for x in v[i:i + 8]) for i in range(0, len(v), 8)]
    return f"static const float {nom}[{len(v)}] = {{\n  " + ",\n  ".join(lignes) + "\n};\n"


with open(sortie, "w", encoding="utf-8") as f:
    f.write("// Fichier généré par outils/export_politique.py : ne pas modifier à la main.\n")
    f.write(f"// Source : {os.path.basename(chemin)} ; architecture : {' -> '.join(map(str, tailles))} (tanh)\n")
    f.write("#pragma once\nnamespace minisumo { namespace poids {\n")
    f.write("constexpr bool DISPONIBLE = true;\n")
    f.write(f"constexpr int NB_COUCHES = {len(couches)};\n")
    f.write(f"constexpr int TAILLES[NB_COUCHES + 1] = {{{', '.join(map(str, tailles))}}};\n")
    for i, c in enumerate(couches):
        f.write(tableau(f"W{i}", c.weight.detach().cpu().numpy()))   # [sortie][entrée], ligne par ligne
        f.write(tableau(f"B{i}", c.bias.detach().cpu().numpy()))
    f.write(f"static const float* const W[NB_COUCHES] = {{{', '.join(f'W{i}' for i in range(len(couches)))}}};\n")
    f.write(f"static const float* const B[NB_COUCHES] = {{{', '.join(f'B{i}' for i in range(len(couches)))}}};\n")
    f.write("}}  // namespace minisumo::poids\n")

nb = sum(c.weight.numel() + c.bias.numel() for c in couches)
print(f"Écrit : {sortie}  ({nb} paramètres, {nb * 4 / 1024:.1f} Ko en flash)")
print("Recompiler cerveau_minisumo dans Webots, puis utiliser --strategie=ia.")
