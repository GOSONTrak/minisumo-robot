# Simulation Webots du robot mini-sumo

> Première version, indépendante du firmware de `esp32/` : elle utilise son propre cœur portable `minisumo_core/`. L'alignement sur les stratégies, l'EKF et le protocole MQTT V1 du firmware reste à faire.

Environnement de simulation du mini-sumo (châssis 98 × 98 mm, N20 + encodeurs, 6 ToF Waveshare, 3 capteurs de ligne, IMU, ESP32-S3).
Il sert à quatre choses : tester la stratégie de combat, régler le PID et l'EKF, servir de jumeau numérique pour l'IHM, et entraîner une IA.

**Principe clé : la logique du robot est dans `minisumo_core/`, en C++ portable.** Le même code tourne dans Webots et sur l'ESP32. Ce qui est réglé en simulation est exactement ce qui sera flashé.

## Contenu

| Dossier | Rôle |
|---|---|
| `minisumo_core/` | Logique du robot, sans Arduino ni Webots : stratégie (machine d'états), PID de vitesse, EKF [x, y, θ, v, ω] avec détection de patinage, réseau de neurones de l'IA |
| `config/parametres.txt` | Paramètres partagés (moteur, roues, PID, stratégie, EKF, MQTT) |
| `protos/` | Robot `MiniSumo` (ton châssis STL) et `Dohyo` (Ø 77 cm, bordure blanche) |
| `worlds/` | Les 4 scènes, voir plus bas |
| `controllers/cerveau_minisumo/` | Contrôleur C++ : relie les capteurs simulés à `minisumo_core` |
| `controllers/arbitre/` | Départ à 5 s, détection de sortie, score, `journaux/resultats_combats.csv` |
| `controllers/passerelle_mqtt/` | Télémétrie vers l'IHM, commandes depuis l'IHM (stratégie, consigne manuelle, PID en direct) |
| `controllers/pont_esp32/` | ESP32 dans la boucle : le vrai ESP32 pilote le robot simulé via MQTT |
| `controllers/entrainement_ia/` | Apprentissage par renforcement (PPO, stable-baselines3) |
| `outils/` | `analyse_journal.py` (courbes PID et EKF), `export_politique.py` (IA vers en-tête C++) |
| `esp32_exemple/` | Firmware PlatformIO d'exemple pour l'ESP32 dans la boucle |

## Installation (Windows)

1. **Webots** : télécharger la version R2025a ou plus récente sur cyberbotics.com, puis l'installer. Le compilateur C++ est fourni avec Webots.
2. **Python 3.10 à 3.12** : dans Webots, aller dans *Tools → Preferences → Python command* et indiquer le Python à utiliser (par exemple `python`).
3. **Paquets Python** : dans un terminal, depuis ce dossier :
   ```
   python -m pip install -r requirements.txt
   ```
4. **MQTT (optionnel, pour l'IHM et l'ESP32)** : installer Mosquitto et lancer le service. L'hôte et le port se règlent dans `config/parametres.txt`.
5. **Compiler le cerveau C++** : ouvrir `worlds/combat.wbt`, ouvrir `controllers/cerveau_minisumo/cerveau_minisumo.cpp` dans l'éditeur de Webots, puis cliquer sur **Build** (l'icône d'engrenage). C'est à refaire après chaque modification de `minisumo_core` ou de `politique_poids.hpp`.

## Les 4 scènes

### 1. `combat.wbt` : stratégie de combat
Le robot A (`--strategie=attaque`) affronte le robot B (`--strategie=prudente`). L'arbitre joue 10 manches.
- Pour changer les stratégies, modifier `controllerArgs` de chaque robot dans l'arbre de la scène. Valeurs possibles : `attaque`, `prudente`, `ia`, `manuel`, `essai_pid`.
- Pour surcharger un paramètre sans toucher au fichier : `--seuil_detection=0.5`, `--vitesse_recherche=0.6`, etc.
- Ajouter `--aleatoire` à l'arbitre pour varier les positions de départ.
- Résultats : `journaux/resultats_combats.csv`, et la console de Webots.

### 2. `essai_pid_ekf.wbt` : réglage du PID et de l'EKF
Le robot suit un profil en boucle de 12 s : échelons avant et arrière, rotation sur place, virage. Il enregistre `journaux/robot_a_essai_pid.csv`.
```
python outils/analyse_journal.py journaux/robot_a_essai_pid.csv
```
Le script affiche le dépassement, le temps de montée et l'erreur de l'EKF par rapport à la vérité terrain, et enregistre les courbes en PNG.
On règle ensuite `pid_kp`, `pid_ki` et `ekf_*` dans `config/parametres.txt`. On peut aussi les régler en direct depuis MQTT (voir ci-dessous).

### 3. `entrainement_ia.wbt` : entraîner une IA
Ouvrir la scène : l'entraînement démarre en mode rapide (1 000 000 pas par défaut, avec un adversaire immobile, puis « prudente », puis « attaque », selon le taux de victoire ; progression dans `journaux/progression_ia.csv`). Les sauvegardes vont dans `modeles/` tous les 50 000 pas.
- Pour suivre l'apprentissage : `tensorboard --logdir journaux/tensorboard`.
- Pour voir l'IA jouer : remplacer `--pas=1000000` par `--evaluer`.
- Pour la passer en C++ (Webots et ESP32) :
  ```
  python outils/export_politique.py
  ```
  puis recompiler `cerveau_minisumo` et utiliser `--strategie=ia`. Le réseau (12 → 64 → 64 → 2, environ 5 000 paramètres, environ 20 Ko) tient largement dans l'ESP32-S3.

### 4. `jumeau_esp32.wbt` : ESP32 dans la boucle
Le robot A n'a pas de cerveau simulé : il publie ses capteurs sur `minisumo/esp32/capteurs` et applique les rapports cycliques reçus sur `minisumo/esp32/commande`.
- Flasher `esp32_exemple/` avec PlatformIO, après avoir renseigné le Wi-Fi et l'IP du PC dans `src/main.cpp`.
- Sécurité : sans commande pendant 100 ms, les moteurs sont coupés.

## Jumeau numérique : sujets MQTT

| Sujet | Sens | Contenu |
|---|---|---|
| `minisumo/<robot>/telemetrie` | simulation → IHM | JSON à 25 Hz : `etat`, `w_g`, `w_d`, consignes, rapports, EKF (`x`, `y`, `theta`, `v`, `omega`), `patinage`, `tof[6]`, `ligne[3]`, `vrai[3]` |
| `minisumo/<robot>/commande` | IHM → simulation | `{"strategie":"attaque"}`, `{"g":10,"d":10}` (rad/s, mode manuel), `{"g":0.5,"d":0.5,"directe":1}` (PWM), `{"kp":0.08,"ki":1.2,"kd":0}` |
| `minisumo/arbitre` | simulation → IHM | `START 5`, `STOP` |

`<robot>` vaut `robot_a` ou `robot_b`, ou `*` pour viser les deux. Les sujets sont pensés pour que l'IHM C#/Avalonia parle de la même façon au robot simulé et au vrai.

## Modèle physique et hypothèses (à vérifier sur le vrai robot)

- **Moteur** : droite couple-vitesse d'un moteur CC. Par défaut, JGA12-N20 à 300 tr/min sous 12 V avec un couple de blocage de 0,15 N·m, alimenté en 7,4 V, ce qui donne environ 19 rad/s à la roue, soit environ 0,29 m/s. **À ajuster selon la variante achetée.** Si tu changes `moteur_couple_blocage` ou `moteur_vitesse_vide_tr_min`, mets à jour `amortissementMoteur` (= couple de blocage ÷ vitesse à vide en rad/s) dans le robot.
- **Encodeurs** : 1 400 impulsions par tour de roue, quantifiées comme les vrais.
- **Adhérence** : pneu/dohyo μ = 1,1 ; lame/dohyo μ = 0,25. **Masse** : 300 g par défaut (champ `masse`, 500 g maximum).
- **ToF** : 2 à 200 cm, bruit d'environ 2 %, 50 Hz. **Capteurs de ligne** : réflexion IR, noir ≈ 420, blanc ≈ 800 (seuil 600).
- Les capteurs `verite_*` (GPS, orientation) ne servent qu'aux journaux, pour évaluer l'EKF. Le cerveau ne les utilise pas, sauf pour initialiser l'EKF au départ.

## Limites connues
- Les fichiers Webots ont été écrits sans pouvoir être exécutés dans Webots ici. Le cœur C++ est compilé et testé, et les scripts Python sont vérifiés. Si un détail de version de Webots coince à l'ouverture, le message d'erreur de la console indique la ligne en cause.
- L'IA est entraînée avec une décision toutes les 32 ms, mais le cerveau C++ l'évalue toutes les 8 ms. C'est normalement sans effet, mais c'est à surveiller.
