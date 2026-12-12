# Simulateur MATLAB — PID / KF / EKF / LQR

Banc d'essai interactif des correcteurs du mini-sumo. Les classes sont des
**transpositions fidèles** du firmware ESP32 : les gains trouvés ici se
recopient directement dans le code embarqué.

![aperçu](preview.png)

## Lancement

```matlab
cd matlab_sim
run_sim
```

Validation sans interface :

```matlab
test_headless    % physique + régulation, avec assertions
smoke_gui        % construction de l'interface
verify_render    % génère preview.png
```

Testé sur MATLAB R2024b. Aucune toolbox requise (MATLAB de base uniquement).

---

## Commandes de la barre du haut

| Bouton | Effet |
|---|---|
| **Lancer** / **Pause** | Démarre et suspend la simulation elle-même (le temps s'arrête). |
| **ARRÊT** | Arrêt d'urgence. La simulation **continue de tourner**, mais la consigne moteur est forcée à zéro quelle que soit la stratégie en cours — l'équivalent de la commande MQTT `STOP` ou de `STBY` à LOW sur le TB6612. Les PID sont vidés et la tenue de cap relâchée. Le bouton devient **REPRENDRE** ; au relâchement le robot repart d'un état propre, sur le cap où il s'est immobilisé. |
| **Reset** | Remet tout à zéro : pose, filtres, correcteurs, courbes, arrêt d'urgence. |
| **Choc latéral** | Injecte une impulsion de lacet de 150 ms, pour voir le LQR rattraper une poussée adverse. |
| Curseur 0,25× → 4× | Vitesse de simulation. À 0,25× on voit le détail d'un transitoire ; à 4× on observe une dérive sur la durée. |

Deux boutons distincts parce que ce sont deux choses différentes : **Pause**
gèle l'observation, **ARRÊT** est une entrée de commande qui traverse la boucle
de régulation. Utilise ARRÊT en plein virage pour voir combien de temps le
robot met vraiment à s'immobiliser — c'est le chiffre qui compte quand tu sors
du dohyo.

## Ce que tu vois

| Zone | Contenu |
|---|---|
| **Vue 3D** | Robot réel en bleu opaque, estimation EKF en orange transparent. L'écart entre les deux **est** l'erreur d'odométrie. Traces au sol : trajectoire vraie (trait plein) vs trajectoire estimée (pointillés). |
| **Vitesse roue** | Consigne, vitesse vraie, mesure encodeur brute (quantifiée), sortie du filtre de Kalman. |
| **Commande PWM** | Feedforward, correction PID, total. Les pointillés rouges à ±255 montrent la saturation. |
| **Cap θ** | Cible de tenue de cap (LQR), cap vrai, cap estimé par l'EKF. |
| **Erreur EKF** | Erreur de position réelle vs enveloppe 3σ annoncée par le filtre. Quand la rouge dépasse la bleue, **le filtre est confiant et faux**. |

La barre du haut affiche en continu : erreur RPM RMS, dérive EKF, erreur de
cap, gain de Kalman, et un témoin de saturation PWM.

---

## Fichiers

| Fichier | Rôle | Correspondance firmware |
|---|---|---|
| `SumoPID.m` | Correcteur PID | `esp32/lib/tools/PID.hpp` — réplique exacte |
| `SumoLQR.m` | Régulateur de cap et de courbure | `esp32/lib/tools/LQR.hpp` — réplique exacte |
| `SumoEKF.m` | Filtre de Kalman étendu, pose (x, y, θ) | `esp32/lib/tools/EKF.hpp` — réplique exacte |
| `SumoKF.m` | Filtre de Kalman **linéaire** sur la vitesse roue | ⚠️ n'existe pas dans le firmware |
| `SumoPlant.m` | Modèle physique + capteurs simulés | — |
| `SumoLoop.m` | Cascade feedforward → LQR → PID à 200 Hz | `taskEncoders` dans `Tasks.hpp` |
| `sumoScenario.m` | Consignes moteur (joue le rôle des stratégies) | `taskStrategy` |
| `SumoSim.m` | Interface | — |

---

## KF et EKF : pourquoi les deux

Ils ont **la même structure** — prédire, mesurer, corriger proportionnellement
à la confiance relative. La différence tient en un point :

- Le **KF linéaire** (`SumoKF`) s'applique quand le modèle est linéaire. Ici :
  la vitesse d'une roue. `F` et `H` sont des matrices constantes.
- L'**EKF** (`SumoEKF`) s'applique quand il ne l'est pas. Ici : la pose, parce
  que `x += d·cos(θ)` n'est pas linéaire en θ. Le « E » consiste à **linéariser
  localement** le modèle à chaque pas, en calculant le jacobien `F` autour de
  l'estimation courante. C'est exactement la matrice `F` de `EKF.hpp:67`.

Regarde les deux côte à côte dans l'onglet *KF / EKF* : même paramètre `q`
(confiance dans le modèle), même paramètre `r` (confiance dans la mesure), même
gain de Kalman qui arbitre entre les deux.

Le KF linéaire a aussi une utilité pratique immédiate — voir plus bas.

---

## Cinq expériences à faire

### 1. Pourquoi `kd` est inutilisable sur ton robot

Scénario *Échelon de vitesse*. Regarde la courbe grise (mesure brute) : elle
oscille de ±5 RPM autour de la verte (vitesse vraie). Ce n'est pas du bruit
capteur, c'est de la **quantification** : à 200 Hz et 1400 pulses/tour, une
fenêtre de 5 ms ne contient qu'une quinzaine de pulses, donc ±1 pulse vaut déjà
±8 RPM.

Monte `kd` à 0.05 → la commande PWM devient un hachoir. Coche maintenant
« PID sur RPM filtré par le KF » → `kd` redevient exploitable.

C'est la réponse à la question « pourquoi le terme D est-il à zéro partout dans
le firmware ». Il n'est pas inutile, il est juste inutilisable **sans filtrage
préalable**.

### 2. Le windup que l'anti-windup ne voit pas

Onglet *Perturbations* : monte « Charge / frottement » à 0.6. Le feedforward ne
suffit plus, le PID compense, et la commande totale sature à 255.

L'intégrateur continue pourtant de se charger, parce qu'il ne sait pas que la
somme `feedforward + PID` a été écrêtée — il ne surveille que sa propre sortie.
Ramène la charge à 0 : le robot met plusieurs secondes à redescendre, le temps
de décharger l'intégrateur.

Coche « Anti-windup tenant compte du feedforward » et refais l'essai.

### 3. Le `reset()` qui vide l'intégrateur

Scénario *Créneaux de vitesse*, qui alterne 80 ↔ 180 toutes les 1,5 s.

Avec la case « reset() sur changement de consigne » cochée (comportement
firmware, `Tasks.hpp:641`), l'intégrale est jetée à chaque créneau et le PID
renvoie 0 pendant un cycle complet. Décoche-la et compare le temps de montée.

### 4. Le LQR de cap

Onglet *Perturbations* : « Gain moteur droit » à 1.08 — un déséquilibre de 8 %,
tout à fait réaliste entre deux N20.

- LQR désactivé : le robot part en banane, ~9° de dérive en 4 s.
- LQR activé : ~1°.

Joue ensuite sur `K1`. Trop bas → la correction est molle. Trop haut → le robot
oscille autour de son cap. `K2` est l'amortissement : il utilise ω mesuré par
le gyroscope au lieu d'une dérivée numérique, c'est pour ça que le LQR ne
souffre pas du bruit qui rend `kd` inutilisable.

### 5. Quand l'EKF ment

Onglet *Perturbations* : « Glissement roue droite » à 0.06.

Le fantôme orange se décolle du robot bleu. Mais regarde la courbe d'erreur : la
rouge (erreur réelle) monte bien au-dessus de la bleue pointillée (3σ annoncé).

**Le filtre est confiant et faux.** C'est logique : les encodeurs mesurent la
rotation du *moteur*, pas le déplacement au *sol*. Un glissement est
structurellement invisible pour eux, donc l'EKF ne peut ni le détecter ni
augmenter son incertitude. Aucun réglage de `qXY` ou `rIMU` ne corrigera ça — il
faudrait une mesure absolue (lidar, balises).

C'est probablement ce qui explique une partie de la dérive de tes stratégies
Triangle et Square.

---

## Transposer les réglages vers le firmware

| Réglé dans le simulateur | Où dans le firmware | Comment |
|---|---|---|
| `kp`, `ki`, `kd` | `main.cpp:67-68` | MQTT `PID:KP:<v>` — fonctionne |
| Limites PID | `main.cpp:174-175` | recompiler |
| `qXY`, `qTheta`, `rIMU` | `EKF.hpp:137-139` | recompiler |
| `SLIP_FACTOR` | `EKF.hpp:56` | recompiler |
| `K1`, `K2`, `K_OMEGA`, `U_MAX` | `LQR.hpp:39-42` | **recompiler obligatoirement** |

### ⚠️ Les gains LQR ne sont pas réglables à chaud

Dans `LQR.hpp` ce sont des `static constexpr`. Les commandes MQTT
`PID:YAW:KP` etc. existent, sont parsées, loggées… et appliquées à `pidYaw`,
**qui n'est jamais appelé** (remplacé par `lqrYaw`, cf. `Tasks.hpp:30`).

Donc : le contrôleur qui agit n'est pas réglable, et le chemin de réglage qui
existe ne fait rien. Deux options —

1. **Le plus rapide** : régler ici, recopier les valeurs dans `LQR.hpp`, reflasher.
2. **Le plus propre** : transformer les `static constexpr` de `LQR.hpp` en
   membres non statiques, et rebrancher les callbacks `onPidYawKp/Ki/Kd` sur
   `lqrYaw.K1 / K2` au lieu de `pidYaw`.

Le KF linéaire (`SumoKF`) n'a **pas** d'équivalent embarqué. Si l'expérience 1
te convainc, il faudra l'écrire en C++ — c'est une trentaine de lignes, l'état
tenant dans un vecteur 2×1.

---

## Écarts assumés avec le firmware

- **`dt` est passé en argument** au lieu d'être mesuré par `micros()`.
  `taskEncoders` étant strictement périodique (`vTaskDelayUntil`), c'est
  équivalent — et ça évite de simuler le jitter d'horloge.
- **Gains LQR réglables** (propriétés au lieu de `static constexpr`), sinon le
  tuning serait impossible.
- **Modèle moteur du 1er ordre** avec zone morte. La vraie réponse d'un N20 sous
  charge est plus riche (frottement sec non linéaire, effet de la tension
  batterie). `tau` et « Zone morte PWM » sont réglables pour recaler le modèle
  sur des mesures réelles.
- **`MAX_V_MMS = 350`** est repris tel quel de `LQR.hpp` pour le calcul de
  `B_RAD`, alors que 150 RPM avec une roue de 29,07 mm donne plutôt 228 mm/s.
  L'incohérence est dans le firmware ; elle est conservée ici pour rester
  fidèle. À vérifier sur le robot.
