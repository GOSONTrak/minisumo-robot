// Inférence du réseau de neurones entraîné (PPO, MlpPolicy) : couches denses + tanh.
// Les poids sont dans politique_poids.hpp, généré par outils/export_politique.py.
// Aucune allocation dynamique : utilisable tel quel sur ESP32-S3.
#pragma once
#include "politique_poids.hpp"

namespace minisumo {

class PolitiqueMLP {
 public:
  static constexpr int LARGEUR_MAX = 128;
  // disponible seulement si le réseau exporté attend bien TAILLE_OBS entrées
  bool disponible() const { return poids::DISPONIBLE && poids::TAILLES[0] == TAILLE_OBS; }

  // obs : TAILLE_OBS valeurs ; sortie : 2 rapports cycliques dans [-1, 1]
  void evaluer(const float* obs, float sortie[2]) const {
    float a[LARGEUR_MAX], b[LARGEUR_MAX];
    for (int i = 0; i < poids::TAILLES[0]; i++) a[i] = obs[i];
    for (int c = 0; c < poids::NB_COUCHES; c++) {
      const int n_in = poids::TAILLES[c], n_out = poids::TAILLES[c + 1];
      const float* W = poids::W[c];
      const float* B = poids::B[c];
      for (int o = 0; o < n_out; o++) {
        float s = B[o];
        for (int i = 0; i < n_in; i++) s += W[o * n_in + i] * a[i];
        b[o] = (c < poids::NB_COUCHES - 1) ? std::tanh(s) : s;
      }
      for (int o = 0; o < n_out; o++) a[o] = b[o];
    }
    sortie[0] = borner(a[0], -1.0f, 1.0f);
    sortie[1] = borner(a[1], -1.0f, 1.0f);
  }
};

}  // namespace minisumo
