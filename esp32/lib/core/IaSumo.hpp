#pragma once
// ═══════════════════════════════════════════════════════════════
//  IaSumo.hpp — Cerveau IA du mini-sumo (réseau PPO entraîné dans Webots)
//
//  Partie pure, sans Arduino ni FreeRTOS : testable sur PC.
//  Modèle : MEILLEUR_cdm_9400896 — 64 entrées (16 valeurs x 4 instants),
//           2 couches cachées de 64 neurones (tanh), 2 sorties (roues).
//  Les poids sont dans politique_poids.hpp (généré par export_politique.py).
//
//  L'observation doit être IDENTIQUE à celle de l'entraînement
//  (commun_py/commun.py, version sans IMU) :
//   [0..5]  ToF en m, bornés [0, 1], ordre : avant G, avant D, gauche, droit, arrière G, arrière D
//           (rien vu = 1.0, jamais 0)
//   [6..8]  lignes blanches 0/1, ordre : avant G, avant D, arrière
//   [9,10]  vitesse roue G, D (rad/s) / OMEGA_MAX, bornée [-1.5, 1.5]
//   [11]    gyro lacet (rad/s, sens trigo positif) / 10, borné [-1.5, 1.5]
//   [12,13] x, y (m, origine = centre du dohyo) / 0.385, bornés [-1.5, 1.5]
//   [14,15] cos θ, sin θ
// ═══════════════════════════════════════════════════════════════
#include <cmath>
#include "politique_poids.hpp"

namespace ia_sumo {

constexpr int   NB_BASE     = 16;            // valeurs par instant
constexpr int   NB_PILE     = 4;             // 4 derniers instants (plus ancien -> plus récent)
constexpr int   NB_ENTREES  = NB_BASE * NB_PILE;
constexpr float OMEGA_MAX   = 19.37f;        // rad/s — valeur de l'entraînement, ne pas changer
constexpr float RAYON_DOHYO = 0.385f;        // m
constexpr int   LARGEUR_MAX = 128;

static_assert(minisumo::poids::TAILLES[0] == NB_ENTREES, "politique_poids.hpp n'attend pas 64 entrées");

struct Mesures {
    float tof_m[6];      // m ; mettre 1.0 pour un capteur absent ou qui ne voit rien
    bool  ligne[3];      // true = ligne blanche vue
    float w_g, w_d;      // rad/s, positif = vers l'avant
    float gyro_z;        // rad/s, positif = rotation vers la gauche (trigo)
    float x, y, theta;   // m, m, rad — repère du dohyo, origine au centre
};

inline float borner(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

class CerveauIA {
public:
    void reset() { _n = 0; }

    // Une décision : retourne les rapports cycliques gauche/droite dans [-1, 1]
    void decider(const Mesures& m, float& sortie_g, float& sortie_d) {
        float base[NB_BASE];
        for (int i = 0; i < 6; i++) base[i] = borner(m.tof_m[i], 0.0f, 1.0f);
        for (int i = 0; i < 3; i++) base[6 + i] = m.ligne[i] ? 1.0f : 0.0f;
        base[9]  = borner(m.w_g / OMEGA_MAX, -1.5f, 1.5f);
        base[10] = borner(m.w_d / OMEGA_MAX, -1.5f, 1.5f);
        base[11] = borner(m.gyro_z / 10.0f, -1.5f, 1.5f);
        base[12] = borner(m.x / RAYON_DOHYO, -1.5f, 1.5f);
        base[13] = borner(m.y / RAYON_DOHYO, -1.5f, 1.5f);
        base[14] = std::cos(m.theta);
        base[15] = std::sin(m.theta);
        _empiler(base);
        float obs[NB_ENTREES];
        for (int k = 0; k < NB_PILE; k++)
            for (int i = 0; i < NB_BASE; i++) obs[k * NB_BASE + i] = _pile[k][i];
        float out[2];
        evaluer(obs, out);
        sortie_g = out[0]; sortie_d = out[1];
    }

    // Calcul du réseau (couches denses, tanh sauf la dernière)
    static void evaluer(const float* obs, float sortie[2]) {
        namespace P = minisumo::poids;
        float a[LARGEUR_MAX], b[LARGEUR_MAX];
        for (int i = 0; i < P::TAILLES[0]; i++) a[i] = obs[i];
        for (int c = 0; c < P::NB_COUCHES; c++) {
            const int n_in = P::TAILLES[c], n_out = P::TAILLES[c + 1];
            for (int o = 0; o < n_out; o++) {
                float s = P::B[c][o];
                for (int i = 0; i < n_in; i++) s += P::W[c][o * n_in + i] * a[i];
                b[o] = (c < P::NB_COUCHES - 1) ? std::tanh(s) : s;
            }
            for (int o = 0; o < n_out; o++) a[o] = b[o];
        }
        sortie[0] = borner(a[0], -1.0f, 1.0f);
        sortie[1] = borner(a[1], -1.0f, 1.0f);
    }

private:
    float _pile[NB_PILE][NB_BASE] = {};
    int   _n = 0;
    void _empiler(const float* o) {
        if (_n == 0) {                       // premier appel : on remplit les 4 instants
            for (int k = 0; k < NB_PILE; k++) for (int i = 0; i < NB_BASE; i++) _pile[k][i] = o[i];
            _n = NB_PILE; return;
        }
        for (int k = 0; k < NB_PILE - 1; k++) for (int i = 0; i < NB_BASE; i++) _pile[k][i] = _pile[k + 1][i];
        for (int i = 0; i < NB_BASE; i++) _pile[NB_PILE - 1][i] = o[i];
    }
};

}  // namespace ia_sumo
