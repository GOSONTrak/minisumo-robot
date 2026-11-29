// minisumo_core : logique du robot mini-sumo, portable (ESP32 / Webots / PC).
// Aucune dépendance à Arduino ni à Webots : uniquement <cmath>, <cstring>, <cstdlib>.
// Sur l'ESP32 : copier ce dossier dans lib/ (PlatformIO) et remplir la structure Capteurs
// à partir des vrais capteurs, puis appliquer Commande aux PWM du DRV8833.
#pragma once
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <cstdio>

namespace minisumo {

constexpr int NB_TOF = 6;     // 0 avant gauche, 1 avant droit, 2 gauche, 3 droit, 4 arrière gauche, 5 arrière droit
constexpr int NB_LIGNE = 3;   // 0 avant gauche, 1 avant droit, 2 arrière
constexpr int TAILLE_OBS_BASE = 16;   // 6 ToF, 3 lignes, 2 roues, gyro, x, y, cos θ, sin θ
constexpr int NB_PILE = 4;            // mémoire courte : les 4 derniers instants (du plus ancien au plus récent)
constexpr int TAILLE_OBS = TAILLE_OBS_BASE * NB_PILE;
constexpr float RAYON_DOHYO = 0.385f;

// ---------------------------------------------------------------- paramètres
struct Parametres {
  float moteur_tension_nominale = 12.0f;
  float moteur_vitesse_vide_tr_min = 300.0f;
  float moteur_couple_blocage = 0.15f;
  float batterie_tension = 7.4f;
  float roue_rayon = 0.015f;
  float roue_entraxe = 0.088f;
  float encodeur_impulsions_par_tour_roue = 1400.0f;
  float periode_commande = 0.008f;
  float pid_kp = 0.06f, pid_ki = 1.5f, pid_kd = 0.0f, pid_limite_integrale = 0.8f;
  float seuil_detection = 0.60f;
  float seuil_ligne = 600.0f;
  float vitesse_attaque = 1.0f, vitesse_recherche = 0.45f;
  float duree_recul_bord = 0.25f, duree_demi_tour_bord = 0.30f;
  float ekf_q_position = 1e-6f, ekf_q_angle = 1e-6f, ekf_q_vitesse = 0.5f, ekf_q_rotation = 4.0f;
  float ekf_r_vitesse_encodeurs = 0.0004f, ekf_r_rotation_encodeurs = 0.04f, ekf_r_gyro = 0.0009f;

  // vitesse maximale de roue à la tension batterie (rad/s)
  float omega_max() const {
    return moteur_vitesse_vide_tr_min * 2.0f * 3.14159265f / 60.0f * (batterie_tension / moteur_tension_nominale);
  }

  // Applique une ligne "cle = valeur" (retourne false si la clé est inconnue).
  bool appliquer(const char* cle, float v) {
    struct E { const char* n; float* p; };
    E t[] = {
      {"moteur_tension_nominale", &moteur_tension_nominale}, {"moteur_vitesse_vide_tr_min", &moteur_vitesse_vide_tr_min},
      {"moteur_couple_blocage", &moteur_couple_blocage}, {"batterie_tension", &batterie_tension},
      {"roue_rayon", &roue_rayon}, {"roue_entraxe", &roue_entraxe},
      {"encodeur_impulsions_par_tour_roue", &encodeur_impulsions_par_tour_roue}, {"periode_commande", &periode_commande},
      {"pid_kp", &pid_kp}, {"pid_ki", &pid_ki}, {"pid_kd", &pid_kd}, {"pid_limite_integrale", &pid_limite_integrale},
      {"seuil_detection", &seuil_detection}, {"seuil_ligne", &seuil_ligne},
      {"vitesse_attaque", &vitesse_attaque}, {"vitesse_recherche", &vitesse_recherche},
      {"duree_recul_bord", &duree_recul_bord}, {"duree_demi_tour_bord", &duree_demi_tour_bord},
      {"ekf_q_position", &ekf_q_position}, {"ekf_q_angle", &ekf_q_angle}, {"ekf_q_vitesse", &ekf_q_vitesse},
      {"ekf_q_rotation", &ekf_q_rotation}, {"ekf_r_vitesse_encodeurs", &ekf_r_vitesse_encodeurs},
      {"ekf_r_rotation_encodeurs", &ekf_r_rotation_encodeurs}, {"ekf_r_gyro", &ekf_r_gyro},
    };
    for (auto& e : t) if (std::strcmp(e.n, cle) == 0) { *e.p = v; return true; }
    return false;
  }

  // Lit un texte complet au format de config/parametres.txt (les clés non numériques sont ignorées).
  void lire_texte(const char* texte) {
    const char* p = texte;
    char ligne[160];
    while (*p) {
      int n = 0;
      while (*p && *p != '\n' && n < 159) ligne[n++] = *p++;
      ligne[n] = 0;
      if (*p == '\n') p++;
      char* diese = std::strchr(ligne, '#'); if (diese) *diese = 0;
      char* egal = std::strchr(ligne, '='); if (!egal) continue;
      *egal = 0;
      char cle[80]; std::sscanf(ligne, " %79s", cle);
      char* fin = nullptr; float v = std::strtof(egal + 1, &fin);
      if (fin != egal + 1) appliquer(cle, v);
    }
  }
};

// ---------------------------------------------------------------- entrées / sorties
struct Capteurs {
  float tof_m[NB_TOF] = {2, 2, 2, 2, 2, 2};  // distance en mètres (2 = rien vu)
  float ligne[NB_LIGNE] = {0, 0, 0};          // valeur IR brute (élevée = blanc)
  float angle_roue_g = 0, angle_roue_d = 0;   // rad cumulés (encodeurs)
  float gyro_z = 0;                           // rad/s
  float temps = 0;                            // s
};

struct Commande {
  float rapport_g = 0, rapport_d = 0;         // rapport cyclique -1..1 (signe = sens)
};

inline float borner(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }

// ---------------------------------------------------------------- PID
class PID {
 public:
  float kp = 0, ki = 0, kd = 0, lim_i = 1;
  void reglage(float p, float i, float d, float l) { kp = p; ki = i; kd = d; lim_i = l; }
  void reset() { integ_ = 0; err_prec_ = 0; premier_ = true; }
  float calcul(float cible, float mesure, float dt) {
    float e = cible - mesure;
    integ_ = borner(integ_ + ki * e * dt, -lim_i, lim_i);  // anti-emballement
    float der = premier_ ? 0.0f : (e - err_prec_) / dt;
    premier_ = false; err_prec_ = e;
    return borner(kp * e + integ_ + kd * der, -1.0f, 1.0f);
  }
 private:
  float integ_ = 0, err_prec_ = 0; bool premier_ = true;
};

// ---------------------------------------------------------------- EKF [x, y, theta, v, omega]
// Prédiction : modèle uniciclo à vitesse constante.
// Mesures : v et omega issus des encodeurs, omega du gyroscope.
// Si encodeurs et gyro divergent (patinage pendant une poussée), on fait moins confiance aux encodeurs.
class EKF {
 public:
  float s[5] = {0, 0, 0, 0, 0};
  float P[5][5];
  float q[5], r[3];
  bool patinage = false;

  void init(const Parametres& p) {
    q[0] = q[1] = p.ekf_q_position; q[2] = p.ekf_q_angle; q[3] = p.ekf_q_vitesse; q[4] = p.ekf_q_rotation;
    r[0] = p.ekf_r_vitesse_encodeurs; r[1] = p.ekf_r_rotation_encodeurs; r[2] = p.ekf_r_gyro;
    reset(0, 0, 0);
  }
  void reset(float x, float y, float th) {
    for (int i = 0; i < 5; i++) { s[i] = 0; for (int j = 0; j < 5; j++) P[i][j] = 0; }
    s[0] = x; s[1] = y; s[2] = th;
    for (int i = 0; i < 5; i++) P[i][i] = 1e-4f;
  }
  void prediction(float dt) {
    float th = s[2], v = s[3], c = std::cos(th), sn = std::sin(th);
    s[0] += v * c * dt; s[1] += v * sn * dt; s[2] += s[4] * dt;
    float F[5][5] = {{1, 0, -v * sn * dt, c * dt, 0}, {0, 1, v * c * dt, sn * dt, 0}, {0, 0, 1, 0, dt}, {0, 0, 0, 1, 0}, {0, 0, 0, 0, 1}};
    float FP[5][5], N[5][5];
    for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) { float a = 0; for (int k = 0; k < 5; k++) a += F[i][k] * P[k][j]; FP[i][j] = a; }
    for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) { float a = 0; for (int k = 0; k < 5; k++) a += FP[i][k] * F[j][k]; N[i][j] = a; }
    for (int i = 0; i < 5; i++) { for (int j = 0; j < 5; j++) P[i][j] = N[i][j]; P[i][i] += q[i] * dt; }
  }
  void correction(float v_enc, float w_enc, float w_gyro) {
    patinage = std::fabs(w_enc - w_gyro) > 1.5f;
    float R[3] = {r[0], r[1], r[2]};
    if (patinage) { R[0] *= 100; R[1] *= 100; }
    const int idx[3] = {3, 4, 4};              // H sélectionne v, omega, omega
    float z[3] = {v_enc, w_enc, w_gyro};
    float S[3][3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) S[i][j] = P[idx[i]][idx[j]] + (i == j ? R[i] : 0);
    float Si[3][3];
    if (!inverse3(S, Si)) return;
    float K[5][3];                              // K = P H^T S^-1
    for (int i = 0; i < 5; i++) for (int j = 0; j < 3; j++) { float a = 0; for (int k = 0; k < 3; k++) a += P[i][idx[k]] * Si[k][j]; K[i][j] = a; }
    float y[3]; for (int i = 0; i < 3; i++) y[i] = z[i] - s[idx[i]];
    for (int i = 0; i < 5; i++) for (int j = 0; j < 3; j++) s[i] += K[i][j] * y[j];
    float KH[5][5] = {};                        // P = (I - K H) P
    for (int i = 0; i < 5; i++) for (int j = 0; j < 3; j++) KH[i][idx[j]] += K[i][j];
    float N[5][5];
    for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) { float a = P[i][j]; for (int k = 0; k < 5; k++) a -= KH[i][k] * P[k][j]; N[i][j] = a; }
    for (int i = 0; i < 5; i++) for (int j = 0; j < 5; j++) P[i][j] = 0.5f * (N[i][j] + N[j][i]);
  }
 private:
  static bool inverse3(const float a[3][3], float o[3][3]) {
    float d = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if (std::fabs(d) < 1e-20f) return false;
    float id = 1.0f / d;
    o[0][0] = (a[1][1] * a[2][2] - a[1][2] * a[2][1]) * id; o[0][1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * id; o[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * id;
    o[1][0] = (a[1][2] * a[2][0] - a[1][0] * a[2][2]) * id; o[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * id; o[1][2] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * id;
    o[2][0] = (a[1][0] * a[2][1] - a[1][1] * a[2][0]) * id; o[2][1] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * id; o[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * id;
    return true;
  }
};

// ---------------------------------------------------------------- observation (identique à commun_py/commun.py)
// x, y, theta : pose estimée par l'EKF dans le repère du dohyo (origine au centre)
inline void construire_observation(const Capteurs& c, float w_g, float w_d, float omega_max, float seuil_ligne,
                                   float x, float y, float theta, float obs[TAILLE_OBS_BASE]) {
  for (int i = 0; i < NB_TOF; i++) obs[i] = borner(c.tof_m[i], 0.0f, 1.0f);
  for (int i = 0; i < NB_LIGNE; i++) obs[6 + i] = c.ligne[i] > seuil_ligne ? 1.0f : 0.0f;
  obs[9] = borner(w_g / omega_max, -1.5f, 1.5f);
  obs[10] = borner(w_d / omega_max, -1.5f, 1.5f);
  obs[11] = borner(c.gyro_z / 10.0f, -1.5f, 1.5f);
  obs[12] = borner(x / RAYON_DOHYO, -1.5f, 1.5f);
  obs[13] = borner(y / RAYON_DOHYO, -1.5f, 1.5f);
  obs[14] = std::cos(theta);
  obs[15] = std::sin(theta);
}

// Pile des NB_PILE dernières observations (mémoire courte de l'IA)
class PileObservations {
 public:
  void vider() { n_ = 0; }
  void ajouter(const float* o) {
    if (n_ == 0) { for (int k = 0; k < NB_PILE; k++) copier(k, o); n_ = NB_PILE; return; }
    for (int k = 0; k < NB_PILE - 1; k++) for (int i = 0; i < TAILLE_OBS_BASE; i++) pile_[k][i] = pile_[k + 1][i];
    copier(NB_PILE - 1, o);
  }
  void assembler(float sortie[TAILLE_OBS]) const {
    for (int k = 0; k < NB_PILE; k++) for (int i = 0; i < TAILLE_OBS_BASE; i++) sortie[k * TAILLE_OBS_BASE + i] = pile_[k][i];
  }
 private:
  float pile_[NB_PILE][TAILLE_OBS_BASE] = {};
  int n_ = 0;
  void copier(int k, const float* o) { for (int i = 0; i < TAILLE_OBS_BASE; i++) pile_[k][i] = o[i]; }
};

}  // namespace minisumo

#include "politique_mlp.hpp"
#include "cerveau.hpp"
