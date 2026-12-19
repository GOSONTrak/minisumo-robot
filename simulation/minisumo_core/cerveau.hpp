// Cerveau du robot : estimation (vitesses de roues, EKF), stratégie de combat, asservissement PID.
// Appeler pas() à chaque période de commande avec les capteurs ; appliquer la Commande retournée.
#pragma once

namespace minisumo {

enum class TypeStrategie { ATTAQUE, PRUDENTE, IA, ESSAI_PID, MANUEL, DEFENSEUR };
enum class Etat { ATTENTE, RECHERCHE, ALIGNEMENT, ATTAQUE, BORD_RECUL, BORD_DEMI_TOUR, BORD_AVANCE, ARRET, ESSAI, MANUEL, IA };

inline const char* nom_etat(Etat e) {
  switch (e) {
    case Etat::ATTENTE: return "ATTENTE"; case Etat::RECHERCHE: return "RECHERCHE"; case Etat::ALIGNEMENT: return "ALIGNEMENT";
    case Etat::ATTAQUE: return "ATTAQUE"; case Etat::BORD_RECUL: return "BORD_RECUL"; case Etat::BORD_DEMI_TOUR: return "BORD_DEMI_TOUR";
    case Etat::BORD_AVANCE: return "BORD_AVANCE"; case Etat::ARRET: return "ARRET"; case Etat::ESSAI: return "ESSAI";
    case Etat::MANUEL: return "MANUEL"; case Etat::IA: return "IA";
  }
  return "?";
}

inline TypeStrategie strategie_depuis_texte(const char* t) {
  if (!std::strcmp(t, "prudente") || !std::strcmp(t, "simple")) return TypeStrategie::PRUDENTE;
  if (!std::strcmp(t, "ia")) return TypeStrategie::IA;
  if (!std::strcmp(t, "essai_pid")) return TypeStrategie::ESSAI_PID;
  if (!std::strcmp(t, "manuel")) return TypeStrategie::MANUEL;
  if (!std::strcmp(t, "defenseur")) return TypeStrategie::DEFENSEUR;
  return TypeStrategie::ATTAQUE;
}

class Cerveau {
 public:
  Parametres p;
  TypeStrategie strategie = TypeStrategie::ATTAQUE;
  EKF ekf;
  PID pid_g, pid_d;
  PolitiqueMLP politique;
  PileObservations pile;

  // --- télémétrie (lecture seule)
  Etat etat = Etat::ARRET;
  float w_g = 0, w_d = 0;            // vitesses de roues mesurées (rad/s)
  float cible_g = 0, cible_d = 0;    // consignes de vitesse (rad/s), ou rapports si mode direct
  bool consigne_directe = false;     // true : cible_* sont des rapports cycliques (IA, manuel direct)
  Commande cmd;

  void init(const Parametres& prm, TypeStrategie st) {
    p = prm; strategie = st;
    pid_g.reglage(p.pid_kp, p.pid_ki, p.pid_kd, p.pid_limite_integrale);
    pid_d.reglage(p.pid_kp, p.pid_ki, p.pid_kd, p.pid_limite_integrale);
    ekf.init(p);
    etat = (st == TypeStrategie::ESSAI_PID) ? Etat::ESSAI : (st == TypeStrategie::MANUEL ? Etat::MANUEL : Etat::ARRET);
  }

  // Signal de départ de l'arbitre : le robot attend "delai" secondes (5 s en compétition).
  void demarrer(float temps, float delai, float x0 = 0, float y0 = 0, float th0 = 0) {
    t_depart_ = temps + delai; t_essai0_ = temps;
    pid_g.reset(); pid_d.reset(); ekf.reset(x0, y0, th0);
    premier_ = true;
    pile.vider();
    if (strategie == TypeStrategie::ESSAI_PID) etat = Etat::ESSAI;
    else if (strategie == TypeStrategie::MANUEL) etat = Etat::MANUEL;
    else etat = Etat::ATTENTE;
  }
  void arreter() { etat = Etat::ARRET; }

  // Consigne manuelle (IHM / MQTT) : en rad/s si directe=false, en rapport cyclique sinon.
  void consigne_manuelle(float g, float d, bool directe) { man_g_ = g; man_d_ = d; man_directe_ = directe; }

  void regler_pid(float kp, float ki, float kd) {
    p.pid_kp = kp; p.pid_ki = ki; p.pid_kd = kd;
    pid_g.reglage(kp, ki, kd, p.pid_limite_integrale); pid_d.reglage(kp, ki, kd, p.pid_limite_integrale);
  }

  Commande pas(const Capteurs& c, float dt) {
    // 1) vitesses de roues depuis les encodeurs (filtre passe-bas léger)
    if (premier_) { ang_g_ = c.angle_roue_g; ang_d_ = c.angle_roue_d; premier_ = false; }
    float wg = (c.angle_roue_g - ang_g_) / dt, wd = (c.angle_roue_d - ang_d_) / dt;
    ang_g_ = c.angle_roue_g; ang_d_ = c.angle_roue_d;
    w_g = 0.6f * w_g + 0.4f * wg; w_d = 0.6f * w_d + 0.4f * wd;

    // 2) EKF
    float v_enc = p.roue_rayon * (w_g + w_d) * 0.5f;
    float w_enc = p.roue_rayon * (w_d - w_g) / p.roue_entraxe;
    ekf.prediction(dt);
    ekf.correction(v_enc, w_enc, c.gyro_z);

    // 3) décision
    consigne_directe = false;
    decider(c);

    // 4) asservissement
    if (etat == Etat::ARRET || etat == Etat::ATTENTE) { pid_g.reset(); pid_d.reset(); cmd.rapport_g = cmd.rapport_d = 0; }
    else if (consigne_directe) { cmd.rapport_g = borner(cible_g, -1, 1); cmd.rapport_d = borner(cible_d, -1, 1); }
    else { cmd.rapport_g = pid_g.calcul(cible_g, w_g, dt); cmd.rapport_d = pid_d.calcul(cible_d, w_d, dt); }
    return cmd;
  }

 private:
  bool premier_ = true;
  float ang_g_ = 0, ang_d_ = 0, t_depart_ = 0, t_essai0_ = 0, t_etat_ = 0;
  int dernier_cote_ = 1;              // +1 : adversaire vu à gauche en dernier, -1 : à droite
  float man_g_ = 0, man_d_ = 0; bool man_directe_ = false;

  void changer(Etat e, float t) { if (etat != e) { etat = e; t_etat_ = t; } }
  void vitesses(float fg, float fd) { float m = p.omega_max(); cible_g = fg * m; cible_d = fd * m; }

  void decider(const Capteurs& c) {
    const float t = c.temps;
    if (etat == Etat::ARRET) { vitesses(0, 0); return; }
    if (etat == Etat::MANUEL) { consigne_directe = man_directe_; cible_g = man_g_; cible_d = man_d_; return; }
    if (etat == Etat::ESSAI) { profil_essai(t - t_essai0_); return; }
    if (etat == Etat::ATTENTE) { vitesses(0, 0); if (t >= t_depart_) changer(Etat::RECHERCHE, t); else return; }

    if (strategie == TypeStrategie::IA && politique.disponible()) {
      float base[TAILLE_OBS_BASE], obs[TAILLE_OBS], out[2];
      construire_observation(c, w_g, w_d, p.omega_max(), p.seuil_ligne, ekf.s[0], ekf.s[1], ekf.s[2], base);
      pile.ajouter(base);
      pile.assembler(obs);
      politique.evaluer(obs, out);
      etat = Etat::IA; consigne_directe = true; cible_g = out[0]; cible_d = out[1];
      return;
    }

    const float S = p.seuil_detection;
    const bool av_g = c.tof_m[0] < S, av_d = c.tof_m[1] < S;
    const bool g = c.tof_m[2] < S, d = c.tof_m[3] < S, ar = (c.tof_m[4] < S) || (c.tof_m[5] < S);
    const bool bord_av_g = c.ligne[0] > p.seuil_ligne, bord_av_d = c.ligne[1] > p.seuil_ligne, bord_ar = c.ligne[2] > p.seuil_ligne;
    const bool poussee = c.tof_m[0] < 0.08f && c.tof_m[1] < 0.08f;   // collé à l'adversaire : on continue de pousser

    // --- manœuvres de bord en cours
    if (etat == Etat::BORD_RECUL) {
      vitesses(-0.8f, -0.8f);
      if (t - t_etat_ > p.duree_recul_bord) changer(Etat::BORD_DEMI_TOUR, t);
      return;
    }
    if (etat == Etat::BORD_DEMI_TOUR) {
      vitesses(0.7f * dernier_cote_bord_, -0.7f * dernier_cote_bord_);
      if (t - t_etat_ > p.duree_demi_tour_bord) changer(Etat::RECHERCHE, t);
      return;
    }
    if (etat == Etat::BORD_AVANCE) {
      vitesses(0.8f, 0.8f);
      if (t - t_etat_ > 0.2f) changer(Etat::RECHERCHE, t);
      return;
    }

    // --- détection de la bordure blanche (priorité, sauf poussée frontale)
    if ((bord_av_g || bord_av_d) && !poussee) {
      dernier_cote_bord_ = bord_av_g ? 1 : -1;   // bord à gauche -> on tourne vers la droite
      changer(Etat::BORD_RECUL, t); vitesses(-0.8f, -0.8f); return;
    }
    if (bord_ar) { changer(Etat::BORD_AVANCE, t); vitesses(0.8f, 0.8f); return; }

    // --- défenseur : reste près de sa position, fait toujours face, charge seulement de face
    if (strategie == TypeStrategie::DEFENSEUR) {
      if (av_g && av_d) {
        changer(Etat::ATTAQUE, t);
        float ecart = borner((c.tof_m[1] - c.tof_m[0]) * 4.0f, -0.3f, 0.3f);
        vitesses(1.0f - ecart, 1.0f + ecart); return;
      }
      changer(Etat::ALIGNEMENT, t);
      if (av_g || av_d) { dernier_cote_ = av_g ? 1 : -1; if (av_g) vitesses(0.1f, 0.9f); else vitesses(0.9f, 0.1f); return; }
      if (g || d) { dernier_cote_ = g ? 1 : -1; vitesses(-0.95f * dernier_cote_, 0.95f * dernier_cote_); return; }
      if (ar) { dernier_cote_ = (c.tof_m[4] < c.tof_m[5]) ? 1 : -1; vitesses(-1.0f * dernier_cote_, 1.0f * dernier_cote_); return; }
      changer(Etat::RECHERCHE, t);
      vitesses(-0.3f * dernier_cote_, 0.3f * dernier_cote_); return;   // scrute sur place
    }

    // --- adversaire
    if (av_g && av_d) {
      changer(Etat::ATTAQUE, t);
      float ecart = borner((c.tof_m[1] - c.tof_m[0]) * 4.0f, -0.3f, 0.3f);   // plus proche à gauche -> virer à gauche
      float v = (strategie == TypeStrategie::PRUDENTE) ? 0.6f : p.vitesse_attaque;
      vitesses(v - ecart, v + ecart);
      return;
    }
    if (av_g || av_d) { changer(Etat::ALIGNEMENT, t); dernier_cote_ = av_g ? 1 : -1; vitesses(av_g ? 0.25f : 0.7f, av_g ? 0.7f : 0.25f); return; }
    if (g || d) { changer(Etat::ALIGNEMENT, t); dernier_cote_ = g ? 1 : -1; vitesses(-0.6f * dernier_cote_, 0.6f * dernier_cote_); return; }
    if (ar) { changer(Etat::ALIGNEMENT, t); dernier_cote_ = (c.tof_m[4] < c.tof_m[5]) ? 1 : -1; vitesses(-0.8f * dernier_cote_, 0.8f * dernier_cote_); return; }

    // --- recherche
    changer(Etat::RECHERCHE, t);
    if (strategie == TypeStrategie::PRUDENTE) {
      float osc = 0.15f * std::sin(1.3f * t);                // balade en arcs
      vitesses(0.35f + osc, 0.35f - osc);
    } else {
      float vr = p.vitesse_recherche;
      vitesses(-vr * dernier_cote_, vr * dernier_cote_);     // rotation sur place vers le dernier côté vu
    }
  }
  int dernier_cote_bord_ = 1;

  // Profil d'essai pour le réglage du PID et de l'EKF (boucle de 12 s)
  void profil_essai(float te) {
    float u = std::fmod(te, 12.0f);
    if (u < 1) vitesses(0, 0);
    else if (u < 3) vitesses(0.6f, 0.6f);
    else if (u < 4) vitesses(0, 0);
    else if (u < 6) vitesses(-0.6f, -0.6f);
    else if (u < 8) vitesses(0.5f, -0.5f);
    else if (u < 10) vitesses(0.8f, 0.4f);
    else vitesses(0, 0);
  }
};

}  // namespace minisumo
