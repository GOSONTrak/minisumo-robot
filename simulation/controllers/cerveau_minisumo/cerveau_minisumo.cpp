// Contrôleur Webots du mini-sumo : couche d'adaptation entre les capteurs simulés et minisumo_core.
// Toute la logique (stratégie, PID, EKF, IA) est dans ../../minisumo_core, le même code que sur l'ESP32.
// Arguments : --strategie=attaque|prudente|ia|essai_pid|manuel   --journal   --cle=valeur (surcharge de parametres.txt)

#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Gyro.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/GPS.hpp>
#include <webots/Receiver.hpp>
#include <webots/Emitter.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "minisumo_core.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace webots;
using namespace minisumo;

// Modèle du motoréducteur CC : couple = couple_blocage * u - (couple_blocage / vitesse_vide) * omega.
// La partie « - b * omega » est simulée par l'amortissement de l'articulation (dampingConstant du PROTO),
// résolu implicitement par le moteur physique : c'est stable même avec des roues très légères.
// Ici on n'applique donc que le couple moteur proportionnel à la tension.
static double couple_moteur(const Parametres& p, double rapport) {
  const double u = rapport * p.batterie_tension / p.moteur_tension_nominale;
  return p.moteur_couple_blocage * u;
}

int main(int argc, char** argv) {
  Robot robot;
  const std::string nom = robot.getName();

  // --- paramètres : fichier partagé puis surcharges en ligne de commande
  Parametres p;
  { std::ifstream f("../../config/parametres.txt"); std::stringstream ss; ss << f.rdbuf(); p.lire_texte(ss.str().c_str()); }
  std::string strat = "attaque";
  bool journal = false;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a.rfind("--strategie=", 0) == 0) strat = a.substr(12);
    else if (a == "--journal") journal = true;
    else if (a.rfind("--", 0) == 0 && a.find('=') != std::string::npos) {
      std::string cle = a.substr(2, a.find('=') - 2);
      p.appliquer(cle.c_str(), std::stof(a.substr(a.find('=') + 1)));
    }
  }

  const int pas_base = (int)robot.getBasicTimeStep();
  int pas_ms = (int)std::lround(p.periode_commande * 1000.0);
  pas_ms = std::max(pas_base, (pas_ms / pas_base) * pas_base);
  const float dt = pas_ms / 1000.0f;

  // --- périphériques
  Motor* m_g = robot.getMotor("moteur_gauche");
  Motor* m_d = robot.getMotor("moteur_droit");
  PositionSensor* e_g = robot.getPositionSensor("encodeur_gauche");
  PositionSensor* e_d = robot.getPositionSensor("encodeur_droit");
  e_g->enable(pas_ms); e_d->enable(pas_ms);
  const double resolution = 2.0 * M_PI / p.encodeur_impulsions_par_tour_roue;
  m_g->setPosition(INFINITY); m_d->setPosition(INFINITY);
  m_g->setVelocity(0); m_d->setVelocity(0);

  const char* noms_tof[NB_TOF] = {"tof_avant_gauche", "tof_avant_droit", "tof_gauche", "tof_droit", "tof_arriere_gauche", "tof_arriere_droit"};
  const char* noms_ligne[NB_LIGNE] = {"ligne_avant_gauche", "ligne_avant_droit", "ligne_arriere"};
  DistanceSensor* tof[NB_TOF]; DistanceSensor* ligne[NB_LIGNE];
  for (int i = 0; i < NB_TOF; i++) { tof[i] = robot.getDistanceSensor(noms_tof[i]); tof[i]->enable(20); }   // ToF à 50 Hz
  for (int i = 0; i < NB_LIGNE; i++) { ligne[i] = robot.getDistanceSensor(noms_ligne[i]); ligne[i]->enable(pas_ms); }
  Gyro* gyro = robot.getGyro("gyro"); gyro->enable(pas_ms);
  InertialUnit* v_ori = robot.getInertialUnit("verite_orientation"); v_ori->enable(pas_ms);
  GPS* v_pos = robot.getGPS("verite_position"); v_pos->enable(pas_ms);
  Receiver* rx = robot.getReceiver("recepteur"); rx->enable(pas_ms);
  Emitter* tx = robot.getEmitter("emetteur");

  Cerveau cerveau;
  cerveau.init(p, strategie_depuis_texte(strat.c_str()));
  if (cerveau.strategie == TypeStrategie::IA && !cerveau.politique.disponible())
    std::printf("[%s] aucune IA entraînée (politique_poids.hpp vide) : stratégie d'attaque utilisée.\n", nom.c_str());

  std::FILE* csv = nullptr;
  if (journal) {
    std::string chemin = "../../journaux/" + nom + "_" + strat + ".csv";
    csv = std::fopen(chemin.c_str(), "w");
    if (csv) std::fprintf(csv, "t,etat,cible_g,w_g,cible_d,w_d,rapport_g,rapport_d,ekf_x,ekf_y,ekf_th,ekf_v,ekf_w,vrai_x,vrai_y,vrai_th,gyro_z,patinage,"
                               "tof0,tof1,tof2,tof3,tof4,tof5,ligne0,ligne1,ligne2\n");
  }

  bool demarre_auto = (cerveau.strategie == TypeStrategie::ESSAI_PID || cerveau.strategie == TypeStrategie::MANUEL);
  int compteur = 0;
  Commande cmd;

  while (robot.step(pas_ms) != -1) {
    const float t = (float)robot.getTime();
    const double* pos = v_pos->getValues();
    const double* rpy = v_ori->getRollPitchYaw();

    if (demarre_auto) { cerveau.demarrer(t, 0.0f, pos[0], pos[1], rpy[2]); demarre_auto = false; }

    // --- messages : arbitre, passerelle MQTT, entraînement IA
    while (rx->getQueueLength() > 0) {
      std::string m((const char*)rx->getData(), rx->getDataSize());
      rx->nextPacket();
      std::istringstream is(m); std::string type; is >> type;
      if (type == "START") { float delai = 5.0f; is >> delai; cerveau.demarrer(t, delai, pos[0], pos[1], rpy[2]); }
      else if (type == "STOP") cerveau.arreter();
      else if (type == "CMD") {
        std::string cible; is >> cible;
        if (cible != nom && cible != "*") continue;
        std::string kv; float g = 0, d = 0; bool directe = false, manuel = false;
        float kp = cerveau.p.pid_kp, ki = cerveau.p.pid_ki, kd = cerveau.p.pid_kd; bool pid = false;
        while (is >> kv) {
          size_t e = kv.find('='); if (e == std::string::npos) continue;
          std::string k = kv.substr(0, e), v = kv.substr(e + 1);
          if (k == "strategie") {
            TypeStrategie ns = strategie_depuis_texte(v.c_str());
            if (ns != cerveau.strategie) { cerveau.init(cerveau.p, ns); cerveau.demarrer(t, 0.0f, pos[0], pos[1], rpy[2]); strat = v; }
          }
          else if (k == "g") { g = std::stof(v); manuel = true; }
          else if (k == "d") { d = std::stof(v); manuel = true; }
          else if (k == "directe") directe = (v == "1");
          else if (k == "kp") { kp = std::stof(v); pid = true; }
          else if (k == "ki") { ki = std::stof(v); pid = true; }
          else if (k == "kd") { kd = std::stof(v); pid = true; }
        }
        if (manuel) cerveau.consigne_manuelle(g, d, directe);
        if (pid) cerveau.regler_pid(kp, ki, kd);
      }
    }

    // --- capteurs -> structure portable (encodeurs quantifiés comme les vrais)
    Capteurs c;
    for (int i = 0; i < NB_TOF; i++) c.tof_m[i] = (float)(tof[i]->getValue() / 1000.0);
    for (int i = 0; i < NB_LIGNE; i++) c.ligne[i] = (float)ligne[i]->getValue();
    const double ag = e_g->getValue(), ad = e_d->getValue();
    c.angle_roue_g = (float)(std::floor(ag / resolution) * resolution);
    c.angle_roue_d = (float)(std::floor(ad / resolution) * resolution);
    c.gyro_z = (float)gyro->getValues()[2];
    c.temps = t;

    cmd = cerveau.pas(c, dt);

    // --- moteurs
    m_g->setTorque(couple_moteur(cerveau.p, cmd.rapport_g));
    m_d->setTorque(couple_moteur(cerveau.p, cmd.rapport_d));

    // --- télémétrie (25 Hz) vers la passerelle MQTT
    if (++compteur % 5 == 0) {
      char buf[600];
      std::snprintf(buf, sizeof buf,
        "TLM %s {\"t\":%.3f,\"etat\":\"%s\",\"strategie\":\"%s\",\"w_g\":%.2f,\"w_d\":%.2f,\"cible_g\":%.2f,\"cible_d\":%.2f,"
        "\"rapport_g\":%.3f,\"rapport_d\":%.3f,\"x\":%.4f,\"y\":%.4f,\"theta\":%.4f,\"v\":%.3f,\"omega\":%.3f,\"patinage\":%d,"
        "\"tof\":[%.3f,%.3f,%.3f,%.3f,%.3f,%.3f],\"ligne\":[%.0f,%.0f,%.0f],\"vrai\":[%.4f,%.4f,%.4f]}",
        nom.c_str(), t, nom_etat(cerveau.etat), strat.c_str(), cerveau.w_g, cerveau.w_d, cerveau.cible_g, cerveau.cible_d,
        cmd.rapport_g, cmd.rapport_d, cerveau.ekf.s[0], cerveau.ekf.s[1], cerveau.ekf.s[2], cerveau.ekf.s[3], cerveau.ekf.s[4],
        cerveau.ekf.patinage ? 1 : 0, c.tof_m[0], c.tof_m[1], c.tof_m[2], c.tof_m[3], c.tof_m[4], c.tof_m[5],
        c.ligne[0], c.ligne[1], c.ligne[2], pos[0], pos[1], rpy[2]);
      tx->send(buf, (int)std::strlen(buf) + 1);
    }

    if (csv) {
      std::fprintf(csv, "%.3f,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%.0f,%.0f\n",
        t, nom_etat(cerveau.etat), cerveau.cible_g, cerveau.w_g, cerveau.cible_d, cerveau.w_d, cmd.rapport_g, cmd.rapport_d,
        cerveau.ekf.s[0], cerveau.ekf.s[1], cerveau.ekf.s[2], cerveau.ekf.s[3], cerveau.ekf.s[4], pos[0], pos[1], rpy[2],
        c.gyro_z, cerveau.ekf.patinage ? 1 : 0, c.tof_m[0], c.tof_m[1], c.tof_m[2], c.tof_m[3], c.tof_m[4], c.tof_m[5],
        c.ligne[0], c.ligne[1], c.ligne[2]);
    }
  }
  if (csv) std::fclose(csv);
  return 0;
}
