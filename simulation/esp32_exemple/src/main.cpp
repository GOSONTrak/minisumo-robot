// Firmware d'exemple : l'ESP32 exécute minisumo_core sur les capteurs simulés par Webots (contrôleur pont_esp32).
// Réseau : renseigner le Wi-Fi et l'adresse IP du PC qui fait tourner Mosquitto.
// Pour le vrai robot : remplacer recevoir_capteurs() par la lecture des ToF/IMU/encodeurs,
// et envoyer_commande() par l'écriture des PWM du DRV8833. Le reste ne change pas.
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "minisumo_core.hpp"

static const char* WIFI_SSID = "TON_WIFI";
static const char* WIFI_MDP = "TON_MOT_DE_PASSE";
static const char* MQTT_HOTE = "192.168.1.10";   // IP du PC (Mosquitto)
static const char* PREFIXE = "minisumo";

WiFiClient wifi;
PubSubClient mqtt(wifi);
minisumo::Cerveau cerveau;
minisumo::Capteurs capteurs;
volatile bool nouvelles_mesures = false;
float t_prec = -1;

void sur_message(char* sujet, byte* charge, unsigned int n) {
  String s(sujet);
  if (s.endsWith("/arbitre")) {
    String m; for (unsigned i = 0; i < n; i++) m += (char)charge[i];
    if (m.startsWith("START")) cerveau.demarrer(capteurs.temps, m.substring(6).toFloat());
    else if (m.startsWith("STOP")) cerveau.arreter();
    return;
  }
  JsonDocument d;
  if (deserializeJson(d, charge, n)) return;
  for (int i = 0; i < minisumo::NB_TOF; i++) capteurs.tof_m[i] = d["tof"][i];
  for (int i = 0; i < minisumo::NB_LIGNE; i++) capteurs.ligne[i] = d["ligne"][i];
  capteurs.angle_roue_g = d["ang_g"]; capteurs.angle_roue_d = d["ang_d"];
  capteurs.gyro_z = d["gyro_z"]; capteurs.temps = d["t"];
  nouvelles_mesures = true;
}

void setup() {
  Serial.begin(115200);
  minisumo::Parametres p;           // valeurs par défaut = config/parametres.txt
  cerveau.init(p, minisumo::TypeStrategie::ATTAQUE);
  WiFi.begin(WIFI_SSID, WIFI_MDP);
  while (WiFi.status() != WL_CONNECTED) { delay(200); Serial.print('.'); }
  mqtt.setServer(MQTT_HOTE, 1883);
  mqtt.setBufferSize(512);
  mqtt.setCallback(sur_message);
}

void loop() {
  if (!mqtt.connected()) {
    if (mqtt.connect("esp32_minisumo")) {
      mqtt.subscribe((String(PREFIXE) + "/esp32/capteurs").c_str());
      mqtt.subscribe((String(PREFIXE) + "/esp32/arbitre").c_str());
      Serial.println("\nMQTT connecté");
    } else { delay(500); return; }
  }
  mqtt.loop();
  if (!nouvelles_mesures) return;
  nouvelles_mesures = false;
  float dt = (t_prec < 0) ? cerveau.p.periode_commande : capteurs.temps - t_prec;
  t_prec = capteurs.temps;
  if (dt <= 0) return;
  minisumo::Commande c = cerveau.pas(capteurs, dt);
  char buf[64];
  snprintf(buf, sizeof buf, "{\"g\":%.3f,\"d\":%.3f}", c.rapport_g, c.rapport_d);
  mqtt.publish((String(PREFIXE) + "/esp32/commande").c_str(), buf);
}
