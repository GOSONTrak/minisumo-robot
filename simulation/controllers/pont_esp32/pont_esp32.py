"""ESP32 dans la boucle (HIL) : le robot simulé est piloté par ton vrai ESP32, via MQTT.

Webots -> ESP32 : <prefixe>/esp32/capteurs   JSON à chaque période de commande :
    {"t":..., "tof":[6 x m], "ligne":[3 x brut], "ang_g":rad, "ang_d":rad, "gyro_z":rad/s}
    <prefixe>/esp32/arbitre    "START 5" / "STOP" (relayé depuis l'arbitre)
ESP32 -> Webots : <prefixe>/esp32/commande   {"g": rapport -1..1, "d": rapport -1..1}

Sur l'ESP32, le firmware remplit minisumo::Capteurs avec ces valeurs au lieu des vrais capteurs,
appelle Cerveau::pas() et renvoie la Commande : c'est exactement le code qui tournera sur le robot.
Sécurité : sans commande reçue pendant 100 ms, les moteurs sont coupés.
"""
import json
import os
import sys
import threading

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "commun_py"))
from controller import Robot  # noqa: E402
from commun import NOMS_LIGNE, NOMS_TOF, couple_moteur, lire_parametres, message_texte  # noqa: E402

try:
    import paho.mqtt.client as mqtt
except ImportError:
    sys.exit("pont_esp32 : installer paho-mqtt (pip install paho-mqtt) et lancer un courtier MQTT (Mosquitto).")

p = lire_parametres()
prefixe = str(p.get("mqtt_prefixe", "minisumo"))
robot = Robot()
base = int(robot.getBasicTimeStep())
pas = max(base, int(round(p["periode_commande"] * 1000 / base)) * base)

m_g, m_d = robot.getDevice("moteur_gauche"), robot.getDevice("moteur_droit")
for m in (m_g, m_d):
    m.setPosition(float("inf"))
    m.setVelocity(0)
e_g, e_d = robot.getDevice("encodeur_gauche"), robot.getDevice("encodeur_droit")
e_g.enable(pas); e_d.enable(pas)
tof = [robot.getDevice(n) for n in NOMS_TOF]
lig = [robot.getDevice(n) for n in NOMS_LIGNE]
for d in tof:
    d.enable(20)
for d in lig:
    d.enable(pas)
gyro = robot.getDevice("gyro"); gyro.enable(pas)
rx = robot.getDevice("recepteur"); rx.enable(pas)

verrou = threading.Lock()
commande = {"g": 0.0, "d": 0.0, "t": -1.0}

try:
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="webots_pont_esp32")
except AttributeError:
    client = mqtt.Client(client_id="webots_pont_esp32")


def sur_message(_c, _u, msg):
    try:
        d = json.loads(msg.payload.decode("utf-8"))
        with verrou:
            commande["g"], commande["d"], commande["t"] = float(d["g"]), float(d["d"]), robot.getTime()
    except Exception as e:
        print("Commande ESP32 ignorée :", e)


client.on_message = sur_message
client.connect(str(p.get("mqtt_hote", "localhost")), int(p.get("mqtt_port", 1883)))
client.subscribe(f"{prefixe}/esp32/commande")
client.loop_start()
res = 2 * 3.141592653589793 / p["encodeur_impulsions_par_tour_roue"]
print(f"pont_esp32 prêt : publication sur {prefixe}/esp32/capteurs, attente des commandes sur {prefixe}/esp32/commande")

while robot.step(pas) != -1:
    t = robot.getTime()
    while rx.getQueueLength() > 0:
        m = message_texte(rx)
        rx.nextPacket()
        if m.startswith("START") or m.startswith("STOP"):
            client.publish(f"{prefixe}/esp32/arbitre", m)
    etat = {
        "t": round(t, 4),
        "tof": [round(d.getValue() / 1000.0, 4) for d in tof],
        "ligne": [round(d.getValue()) for d in lig],
        "ang_g": round((e_g.getValue() // res) * res, 5),
        "ang_d": round((e_d.getValue() // res) * res, 5),
        "gyro_z": round(gyro.getValues()[2], 4),
    }
    client.publish(f"{prefixe}/esp32/capteurs", json.dumps(etat))
    with verrou:
        g, d, tc = commande["g"], commande["d"], commande["t"]
    if tc < 0 or t - tc > 0.1:
        g = d = 0.0
    m_g.setTorque(couple_moteur(p, g))
    m_d.setTorque(couple_moteur(p, d))
