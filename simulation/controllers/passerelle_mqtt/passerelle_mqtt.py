"""Passerelle MQTT : relie la simulation à ton IHM C#/Avalonia (jumeau numérique).

Simulation -> MQTT : <prefixe>/<robot>/telemetrie   (JSON à 25 Hz : état, vitesses, EKF, ToF, lignes, vérité terrain)
MQTT -> simulation : <prefixe>/<robot>/commande     (JSON) exemples :
    {"strategie": "attaque"}                 changer de stratégie
    {"g": 10, "d": 10}                        consigne manuelle de vitesse de roue (rad/s), stratégie "manuel"
    {"g": 0.5, "d": -0.5, "directe": 1}       consigne manuelle en rapport cyclique
    {"kp": 0.08, "ki": 1.2, "kd": 0}          réglage du PID en direct
Le robot "*" vise tous les robots. Sans paho-mqtt ou sans courtier MQTT, la passerelle reste inactive.
"""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "commun_py"))
from controller import Robot  # noqa: E402
from commun import lire_parametres, message_texte  # noqa: E402

robot = Robot()
pas = int(robot.getBasicTimeStep()) * 2
rx = robot.getDevice("recepteur")
rx.enable(pas)
tx = robot.getDevice("emetteur")
p = lire_parametres()
prefixe = str(p.get("mqtt_prefixe", "minisumo"))

client = None
try:
    import paho.mqtt.client as mqtt

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="webots_passerelle")
    except AttributeError:  # paho-mqtt 1.x
        client = mqtt.Client(client_id="webots_passerelle")
    a_envoyer = []

    def sur_message(_c, _u, msg):
        try:
            nom = msg.topic.split("/")[-2]
            d = json.loads(msg.payload.decode("utf-8"))
            kv = " ".join(f"{k}={int(v) if isinstance(v, bool) else v}" for k, v in d.items() if v is not None)
            a_envoyer.append(f"CMD {nom} {kv}")
        except Exception as e:  # message mal formé : on l'ignore
            print("Commande MQTT ignorée :", e)

    client.on_message = sur_message
    client.connect(str(p.get("mqtt_hote", "localhost")), int(p.get("mqtt_port", 1883)))
    client.subscribe(f"{prefixe}/+/commande")
    client.loop_start()
    print(f"Passerelle MQTT connectée ({p.get('mqtt_hote')}:{int(p.get('mqtt_port', 1883))}), préfixe '{prefixe}'.")
except ImportError:
    print("Passerelle MQTT inactive : installer paho-mqtt (pip install paho-mqtt).")
except OSError as e:
    print(f"Passerelle MQTT inactive : courtier injoignable ({e}). Lancer Mosquitto puis relancer la simulation.")
    client = None

while robot.step(pas) != -1:
    while rx.getQueueLength() > 0:
        m = message_texte(rx)
        rx.nextPacket()
        if client and m.startswith("TLM "):
            _, nom, charge = m.split(" ", 2)
            client.publish(f"{prefixe}/{nom}/telemetrie", charge)
        elif client and (m.startswith("START") or m.startswith("STOP")):
            client.publish(f"{prefixe}/arbitre", m)
    if client:
        while a_envoyer:
            # une consigne g/d sans stratégie explicite passe le robot en mode manuel
            cmd = a_envoyer.pop(0)
            if (" g=" in cmd or " d=" in cmd) and "strategie=" not in cmd:
                cmd += " strategie=manuel"
            tx.send((cmd + "\x00").encode("utf-8"))
