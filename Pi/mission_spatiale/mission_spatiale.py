import asyncio
import json
import threading
from datetime import datetime

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError
from flask import Flask, render_template, request, redirect, url_for, jsonify

app = Flask(__name__)

# ---------- UUID du BLE (les mêmes que dans le code de l'ESP32) ----------
UUID_SERVICE = "dc4b8f4f-3f57-48aa-bfdf-b68a5a085ed0"
UUID_CONFIG = "4a9c3a46-6da0-4610-b380-ca8d2e8678df"
UUID_COMMANDE = "c20ccd49-788d-434d-b9ec-133cdccb7d13"
UUID_MISSION = "e2b86479-a001-473d-9bca-69a74ab20d9d"

NOMS_ETATS = ["PRETE", "EN_COURS", "SUCCES", "ECHEC", "ABANDON"]

# Le fichier où on garde l'historique des missions
FICHIER_HISTORIQUE = "historique.json"

# Paramètres de la mission (valeurs par défaut de l'énoncé)
config = {
    "g": 3.7,
    "v_max_haut": 10,
    "v_max_bas": 15,
    "v_max_lat": 10,
    "carburant": 100,
    "hauteur": 100,
    "seuil": 3,
    "ralentissement": 1,
}

# État de la connexion Bluetooth (mis à jour par le thread BLE)
ble = {"connecte": False}

# Dernière mission reçue de l'ESP32 (mise à jour par le thread BLE)
mission = {
    "etat": "PRETE",
    "x": 50.0,
    "y": 0.0,
    "vx": 0.0,
    "vy": 0.0,
    "carburant": 0.0,
    "cible": 50.0,
    "angle": 0.0,
    "score": 0.0,
}

# Les points de la trajectoire (x = position, y = altitude)
trajectoire = []

# Les noms des paramètres, pour les afficher sur la page
noms_parametres = {
    "g": "Gravité (m/s²)",
    "v_max_haut": "Vitesse max. d'ascension (m/s)",
    "v_max_bas": "Vitesse max. de descente (m/s)",
    "v_max_lat": "Vitesse max. latérale (m/s)",
    "carburant": "Carburant",
    "hauteur": "Hauteur de départ (m)",
    "seuil": "Vitesse seuil à l'atterrissage (m/s)",
    "ralentissement": "Ralentissement horizontal (m/s²)",
}

# Les paramètres de la mission en cours (ou de la dernière mission)
parametres_mission = dict(config)


# =====================================================================
#  HISTORIQUE DES MISSIONS (fichier JSON)
# =====================================================================

def charger_historique():
    try:
        with open(FICHIER_HISTORIQUE) as f:
            return json.load(f)
    except FileNotFoundError:
        return []        # première fois : pas encore de fichier


def sauvegarder_historique():
    with open(FICHIER_HISTORIQUE, "w") as f:
        json.dump(historique, f, indent=2)


# la liste des missions terminées (la plus ancienne en premier)
historique = charger_historique()


# Commande que Flask demande au thread BLE d'envoyer à l'ESP32
# (None, "demarrer" ou "abandonner")
commande = {"a_envoyer": None}


# =====================================================================
#  BLE : ce code tourne dans un thread, en parallèle de Flask
# =====================================================================

# 2 octets (petit-boutiste : octet faible d'abord) -> nombre / 10
def lire_int16(data, position):
    valeur = data[position] | (data[position + 1] << 8)
    if valeur >= 32768:          # nombre négatif
        valeur -= 65536
    return valeur / 10


# nombre -> 2 octets (valeur x 10, octet faible d'abord)
def ecrire_int16(nombre):
    valeur = round(nombre * 10)
    if valeur < 0:
        valeur += 65536
    return [valeur & 0xFF, valeur >> 8]


# le dictionnaire config -> 16 octets pour la caractéristique CONFIG
def fabriquer_config():
    octets = []
    for nom in ["g", "v_max_haut", "v_max_bas", "v_max_lat",
                "carburant", "hauteur", "seuil", "ralentissement"]:
        octets += ecrire_int16(config[nom])
    return bytes(octets)


# Appelée à chaque notification de l'ESP32 (toutes les 200 ms)
def on_mission(characteristic, data):
    nouvel_etat = NOMS_ETATS[data[0]]
    etat_avant = mission["etat"]

    # une nouvelle mission commence : on efface l'ancienne trajectoire
    # et on garde les paramètres utilisés
    if nouvel_etat == "EN_COURS" and mission["etat"] != "EN_COURS":
        trajectoire.clear()
        parametres_mission.update(config)

    mission["etat"] = nouvel_etat
    mission["x"] = lire_int16(data, 1)
    mission["y"] = lire_int16(data, 3)
    mission["vx"] = lire_int16(data, 5)
    mission["vy"] = lire_int16(data, 7)
    mission["carburant"] = lire_int16(data, 9)
    mission["cible"] = lire_int16(data, 11)
    mission["angle"] = lire_int16(data, 13)
    mission["score"] = lire_int16(data, 15)

    # pendant la mission, on garde chaque position pour dessiner le trajet
    if nouvel_etat == "EN_COURS":
        trajectoire.append({"x": mission["x"], "y": mission["y"]})

    # la mission vient de se terminer : on l'ajoute à l'historique
    if etat_avant == "EN_COURS" and nouvel_etat != "EN_COURS":
        historique.append({
            "numero": len(historique) + 1,
            "date": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "resultat": nouvel_etat,
            "score": mission["score"],
            "cible": mission["cible"],
            "parametres": dict(parametres_mission),
        })
        sauvegarder_historique()


async def boucle_ble():
    while True:
        print("BLE : recherche de l'ESP32...")
        appareil = await BleakScanner.find_device_by_filter(
            lambda device, advertisement: (
                UUID_SERVICE in advertisement.service_uuids
            ),
            timeout=15.0,
        )

        if appareil is not None:
            try:
                async with BleakClient(appareil, timeout=30.0) as client:
                    await client.start_notify(UUID_MISSION, on_mission)
                    ble["connecte"] = True
                    print("BLE : connecté")

                    while client.is_connected:
                        # Flask a demandé une commande ? On l'envoie à l'ESP32.
                        if commande["a_envoyer"] == "demarrer":
                            commande["a_envoyer"] = None
                            await client.write_gatt_char(UUID_CONFIG, fabriquer_config(), response=True)
                            await client.write_gatt_char(UUID_COMMANDE, bytes([1]), response=True)
                            print("BLE : mission démarrée")
                        elif commande["a_envoyer"] == "abandonner":
                            commande["a_envoyer"] = None
                            await client.write_gatt_char(UUID_COMMANDE, bytes([2]), response=True)
                            print("BLE : mission abandonnée")

                        await asyncio.sleep(0.2)
            except (BleakError, OSError, asyncio.TimeoutError) as erreur:
                print("BLE : erreur", type(erreur).__name__, erreur)

        # connexion perdue ou ESP32 introuvable : on réessaie
        ble["connecte"] = False
        commande["a_envoyer"] = None
        await asyncio.sleep(2)


def lancer_ble():
    asyncio.run(boucle_ble())


# daemon=True : le thread s'arrête quand on arrête Flask
thread_ble = threading.Thread(target=lancer_ble, daemon=True)
thread_ble.start()


# =====================================================================
#  PAGES FLASK
# =====================================================================

@app.route("/")
def bienvenue():
    return render_template("bienvenue.html", config=config, ble=ble)


@app.route("/configuration", methods=["GET", "POST"])
def configuration():
    if request.method == "POST":  # quand on envoie le formulaire
        # request.form contient les données envoyées par le formulaire
        for nom in config:
            config[nom] = float(request.form[nom])
        return redirect(url_for("bienvenue"))
    else:  # quand on ouvre la page
        return render_template("configuration.html", config=config, ble=ble)


@app.route("/mission")
def vue_mission():
    ecart = mission["x"] - mission["cible"]  # négatif = à gauche de la cible
    return render_template(
        "mission.html",
        mission=mission,
        trajectoire=trajectoire,
        config=config,
        ecart=ecart,
        ble=ble,
        parametres=parametres_mission,
        noms=noms_parametres,
    )


@app.route("/historique")
def vue_historique():
    # on affiche la plus récente en premier
    missions = list(reversed(historique))
    return render_template("historique.html", missions=missions, ble=ble)


# Les données en JSON : la page les demande toutes les 0,2 seconde
@app.route("/donnees")
def donnees():
    return jsonify(
        mission=mission,
        trajectoire=trajectoire,
        seuil=config["seuil"],
        carburant_max=config["carburant"],
        ble=ble["connecte"],
    )


@app.route("/lancer", methods=["POST"])
def lancer():
    if ble["connecte"] and mission["etat"] != "EN_COURS":
        commande["a_envoyer"] = "demarrer"
    return redirect(url_for("vue_mission"))


@app.route("/abandonner", methods=["POST"])
def abandonner():
    if ble["connecte"] and mission["etat"] == "EN_COURS":
        commande["a_envoyer"] = "abandonner"
    return redirect(url_for("vue_mission"))