#!/usr/bin/env python3
"""Surveille le flux TCP de l'ESP32 et alerte sur macOS (notification + son)."""
import json
import socket
import subprocess
import time

# --- A ADAPTER ---------------------------------------------------------
HOST = "192.168.129.32"   # adresse IP de l'ESP32
PORT = 8891             # port TCP de l'ESP32

# --- Seuils ------------------------------------------------------------
CELL_MAX_MV = 4220       # un groupe depasse cette tension
CELL_MIN_MV = 3000       # un groupe est trop bas
SPREAD_MAX_MV = 100      # ecart max entre le plus haut et le plus bas
TEMP_MAX_C = 45.0
TEMP_MIN_C = 0.0
TIMEOUT_S = 10           # aucune donnee recue pendant ce delai
COOLDOWN_S = 30          # delai minimum entre deux alertes identiques
# -----------------------------------------------------------------------

CHAMPS = ["temperature_c", "voltage_mv", "charge_percent",
          "cell1_mv", "cell2_mv", "cell3_mv", "cell4_mv"]
CELLULES = ["cell1_mv", "cell2_mv", "cell3_mv", "cell4_mv"]

derniere_alerte = {}


def alerter(cle, message):
    """Notification macOS + son, avec delai pour eviter de spammer."""
    maintenant = time.time()
    if maintenant - derniere_alerte.get(cle, 0) < COOLDOWN_S:
        return
    derniere_alerte[cle] = maintenant
    print(f"ALERTE : {message}")
    texte = message.replace("\\", "").replace('"', "'")
    script = (f'display notification "{texte}" '
              f'with title "Batterie Neato" sound name "Sosumi"')
    subprocess.run(["osascript", "-e", script], check=False)


def verifier(d):
    # 1. Valeurs absentes ou nulles : mauvais branchement
    invalides = [c for c in CHAMPS if d.get(c) is None]
    if invalides:
        alerter("null", "Valeurs absentes : verifier le branchement "
                        "(fils de donnees, masse, resistances de tirage)")
        return
    zeros = [c for c in CHAMPS if d[c] == 0 and c != "charge_percent"]
    if zeros:
        alerter("zero", "Valeurs a zero : " + ", ".join(zeros)
                        + " (branchement douteux)")
        return

    # 2. Tension de chaque groupe
    cellules = [d[c] for c in CELLULES]
    if max(cellules) > CELL_MAX_MV:
        alerter("cell_max", f"Groupe trop haut : {max(cellules)} mV "
                            f"(max {CELL_MAX_MV}). ARRETER LA CHARGE")
    if min(cellules) < CELL_MIN_MV:
        alerter("cell_min", f"Groupe trop bas : {min(cellules)} mV")

    # 3. Desequilibre
    ecart = max(cellules) - min(cellules)
    if ecart > SPREAD_MAX_MV:
        alerter("spread", f"Ecart entre groupes : {ecart} mV "
                          f"(max {SPREAD_MAX_MV})")

    # 4. Temperature
    t = d["temperature_c"]
    if t >= TEMP_MAX_C:
        alerter("temp_max", f"Temperature elevee : {t} C. ARRETER LA CHARGE")
    elif t <= TEMP_MIN_C:
        alerter("temp_min", f"Temperature trop basse : {t} C")


def lire_flux(sock):
    """Genere les objets JSON recus, avec ou sans retour a la ligne."""
    decodeur = json.JSONDecoder()
    tampon = ""
    while True:
        donnees = sock.recv(4096)
        if not donnees:
            raise ConnectionError("connexion fermee par l'ESP32")
        tampon += donnees.decode("utf-8", errors="ignore")
        while True:
            tampon = tampon.lstrip()
            if not tampon:
                break
            try:
                obj, fin = decodeur.raw_decode(tampon)
            except json.JSONDecodeError:
                break  # message incomplet, on attend la suite
            tampon = tampon[fin:]
            yield obj


def main():
    while True:
        try:
            print(f"Connexion a {HOST}:{PORT}...")
            with socket.create_connection((HOST, PORT), timeout=5) as s:
                s.settimeout(TIMEOUT_S)
                print("Connecte. Surveillance en cours (Ctrl+C pour quitter).")
                for donnees in lire_flux(s):
                    c = [donnees.get(k) for k in CELLULES]
                    print(f"{donnees.get('charge_percent')} % | "
                          f"{donnees.get('temperature_c')} C | "
                          f"{donnees.get('voltage_mv')} mV | {c}")
                    verifier(donnees)
        except socket.timeout:
            alerter("timeout", f"Aucune donnee depuis {TIMEOUT_S} s")
        except (ConnectionError, OSError) as e:
            alerter("connexion", f"Connexion perdue : {e}")
        except KeyboardInterrupt:
            print("Arret.")
            break
        time.sleep(3)


if __name__ == "__main__":
    main()