# ESP32 — Pont WiFi/UART pour RPLidar C1

Ce firmware transforme l'ESP32-S3 en pont transparent entre le RPLidar C1 (UART) et un
client WiFi (le Mac, ou plus tard le Raspberry Pi) en TCP. Il ne parse aucune donnée :
il relaie les octets bruts dans les deux sens.

## Matériel

- Carte ESP32-S3-N16R8 (16 Mo flash, 8 Mo PSRAM)
- RPLidar C1 (UART natif, 460800 bauds)
- Alimentation 5V externe recommandée pour le LiDAR (le port USB seul peut ne pas
  fournir assez de courant au démarrage du moteur)

## Câblage

### Lidar

| RPLidar C1 | ESP32-S3 |
|---|---|
| TX (Jaune) | GPIO en RX (ex: 16) |
| RX (Vert) | GPIO en TX (ex: 17) |
| GND | GND |
| 5V | broche `5V` (voir silkscreen de la carte) |

⚠️ TX du LiDAR → RX de l'ESP32, et inversement (croisé).

### Right Motor

| Fonction | Pin adaptateur nappe |
| --- |--- |
| VCC - | Sur connecteur MOTOR => 6eme |
| VCC + | Sur connecteur MOTOR => 7eme |
| GND | 3 |
| VCC encodeur | 2 |
| Encodeur | 7 |

### Right Limit

| Fonction | Pin adaptateur nappe |
| --- |--- |
| GND | Sur connecteur MOTOR => 3eme |
| VCC 3,3 V? ou 5V ? | Sur connecteur MOTOR => 2eme |

### Right speaker

| Fonction | Pin adaptateur nappe |
| --- |--- |
| Left | 16 |
| Right | 15 |

### Left Motor

| Fonction | Pin adaptateur nappe |
| --- |--- |
| VCC - | Sur connecteur MOTOR => 5eme |
| VCC + | Sur connecteur MOTOR => 4eme |
| GND | 3 |
| VCC encodeur | 2 |
| Encodeur | 8 |

### Left Limit

| Fonction | Pin adaptateur nappe |
| --- |--- |
| GND | 3 |
| VCC 3,3 V? ou 5V ? | Sur connecteur MOTOR => 1er |

### Donc adaptateurs MOTOR sur la carte custom
1 : = 6 Right motor vcc -
2: GND = 3
3: GND = 8
4: = 5 left motor vcc -
5: = 2 right limit
6: = 1 left limit

-----

7: = 4 left motor vcc +
8: = 7 Right motor vcc +


## Configuration WiFi (sans hardcoder les identifiants)

Les identifiants WiFi sont gérés via Kconfig, pas en dur dans le code :

```bash
idf.py menuconfig
```

Navigue vers le menu "WiFi Configuration" (défini dans `main/Kconfig.projbuild`),
renseigne le SSID et le mot de passe. Les valeurs sont écrites dans `sdkconfig`
(qui est dans `.gitignore` — ne jamais le committer avec de vrais identifiants).

Le code récupère ces valeurs automatiquement via les macros générées
(`CONFIG_ESP_WIFI_SSID`, `CONFIG_ESP_WIFI_PASSWORD`).

## Build et flash

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/tty.usbmodemXXXX flash
```

Remplace `/dev/tty.usbmodemXXXX` par le port réel de ta carte (trouvable avec
`ls /dev/tty.*` avant/après branchement).

### En cas d'erreur `driver/gpio.h: No such file or directory`

Depuis ESP-IDF v5+, certains sous-composants du driver ont été séparés. Ajoute
`esp_driver_gpio` dans `PRIV_REQUIRES` du `CMakeLists.txt` du composant concerné,
puis nettoie et rebuild :

```bash
rm -rf build sdkconfig
idf.py set-target esp32s3
idf.py build
```

### En cas d'erreur de flash JTAG (`Failed to flash the device (JTAG)`)

Préférer un flash classique en UART plutôt que JTAG :

```bash
idf.py -p /dev/tty.usbmodemXXXX flash
```

Si `CRITICAL: Looks like another OpenOCD instance is running` apparaît, un process
OpenOCD est resté bloqué (souvent après un flash interrompu via VS Code) :

```bash
pkill -9 openocd
```

Puis relance le flash. Si le souci persiste, redémarre VS Code entièrement.

## Protocole du pont TCP

| Port | Fonction | IN OUT | Communication avec `nc` |
|---:|---|---|---|
| `8888` | Pont bidirectionnel brut avec le RPLidar C1 | OUT | `nc <IP_ESP32> 8888` ; les octets TCP sont transmis au LiDAR via UART et les octets du LiDAR sont renvoyés au client |
| `8889` | Commandes des moteurs | IN | `nc <IP_ESP32> 8889`, puis envoie une commande telle que `MOVE 150 FORWARD`, `ROTATE 90` ou `STOP` |
| `8890` | Télémétrie des encodeurs | OUT |`nc <IP_ESP32> 8890` ; une ligne JSON est reçue toutes les 100 ms |

Le client (ROS 2 côté Mac) peut envoyer au port `8888` les commandes RPLidar
standard (`0xA5 0x20` pour démarrer un scan, `0xA5 0x25` pour l'arrêter) — l'ESP32
ne les interprète pas, il les transmet simplement au LiDAR.

  ## Commande des moteurs

  Le contrôle des moteurs est disponible sur un second port TCP (`8889`) ; le port
  `8888` reste réservé au relais transparent du LiDAR. Les GPIO utilisés sont :

  | Fonction | GPIO ESP32-S3 |
  |---|---:|
  | Moteur gauche PWM1 / PWM2 | 4 / 5 |
  | Encodeur gauche | 47 |
  | Moteur droit PWM1 / PWM2 | 8 / 18 |
  | Encodeur droit | 1 |

  Envoie une commande terminée par un retour à la ligne :

  - `MOVE 150 FORWARD` ou `MOVE 150 REVERSE` : avance ou recule à la consigne indiquée (0–255), jusqu'à `STOP` ou la fermeture de la connexion.
  - `ROTATE 90` ou `ROTATE -90` : tourne jusqu'au nombre d'impulsions d'encodeur calculé pour l'angle (de -360 à 360 degrés).
  - `STOP` : arrête les deux moteurs.

  Par exemple, connecte-toi au port `8889` avec `nc <IP_ESP32> 8889`. Le serveur
  confirme chaque commande par `OK` ou répond `ERR` si elle est invalide. La
  conversion impulsions/degré (`PULSES_PER_DEGREE`) reprend la valeur initiale du
  code Pico (1.0) et devra être calibrée sur le robot.

  Les données des encodeurs sont disponibles en lecture seule sur un troisième
  serveur TCP, sur le port `8890`. Une ligne JSON est envoyée toutes les 100 ms :

  ```text
  {"left_pulses":1234,"left_speed":42,"right_pulses":1238,"right_speed":43}
  ```

  - `left_pulses` / `right_pulses` : compteurs cumulés d'impulsions
  - `left_speed` / `right_speed` : vitesses mesurées filtrées, sur l'échelle 0–255

  Exemple :

  ```bash
  nc <IP_ESP32> 8890
  ```

## Tester le pont sans ROS 2

Un script Python minimal permet de vérifier que le pont fonctionne avant de brancher
ROS 2 dessus :

```python
import socket

START_SCAN = bytes((0xA5, 0x20))
STOP_SCAN = bytes((0xA5, 0x25))

with socket.create_connection(("<IP_ESP32>", 8888)) as conn:
    conn.sendall(START_SCAN)
    try:
        while True:
            data = conn.recv(4096)
            if not data:
                break
            print(data.hex(" "))
    except KeyboardInterrupt:
        conn.sendall(STOP_SCAN)
```

Si des octets s'affichent en continu, le pont fonctionne — on passe au nœud ROS 2
(voir `README_ROS.md`).

## Monitorer le debug série

Le port USB natif de debug (distinct du port UART vers le LiDAR) permet de suivre
les logs du firmware (connexion WiFi, client TCP connecté/déconnecté, erreurs) :

```bash
idf.py -p /dev/tty.usbmodemXXXX monitor
```

## Trouver l'IP de l'ESP32

L'IP est affichée dans les logs au démarrage (`idf.py monitor`). Pour une IP stable,
réserver une adresse fixe pour l'ESP32 dans les paramètres DHCP de la box/routeur.# NEATO-D7-ROS-ESP32
