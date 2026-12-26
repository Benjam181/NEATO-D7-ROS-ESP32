# ROS 2 — Workspace SLAM (RPLidar C1 via TCP)

Workspace ROS 2 Humble sur macOS, géré avec Pixi/RoboStack. Contient un nœud C++
custom (`rplidar_tcp_driver_cpp`) qui se connecte en TCP au pont ESP32 (voir
`README_ESP32.md`), parse le protocole RPLidar, et publie `/scan`.

## Pourquoi un nœud custom plutôt que `rplidar_ros` standard

Le driver officiel `rplidar_ros` attend un port série physique. Sur macOS, un port
série virtuel créé via `socat` (pour relayer le flux TCP de l'ESP32) est un PTY, qui
ne supporte pas l'ioctl `IOSSIOSPEED` nécessaire pour configurer la vitesse non
standard du C1 (460800 bauds) — ça fait planter `rplidar_ros`. D'où ce nœud maison,
qui parle directement en TCP à l'ESP32 sans passer par un port série émulé.

## Pré-requis

- [Pixi](https://pixi.sh) installé :
  ```bash
  curl -fsSL https://pixi.sh/install.sh | bash
  ```
- Désactiver l'auto-activation de Conda si tu as Miniconda/Anaconda installé par
  ailleurs (source de conflits avec Pixi) :
  ```bash
  conda config --set auto_activate_base false
  ```
- ⚠️ Le chemin du projet ne doit **pas contenir d'espace** (bug connu avec la
  chaîne d'outils `cctools-port` sur macOS lors du build).

## Comprendre Pixi dans ce projet

Le fichier `pixi.toml` à la racine du workspace définit l'environnement (channels
RoboStack + conda-forge, paquets ROS 2, plateforme). Deux façons de l'utiliser :

- **`pixi run <commande>`** : exécute une commande ponctuelle dans l'environnement,
  sans rester dedans. Pratique pour une commande isolée.
- **`pixi shell`** : ouvre un sous-shell avec l'environnement activé en continu —
  recommandé dès que tu enchaînes plusieurs commandes ROS 2 (build, source,
  `ros2 run`, `ros2 topic echo`...), pour éviter les désynchronisations entre
  appels `pixi run` successifs.

```bash
cd ros_ws
pixi shell
```

Vérifie que l'environnement est bien le bon :
```bash
echo $CONDA_PREFIX
# doit afficher .../ros_ws/.pixi/envs/default, jamais /opt/miniconda3 ou autre
```

## Installer l'environnement (première fois)

`pixi.toml` doit contenir les deux channels, dans cet ordre :
```toml
[workspace]
channels = ["https://prefix.dev/robostack-humble", "https://prefix.dev/conda-forge"]
platforms = ["osx-arm64"]  # ou osx-64 selon ta puce
```

```bash
pixi add ros-humble-ros-base      # pas "ros-humble-desktop" : souvent indisponible sur arm64
pixi add ros-humble-rviz2
pixi add ros-humble-slam-toolbox
pixi add colcon-common-extensions
```

> `ros-humble-desktop` échoue fréquemment sur `osx-arm64` (certains sous-paquets
> Gazebo/rviz2 pas buildés nativement). `ros-base` + paquets ciblés est plus fiable.

## Builder le nœud custom

### Structure du package

```
ros_ws/
└── src/
    └── rplidar_tcp_driver_cpp/
        ├── CMakeLists.txt
        ├── package.xml
        └── src/
            └── tcp_lidar_node.cpp
```

### `CMakeLists.txt` (version qui fonctionne sur macOS/RoboStack)

```cmake
cmake_minimum_required(VERSION 3.10)
project(rplidar_tcp_driver_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

link_directories($ENV{CONDA_PREFIX}/lib)

add_executable(tcpLidarNode src/tcp_lidar_node.cpp)
ament_target_dependencies(tcpLidarNode rclcpp sensor_msgs)

# Force le chargement de libpython pour résoudre les symboles Python requis
# au runtime par les bibliothèques de typesupport chargées dynamiquement par
# rclcpp (contournement d'un souci de résolution de symboles "flat namespace"
# propre à macOS)
target_link_libraries(tcpLidarNode "$ENV{CONDA_PREFIX}/lib/libpython3.12.dylib")

install(TARGETS
  tcpLidarNode
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
```

### Build

```bash
pixi shell
cd ros_ws
rm -rf build install log   # build propre, surtout après une modif du CMakeLists
colcon build --packages-select rplidar_tcp_driver_cpp
```

### Vérifications post-build utiles

```bash
# Le rpath vers l'environnement Pixi doit être présent
otool -l install/rplidar_tcp_driver_cpp/lib/rplidar_tcp_driver_cpp/tcpLidarNode | grep -A2 LC_RPATH

# libpython doit être liée
otool -L install/rplidar_tcp_driver_cpp/lib/rplidar_tcp_driver_cpp/tcpLidarNode | grep -i python
```

## Lancer le nœud

```bash
pixi shell
cd ros_ws
source install/setup.zsh
ros2 run rplidar_tcp_driver_cpp tcpLidarNode --ros-args \
  -p host:=<IP_ESP32> \
  -p port:=8888
```

Paramètres disponibles :
- `host` : IP de l'ESP32 (défaut dans le code, à overrider si besoin)
- `port` : port TCP du pont (8888 par défaut)
- `frame_id` : nom du repère TF publié (défaut `laser_frame`)

## Odométrie des roues

`encoderTelemetryNode` se connecte au port TCP `8890` et publie les compteurs
cumulés sur `/joint_states`. `wheelOdomNode` consomme ce topic, publie `/odom` et
la TF `odom -> base_link`. Il faut d'abord mesurer les dimensions des roues et
calibrer le nombre d'impulsions par tour ; aucune valeur n'est supposée par défaut.

Les compteurs du firmware sont non signés et ne donnent pas le sens de rotation.
Le nœud le déduit donc depuis `/cmd_vel`, selon le comportement actuel de
`movementNode` (rotation sur place prioritaire, sinon déplacement rectiligne).
L'odométrie est approximative et dépend de la calibration ainsi que de l'usage de
`/cmd_vel` pour commander le robot.

## Lancer le SLAM et visualiser la carte

Ouvre un terminal par commande ci-dessous. Dans chaque terminal, active
l'environnement et source le workspace :

```bash
cd ros_ws
pixi shell
source install/setup.zsh
```

### 1. Démarrer le LiDAR

```bash
ros2 run rplidar_tcp_driver_cpp tcpLidarNode --ros-args \
  -p host:=<IP_ESP32> -p port:=8888
```

### 2. Démarrer la télémétrie et l'odométrie

Dans un autre terminal :

```bash
ros2 run rplidar_tcp_driver_cpp encoderTelemetryNode --ros-args \
  -p host:=<IP_ESP32> -p port:=8890
```

Dans un troisième terminal, remplace les paramètres par les mesures calibrées :

```bash
ros2 run rplidar_tcp_driver_cpp wheelOdomNode --ros-args \
  -p wheel_radius:=<rayon_en_metres> \
  -p wheel_separation:=<entraxe_en_metres> \
  -p pulses_per_revolution:=<impulsions_par_tour>
```

`left_encoder_polarity` et `right_encoder_polarity` (défaut `1`) peuvent être
réglés à `-1` si le sens observé d'une roue est inversé.

### 3. Publier la position du LiDAR en TF

Mesure la position et l'orientation du LiDAR par rapport au centre du robot,
puis remplace les paramètres ci-dessous. Les distances sont en mètres et les
angles en radians :

```bash
ros2 run tf2_ros static_transform_publisher \
  --x <x> --y <y> --z <z> \
  --roll 0 --pitch 0 --yaw <yaw> \
  --frame-id base_link --child-frame-id laser_frame
```

Cette commande publie `base_link -> laser_frame`. `wheelOdomNode` publie déjà
`odom -> base_link` ; ne lance pas un second broadcaster pour cette TF.

### 4. Vérifier les topics et les TF

```bash
ros2 topic hz /scan
ros2 topic echo --once /odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser_frame
```

### 5. Lancer SLAM Toolbox

Dans un autre terminal :

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
```

Fais ensuite déplacer lentement le robot pour construire une carte. Pour le
commander depuis ROS, démarre `movementNode` dans un autre terminal :

```bash
ros2 run rplidar_tcp_driver_cpp movementNode --ros-args -p host:=<IP_ESP32>
```

Exemple de commande manuelle via ROS :

```bash
ros2 topic pub --once /motor_command std_msgs/msg/String "{data: 'MOVE 50 FORWARD'}"
ros2 topic pub --once /motor_command std_msgs/msg/String "{data: 'STOP'}"
```

`MOVE` continue jusqu'à `STOP`. `/cmd_vel` est aussi accepté ; son délai d'arrêt
par défaut est de 0,5 seconde sans nouveau message.

### 6. Afficher la carte dans RViz

Dans un autre terminal :

```bash
ros2 run rviz2 rviz2
```

Dans RViz :

1. **Global Options → Fixed Frame** : choisir `map`.
2. **Add → By topic** : ajouter `/map` (**Map**).
3. Ajouter `/scan` (**LaserScan**) pour visualiser le LiDAR.

SLAM Toolbox publie `map -> odom` au fur et à mesure qu'il traite les scans.
Pour vérifier la carte, tu peux aussi exécuter `ros2 topic echo --once /map`.

## Troubleshooting courant

| Symptôme | Cause probable | Fix |
|---|---|---|
| `No candidates were found for ros-humble-desktop` | Paquet indisponible sur `osx-arm64` | Utiliser `ros-base` + paquets ciblés |
| `Package 'rplidar_tcp_driver_cpp' not found` | Workspace pas sourcé dans le terminal courant | `source install/setup.zsh` |
| `ld: library 'yaml' not found` | Linker ne trouve pas les libs de l'env Pixi | Ajouter `link_directories($ENV{CONDA_PREFIX}/lib)` dans le CMakeLists |
| `Library not loaded: @rpath/librclcpp.dylib` | Rpath absent du binaire | `set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)` dans le CMakeLists + rebuild complet |
| `symbol not found in flat namespace '_PyExc_RuntimeError'` | `libpython` non chargée en mémoire, requise par le typesupport `rosidl` au runtime | `target_link_libraries(... libpython3.12.dylib)` dans le CMakeLists |
| `CMake Error ... ament_lint_auto must be called before ament_package()` | Bloc de test mal placé dans le CMakeLists | Déplacer le bloc `if(BUILD_TESTING) ... endif()` avant `ament_package()` |
| Erreur `cctools-port` / `opening input file: No such file or directory` au link | Espace dans le chemin du projet | Renommer le dossier sans espace (ex: `robot-aspirateur`) |
| `(base)` visible dans le prompt en permanence | Conda "base" auto-activé, entre en conflit avec Pixi | `conda deactivate` + `conda config --set auto_activate_base false` |
| `/map` absent | SLAM Toolbox n'est pas lancé ou ne reçoit pas `/scan` | Vérifier le nœud SLAM et le nombre d'abonnés de `/scan` (voir ci-dessous) |
| `Failed to compute odom pose` | `base_frame` de SLAM ne correspond pas aux frames TF du robot | Régler `base_frame` sur `base_link` (voir ci-dessous) |
| `Invalid frame ID` au lancement de `tf2_echo`, puis une transformation s'affiche | Le listener a démarré avant le premier message TF | Avertissement transitoire ; vérifier que la transformation s'affiche ensuite |

### Dépanner SLAM et les transformations

Exécuter ces vérifications pendant que SLAM Toolbox tourne :

```bash
ros2 node list | grep -i slam
ros2 topic info /scan --verbose
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom laser_frame
```

Le nœud SLAM doit être présent, `/scan` doit avoir au moins un abonné et publier
des messages, et `tf2_echo` doit afficher la transformation. Si le nombre
d'abonnés de `/scan` est nul, lancer SLAM Toolbox dans un autre terminal et y
laisser le processus actif. Chaque terminal doit être dans l'environnement Pixi
et avoir sourcé `install/setup.zsh`.

Dans la configuration Humble par défaut, SLAM Toolbox utilise
`base_frame: base_footprint`, alors que l'odométrie de ce projet publie
`odom -> base_link`. Vérifier la valeur pendant que le nœud est actif :

```bash
ros2 param get /slam_toolbox base_frame
ros2 run tf2_ros tf2_echo odom base_link
```

Si le paramètre vaut `base_footprint` et que cette frame n'existe pas, créer une
copie locale de la configuration par défaut et modifier `base_frame` en
`base_link` :

```bash
cp "$(ros2 pkg prefix slam_toolbox)/share/slam_toolbox/config/mapper_params_online_async.yaml" \
  "$HOME/mapper_params_robot.yaml"
```

Puis relancer SLAM avec cette copie :

```bash
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=false \
  slam_params_file:="$HOME/mapper_params_robot.yaml"
```

Les translations de `static_transform_publisher` sont en mètres : convertir
les mesures en millimètres avant de les saisir (par exemple, `125 mm` devient
`0.125`).

## Pour la suite (Raspberry Pi)

Le même code C++ (`tcp_lidar_node.cpp`) devrait compiler directement sur
Raspberry Pi/Ubuntu sans les contournements macOS ci-dessus (rpath, libpython,
cctools) — ROS 2 étant "tier 1" sur Linux, ces problèmes sont spécifiques à macOS.
Le `CMakeLists.txt` pourra être simplifié (retirer `link_directories`,
`target_link_libraries libpython`) une fois sur la cible finale.