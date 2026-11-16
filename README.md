# Robot Mobile ROS2 — Robot n°10

Robot STM32 (FreeRTOS + micro-ROS) piloté depuis une IHM PyQt5 sur PC, avec suivi de couleur par caméra sur Raspberry Pi 4.
Tous les échanges PC ↔ RPI ↔ STM32 passent par ROS2 (`ROS_DOMAIN_ID=10`).

```
[PC_HOST]  py_ihm (PyQt5)  ──WiFi / ROS2──  [RPI]  camera_tracking + micro_ros_agent  ──UART 115200──  [STM32] firmware FreeRTOS
```

## Arborescence

| Dossier | Cible | Contenu |
|---|---|---|
| `WORKSPACE_F411_uROS/base_robot` | STM32 Nucleo F411 | Firmware STM32CubeIDE (FreeRTOS + micro-ROS) |
| `ros2_ws/src/camera_tracking` | RPI | Nœud C++ OpenCV : image brute / traitée + barycentre couleur |
| `ros2_ws/src/py_ihm` | PC | IHM PyQt5 |

## Modes

- **0 Manuel** : ordres de direction depuis l'IHM. Le mouvement vers un obstacle est bloqué (avant : IR, arrière : VL53L0X), on peut toujours tourner sur place ou s'éloigner.
- **1 Aléatoire** : avance 2 à 5 s puis tourne d'un côté aléatoire 0,5 à 1,5 s, en boucle. Obstacle devant → recule 0,6 s (si l'arrière est libre) puis tourne.
- **2 Tracking** : suit le barycentre de la couleur choisie. Arrêt si obstacle devant, si cible perdue, ou si `/camera/src_xy` n'arrive plus depuis 500 ms.

L'**arrêt d'urgence** (`s` sur `/command/move`) fonctionne dans tous les modes et repasse en mode manuel.

## Topics ROS2

| Topic | Type | Émetteur → Récepteur | Contenu |
|---|---|---|---|
| `/command/mode` | String | IHM → STM32 | `0`, `1`, `2` |
| `/command/move` | String | IHM → STM32 | `f`/`b`/`l`/`r`/`s` + consigne (ex. `f500`), `v500` = consigne seule, `c` = armer l'enregistrement de courbe |
| `/command/tracking_color` | String | IHM → RPI | `Rouge`, `Vert`, `Bleu`, `Jaune`, `Magenta`, `Cyan` |
| `/command/hsv` | String | IHM → RPI | `hmin,smin,vmin,hmax,smax,vmax` (H 0-179) |
| `/camera/src_frame` | Image (bgr8 320x240) | RPI → IHM | image brute |
| `/camera/processed_frame` | Image (bgr8 320x240) | RPI → IHM | masque couleur + barycentre + zone morte |
| `/camera/src_xy` | String | RPI → STM32, IHM | `cx,cy` ou `0,0` si rien |
| `/sensor/motor_speed` | String (10 Hz) | STM32 → IHM | `speed=#N,consigne=#N` |
| `/sensor/receive_obstacle` | String (10 Hz) | STM32 → IHM | `front_obstacle=#0/1,rear_obstacle=#0/1` |
| `/diagnostic/sensor_data` | String (5 Hz) | STM32 → IHM | VL53, IR, vitesses, timestamp |
| `/diagnostic/analysis` | String | STM32 → IHM | alertes (toutes les 2 s si besoin) |

## Firmware STM32 — tâches FreeRTOS

| Tâche | Prio | Période | Rôle |
|---|---|---|---|
| `robot_control_task` | 28 | 5 ms (`vTaskDelayUntil`, PB4 à l'oscillo) | encodeurs, IR, logique des modes, PI vitesse sur les 2 roues dans tous les états |
| `sensor_data_collector_task` | 27 | 50 ms | lit le VL53L0X, met à jour les données partagées, **donne** `xNewDataSem` |
| `microros_task` | 25 | ~10 ms | **seule** tâche qui publie / exécute les callbacks micro-ROS |
| `data_analyzer_task` | 24 | sur `xNewDataSem` | **attend** le collecteur, analyse toutes les 2 s, dump CSV de la courbe |
| `displayTask` | 23 | 200 ms | LCD : mode (ligne 1), état (ligne 2) |

Synchronisation :
- `xNewDataSem` (sémaphore binaire) : collecteur → analyseur (producteur / consommateur).
- `xDataMutex` : données capteurs partagées (contrôle, collecteur, analyseur).
- `xI2CMutex` : bus I2C1 partagé entre le VL53L0X et le LCD.
- `xPubMutex` : messages préparés par collecteur/analyseur, publiés par `microros_task` (micro-ROS n'est pas thread-safe).

### Courbe de vitesse en boucle fermée
1. Ouvrir le terminal série : `screen /dev/ttyACM0 115200`.
2. Dans l'IHM (mode manuel) : **Enregistrer courbe vitesse**, puis **▲**.
3. 1 s (200 points à Te = 5 ms) est envoyée entre `CURVE_BEGIN` et `CURVE_END` (`CURVE,i,consigne,speedL,speedR`) → copier dans un tableur.
   Les tableaux `tab_cde`, `tab_speed_L`, `tab_speed_R` sont aussi visibles dans *Live Expressions* du débogueur.

---

# Lancement de A à Z

Prérequis : PC Ubuntu 22.04 + ROS2 Humble + STM32CubeIDE (PCs ENIB), robot n°10 (RPI : `192.168.50.75`).

### 1. Réseau et ROS_DOMAIN_ID (PC **et** RPI)
```bash
# PC : se connecter au WiFi "e021"
ssh rpi@192.168.50.75            # mot de passe : voir la page "[RPI] Getting Started" du cours
echo "export ROS_DOMAIN_ID=10" >> ~/.bashrc && source ~/.bashrc   # sur le PC ET sur la RPI
```

### 2. Firmware STM32 (sur le PC)
1. STM32CubeIDE → *File → Switch Workspace* → `WORKSPACE_F411_uROS`.
2. *File → Import → Existing Projects into Workspace* → `base_robot`.
3. *Project → Build* puis *Run* (Nucleo branchée en USB).
4. Debug série : `screen /dev/ttyACM0 115200` (affiche le heap libre au démarrage et l'état toutes les 2 s).

> Ne pas régénérer le code avec CubeMX (`.ioc`) : `FreeRTOSConfig.h` (heap 24 Ko) serait écrasé.

### 3. Agent micro-ROS (sur la RPI)
```bash
cd ~/microros_ws && . install/setup.bash
pkill -9 micro_ros_agent
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```
Puis **RESET** sur la Nucleo (le firmware réessaie toutes les secondes tant que l'agent n'est pas joignable).

Vérification (PC ou RPI) :
```bash
ros2 topic list
ros2 topic echo /sensor/receive_obstacle
ros2 topic pub --once /command/move std_msgs/msg/String "data: 'f300'"
ros2 topic pub --once /command/move std_msgs/msg/String "data: 's'"
```

### 4. Nœud caméra (sur la RPI)
```bash
# depuis le PC :
scp -r ros2_ws/src/camera_tracking rpi@192.168.50.75:~/ros2_ws/src/
# sur la RPI :
cd ~/ros2_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build --packages-select camera_tracking
. install/setup.bash
ros2 run camera_tracking camera_tracking            # options : --ros-args -p device:=0 -p period_ms:=50
```

### 5. IHM (sur le PC)
```bash
cd ros2_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build --packages-select py_ihm
. install/setup.bash
ros2 run py_ihm ihm_ros2
```

### 6. Démonstration / évaluation
- Tester les 3 modes depuis l'IHM ; en tracking, régler la couleur ou la plage HSV et vérifier sur « Image traitée ».
- Graphe RQT des nœuds et topics : `rqt_graph` (PC, avec tout lancé).
- Période d'échantillonnage : oscilloscope sur **PB4** (front montant toutes les 5 ms).
- Courbe de vitesse : voir plus haut.

## Paramètres

| Paramètre | Fichier | Valeur |
|---|---|---|
| `ROS_DOMAIN_ID` | `main.c` | 10 |
| `IR_THRESHOLD` / `VL53_THRESHOLD` | `main.c` | 2000 / 200 mm |
| `w_cam` / `h_cam` / `CAM_DEADZONE` | `main.c` et `camera_tracking.cpp` (doivent correspondre) | 320 / 240 / 40 px |
| PI | `main.c` | Kp = 0.01, Ti = 0.1·τ (τ = 40 ms), Te = 5 ms, anti-windup |
| Diamètre roue (conversion m/s, km/h) | `py_ihm.py` (`D`) | 0.098 m |
