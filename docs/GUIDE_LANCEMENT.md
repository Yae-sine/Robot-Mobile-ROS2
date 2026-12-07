# Guide de lancement — de A à Z

[← Retour au README](../README.md)

Prérequis : PC Ubuntu 22.04 + ROS2 Humble + STM32CubeIDE (PCs ENIB), robot n°10 (RPI : `192.168.50.75`).

![Réseau ROS2](media/reseau_ros2.png)

## 1. Réseau et ROS_DOMAIN_ID (PC **et** RPI)
```bash
# PC : se connecter au WiFi "e021"
ssh rpi@192.168.50.75            # mot de passe : voir la page "[RPI] Getting Started" du cours
echo "export ROS_DOMAIN_ID=10" >> ~/.bashrc && source ~/.bashrc   # sur le PC ET sur la RPI
```

## 2. Firmware STM32 (sur le PC)
1. STM32CubeIDE → *File → Switch Workspace* → `WORKSPACE_F411_uROS`.
2. *File → Import → Existing Projects into Workspace* → `base_robot`.
3. *Project → Build* puis *Run* (Nucleo branchée en USB).
4. Debug série : `screen /dev/ttyACM0 115200` (affiche le heap libre au démarrage et l'état toutes les 2 s).

> Ne pas régénérer le code avec CubeMX (`.ioc`) : `FreeRTOSConfig.h` (heap 24 Ko) serait écrasé.

## 3. Agent micro-ROS (sur la RPI)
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

## 4. Nœud caméra (sur la RPI)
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

## 5. IHM (sur le PC)
```bash
cd ros2_ws
rosdep install -i --from-path src --rosdistro humble -y
colcon build --packages-select py_ihm
. install/setup.bash
ros2 run py_ihm ihm_ros2
```

## 6. Démonstration / évaluation
- Tester les 3 modes depuis l'IHM ; en tracking, régler la couleur ou la plage HSV et vérifier sur « Image traitée ».
- Graphe RQT des nœuds et topics : `rqt_graph` (PC, avec tout lancé).
- Période d'échantillonnage : oscilloscope sur **PB4** (front montant toutes les 5 ms).
- Courbe de vitesse : voir ci-dessous.

### Courbe de vitesse en boucle fermée
1. Ouvrir le terminal série : `screen /dev/ttyACM0 115200`.
2. Dans l'IHM (mode manuel) : **Enregistrer courbe vitesse**, puis **▲**.
3. 1 s (200 points à Te = 5 ms) est envoyée entre `CURVE_BEGIN` et `CURVE_END` (`CURVE,i,consigne,speedL,speedR`) → copier dans un tableur.
   Les tableaux `tab_cde`, `tab_speed_L`, `tab_speed_R` sont aussi visibles dans *Live Expressions* du débogueur.

## Paramètres

| Paramètre | Fichier | Valeur |
|---|---|---|
| `ROS_DOMAIN_ID` | `main.c` | 10 |
| `IR_THRESHOLD` / `VL53_THRESHOLD` | `main.c` | 2000 / 200 mm |
| `w_cam` / `h_cam` / `CAM_DEADZONE` | `main.c` et `camera_tracking.cpp` (doivent correspondre) | 320 / 240 / 40 px |
| PI | `main.c` | Kp = 0.01, Ti = 0.1·τ (τ = 40 ms), Te = 5 ms, anti-windup |
| Diamètre roue (conversion m/s, km/h) | `py_ihm.py` (`D`) | 0.098 m |
