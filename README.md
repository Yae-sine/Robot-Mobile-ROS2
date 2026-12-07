# Robot Mobile ROS2 — Robot n°10

Robot STM32 (FreeRTOS + micro-ROS) piloté depuis une IHM PyQt5 sur PC, avec suivi de couleur par caméra sur Raspberry Pi 4.
Tous les échanges PC ↔ RPI ↔ STM32 passent par ROS2 (`ROS_DOMAIN_ID=10`).

<p align="center">
  <img src="docs/media/robot_3-4.jpg" alt="Robot vu de 3/4" height="300">
  <img src="docs/media/robot_dessus.jpg" alt="Robot vu de dessus" height="300">
</p>

## Démo

<p align="center">
  <a href="docs/media/demo.mp4"><img src="docs/media/demo.gif" alt="Démo : IHM, oscilloscope et robot" height="360"></a>
  <br><em>Aperçu — <a href="docs/media/demo.mp4">vidéo complète (36 s, mp4)</a></em>
</p>

## Architecture

```
[PC_HOST]  py_ihm (PyQt5)  ──WiFi / ROS2──  [RPI]  camera_tracking + micro_ros_agent  ──UART 115200──  [STM32] firmware FreeRTOS
```

![Architecture matérielle](docs/media/architecture_materielle.png)

| Dossier | Cible | Contenu |
|---|---|---|
| `WORKSPACE_F411_uROS/base_robot` | STM32 Nucleo F411 | Firmware STM32CubeIDE (FreeRTOS + micro-ROS) |
| `ros2_ws/src/camera_tracking` | RPI | Nœud C++ OpenCV : image brute / traitée + barycentre couleur |
| `ros2_ws/src/py_ihm` | PC | IHM PyQt5 |

## Lancement

Procédure complète (réseau, firmware, agent micro-ROS, caméra, IHM, évaluation, paramètres) : **[docs/GUIDE_LANCEMENT.md](docs/GUIDE_LANCEMENT.md)**.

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

---

<sub>Photos du robot et schémas : supports du cours « Robot Mobile ROS2 » de Vincent Kerhoas (ENIB).</sub>
