# Officina robotica — Robotics Lab 2026

Postazione di foratura in officina: un robot mobile **fra2mo** porta una lamiera alla cella, un **KUKA LBR iiwa 14** la preleva con una ventosa, la fora nei punti rilevati dalla camera e la riconsegna.

| Voce | Valore |
|---|---|
| ROS | 2 Humble (Ubuntu 22.04 nel container) |
| Simulatore | Ignition Gazebo **Fortress 6** (comando `ign gazebo`, non `gz`) |
| Stato | Step 2 (mondo) ✅ · Step 3a (robot nel mondo) ✅ · Step 3b (tool, lamiera, DetachableJoint) 🔶 implementato, in verifica |

---

## 1. Avvio rapido dopo un riavvio del PC

### Terminale 1 — avvia il container (sull'host)

```bash
~/Desktop/RoboticsLAB/ros2_docker_scripts/./docker_run_container.sh
```
Nel wizard scegli **immagine 2** (`rl26_image1510`) e la cartella **`Desktop/RL26project`**.

> Se lo script segnala che il container `rl26_image1510_cont` esiste già (era solo fermo):
> ```bash
> docker start -ai rl26_image1510_cont
> ```

### Terminale 1 — dentro il container: build e lancio (versione più recente)

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to officina_sim --symlink-install
source install/setup.bash
ros2 launch officina_sim scene.launch.py
```

Si apre Gazebo con l'officina, l'iiwa sul piedistallo, il fra2mo a HOME (x −5.0, y −2.5) con la lamiera sul pianale e i due tool nella rastrelliera.
Per lanciare uno step precedente vedi §2.

Con `--symlink-install` la build serve solo quando aggiungi file o modifichi `CMakeLists.txt`/`package.xml`/`setup.py`; per modifiche a launch, xacro, sdf e yaml basta rilanciare.

### Terminali successivi (sull'host)

```bash
docker exec -it rl26_image1510_cont bash
source ~/ros2_ws/install/setup.bash
```

---

## 2. Gli step del progetto e come lanciarne uno

Il progetto è sviluppato a strati: ogni step aggiunge un pezzo e ha un proprio branch (o commit) su GitHub.

| Step | Contenuto | Dove si trova | Build | Lancio |
|---|---|---|---|---|
| 2 | mondo officina + camera RGB-D fissa | commit `d0b65c7` | `--packages-up-to officina_gazebo` | `ros2 launch officina_gazebo world.launch.py` |
| 3a | + iiwa su piedistallo, fra2mo con pianale, LiDAR e D435 | commit `3034c1b` (e `main`) | `--packages-up-to officina_gazebo` | `ros2 launch officina_gazebo sim.launch.py` |
| 3b | + tool (ventosa, trapano), lamiera con tag ArUco, DetachableJoint | branch `step3b-tools-detachable` | `--packages-up-to officina_sim` | `ros2 launch officina_sim scene.launch.py` |

Ogni step contiene anche i launch degli step precedenti: dallo Step 3b si possono lanciare anche `world.launch.py` e `sim.launch.py`.

### Passare a uno step intermedio

```bash
cd ~/ros2_ws/src/officina_project
git status                          # deve essere "pulito": prima committa o salva le modifiche
git fetch origin
git switch --detach 3034c1b         # oppure: git switch step3b-tools-detachable / git switch main

cd ~/ros2_ws
rm -rf build/officina_* install/officina_*     # vedi nota sotto
colcon build --packages-up-to officina_gazebo --symlink-install   # pacchetto indicato nella tabella
source install/setup.bash
ros2 launch officina_gazebo sim.launch.py      # comando indicato nella tabella
```

Per tornare alla versione di lavoro: `git switch step3b-tools-detachable` (o `main`), poi di nuovo pulizia, build e `source`.

**Perché cancellare `build/officina_*` e `install/officina_*`:** con `--symlink-install` i file installati sono collegamenti ai sorgenti. Cambiando step, i file che non esistono in quella versione lasciano collegamenti rotti, e i pacchetti di step successivi (es. `officina_sim`) restano installati anche se non esistono più. I repo del corso (`ros2_iiwa`, `ros2_fra2mo`) non vanno ricompilati.

> Opzionale, per avere nomi invece di hash:
> `git branch step2 d0b65c7 && git branch step3a 3034c1b && git push origin step2 step3a`

---

## 3. Comandi di lancio

| Comando | Cosa avvia | Da step |
|---|---|---|
| `ros2 launch officina_gazebo world.launch.py` | solo il mondo | 2 |
| `ros2 launch officina_gazebo spawn_robots.launch.py` | solo i robot (con un mondo già aperto) | 3a |
| `ros2 launch officina_gazebo sim.launch.py` | mondo + iiwa + fra2mo | 3a |
| `ros2 launch officina_sim props.launch.py` | solo tool + lamiera + bridge attach/detach (con `sim` già avviato) | 3b |
| `ros2 launch officina_sim scene.launch.py` | `sim` + tool + lamiera: scena completa | 3b |

### Argomenti

| Launch | Argomento | Default | Significato |
|---|---|---|---|
| `world` | `gui` | `true` | `false` = solo server, senza finestra |
| `world` | `paused` | `false` | parte in pausa |
| `world` | `verbose` | `3` | verbosità Gazebo 0–4 |
| `world` | `bridge_points` | `false` | pubblica anche la point cloud della camera fissa |
| `world` | `world` | `officina.sdf` | file SDF del mondo |
| `world` | `extra_resource_paths` | — | percorsi modelli aggiuntivi |
| `spawn_robots` | `spawn_iiwa` / `spawn_fra2mo` | `true` | spawn del singolo robot |
| `spawn_robots` | `iiwa_controller` | `iiwa_arm_trajectory_controller` | controller del braccio |
| `spawn_robots` | `command_interface` | `position` | `position` / `velocity` / `effort` |
| `spawn_robots` | `fra2mo_x`, `fra2mo_y`, `fra2mo_yaw` | `-5.0`, `-2.5`, `0.0` | posa HOME del fra2mo |
| `spawn_robots` | `deck_top_z` | `0.30` | quota del pianale |
| `sim` | `spawn_delay` | `3.0` | secondi tra apertura mondo e spawn robot |
| `scene`, `props` | `workpiece_location` | `fra2mo` | `fra2mo` = lamiera sul pianale a HOME (scena della missione); `bench` = lamiera sul banco sotto la camera (test visione) |
| `props` | `workpiece_config` | `officina_sim/config/workpiece.yaml` | geometria lamiera e punti di foratura |
| `props` | `props_config` | `officina_sim/config/props.yaml` | posizioni tool e sequenza di sganci iniziale |

Gli argomenti di un launch incluso si possono passare al launch che lo include, es.:
`ros2 launch officina_sim scene.launch.py gui:=false workpiece_location:=bench`

---

## 4. Step 3b — tool, lamiera, DetachableJoint

### Cosa è stato fatto
- **Tool A (ventosa) e Tool B (trapano)** — `officina_gazebo/models/tool_suction`, `tool_drill`: modelli SDF dinamici a primitive (in futuro mesh CATIA cambiando solo `<geometry>`). Stessa flangia, corpo e colletto Ø 0.10 m: il colletto appoggia sul bordo della tasca a U della rastrelliera (z 0.66), ventosa e punta restano sospese nella tasca. Stessa presa per entrambi.
- **Lamiera** 0.30 × 0.20 × 0.03 m, 0.5 kg — SDF **generato** da `officina_sim/config/workpiece.yaml`: 4 punti di foratura fissi, un tag ArUco `DICT_4X4_50` (id 1–4, lato 4 cm) per punto, foro al centro del tag. Lo stesso yaml sarà la ground truth per l'errore di foratura.
- **4 DetachableJoint** (giunti fissi comandati via topic):

  | Giunto | Parent → child | Plugin in | Topic |
  |---|---|---|---|
  | presa ventosa | `iiwa/link_7` → `tool_suction` | xacro iiwa | `/iiwa/tool_suction/{attach,detach}` |
  | presa trapano | `iiwa/link_7` → `tool_drill` | xacro iiwa | `/iiwa/tool_drill/{attach,detach}` |
  | aspirazione | `tool_suction` → `workpiece` | modello ventosa | `/tool_suction/workpiece/{attach,detach}` |
  | morsetto | `fra2mo/base_footprint` → `workpiece` | xacro fra2mo | `/fra2mo/clamp/{attach,detach}` |

- **Nodo `props_manager`** (pacchetto `officina_sim`): attende che il controller del braccio sia `active`, spawna tool e lamiera (posa del pianale letta dal TF `base_footprint → deck_link`), sgancia tutti i giunti, attende l'appoggio della lamiera, riaggancia il morsetto e pubblica `/officina/sim_ready = true`.
- **Colori in Gazebo** per piedistallo e pianale (`<gazebo reference>`).

### Regole dei DetachableJoint in Fortress
- Il giunto **nasce agganciato** appena esiste il child, alla posa relativa del momento: lo stato iniziale voluto lo impone `props_manager`.
- Il child deve essere un **corpo libero**: la lamiera non può essere agganciata a morsetto e ventosa insieme. Presa dal fra2mo: `clamp/detach` → `workpiece/attach`. Riconsegna: l'inverso.
- `attach` salda alla posa **corrente**: il braccio deve essere già nella posa di presa.

### Test manuali (secondo terminale, scena avviata)
```bash
ros2 topic echo --once /officina/sim_ready            # data: true = scena pronta

# morsetto: la lamiera deve seguire il fra2mo
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

# sgancio / riaggancio manuale di un giunto
ros2 topic pub --once /fra2mo/clamp/detach std_msgs/msg/Empty "{}"
ros2 topic pub --once /fra2mo/clamp/attach std_msgs/msg/Empty "{}"

# tag ArUco visti dalla camera fissa (scena con workpiece_location:=bench)
ros2 run officina_sim check_workpiece_tags            # attesi id 1-4, lato ≈ 22 px; immagine in /tmp

# SDF della lamiera generato dallo yaml
ros2 run officina_sim workpiece_sdf --config $(ros2 pkg prefix officina_sim)/share/officina_sim/config/workpiece.yaml
```

TCP rispetto alla faccia superiore della flangia del tool: ventosa 0.100 m, trapano 0.102 m.

---

## 5. Verifiche veloci (secondo terminale)

```bash
# controller del braccio: devono risultare "active"
ros2 control list_controllers

# sensori
ros2 topic hz /lidar
ros2 topic hz /overhead_camera/image
ros2 topic hz /fra2mo/camera/image

# muovi il braccio (7 giunti, 3 s)
ros2 topic pub --once /iiwa_arm_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_a1, joint_a2, joint_a3, joint_a4, joint_a5, joint_a6, joint_a7],
  points: [{positions: [0.0, 0.5, 0.0, -1.2, 0.0, 1.0, 0.0], time_from_start: {sec: 3}}]}"

# muovi il fra2mo in avanti (Ctrl+C per smettere, poi ferma con il comando successivo)
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"

# immagini delle camere
ros2 run rqt_image_view rqt_image_view
```

Valori attesi (CPU, senza GPU, Step 3a): RTF ≈ 0.55, `/lidar` ≈ 9–10 Hz, camere ≈ 13–15 Hz in tempo simulato.
`ros2 topic hz` misura in tempo reale: frequenza simulata ≈ valore / RTF.

### Warning innocui
`ColladaLoader ... 'COLOR' not supported`, `ign_ros2_control plugin got renamed to gz_ros2_control`, avvisi QML `onFoo`, `libEGL ... Permission denied` (nel container manca la GPU).

---

## 6. Chiusura

`Ctrl+C` nel terminale del launch. Se resta un Gazebo appeso:
```bash
pkill -f "ign gazebo"
```
Per uscire dal container: `exit` (il container si ferma; al prossimo avvio vedi §1).

---

## 7. Salvare il lavoro su GitHub (dal container)

```bash
cd ~/ros2_ws/src/officina_project
git pull --rebase             # prendi le modifiche fatte altrove (es. dal web)
git add -A
git commit -m "descrizione"
git push                      # utente: gianmarcoiovino, password: token GitHub
```

### File ricevuti in uno zip
Estrarre **da terminale** con `unzip -o`, che sovrascrive solo i file contenuti nell'archivio:
```bash
unzip -o ~/Downloads/<file>.zip -d ~/Desktop/RL26project/
```
Non usare "Estrai qui" del gestore grafico se lo zip contiene una cartella `officina_project/`: rispondendo "Sostituisci" cancella la cartella esistente, `.git` compreso (ripristino: riclonare il branch da GitHub e ricopiare i file).

### Branch: un ramo per ogni step

Un **branch** è una linea di sviluppo separata dentro lo stesso repository; tecnicamente è
solo un puntatore a un commit, che avanza a ogni nuovo commit sul branch.

```
main:         A ── B ── C                    ← versione "buona", funzionante
                         \
step3b:                   D ── E             ← lavori qui senza toccare main
```

**Regola del progetto:** ogni step si sviluppa in un branch dedicato, creato da `main`.
Quando lo step è verificato viene unito in `main` e il branch **resta conservato** su GitHub,
così ogni versione funzionante è recuperabile e la storia mostra lo sviluppo a strati.

Comandi base:
```bash
git branch                     # elenca i branch, * = quello attuale
git switch -c step3b           # crea il branch step3b e ci passa
git switch main                # torna su main
git push -u origin step3b      # pubblica il branch su GitHub (la prima volta)
git merge step3b               # (stando su main) unisce step3b in main
```

Ciclo completo di uno step:
```bash
git switch main && git pull --rebase       # parti da main aggiornato
git switch -c step3b                       # nuovo branch per lo step
# ... lavoro + commit ...
git push -u origin step3b                  # salva il branch su GitHub
# step verificato:
git switch main && git merge step3b && git push
# il branch step3b NON si cancella
```

---

## 8. Struttura del workspace

```
~/ros2_ws/src/                    (= ~/Desktop/RL26project/ sull'host)
├── ros2_iiwa/                    repo del corso, non modificato
├── ros2_fra2mo/                  repo del corso, non modificato
└── officina_project/             questo repository
    ├── officina_gazebo/          mondo officina.sdf, modelli (anche tool_suction, tool_drill,
    │                             texture lamiera), launch (world, spawn_robots, sim)
    ├── officina_description/     xacro iiwa+piedistallo, fra2mo+pianale+D435, DetachableJoint, controller
    └── officina_sim/             props_manager, generatore SDF lamiera, check tag ArUco,
                                  config (workpiece.yaml, props.yaml), launch (props, scene)
```

I pacchetti `iiwa_description` e `ros2_fra2mo` devono essere presenti nello stesso workspace: `colcon build --packages-up-to officina_sim` (o `officina_gazebo`) li compila automaticamente.
`officina_sim` dipende da `officina_gazebo` e non viceversa: per questo la scena completa è composta in `officina_sim/launch/scene.launch.py` invece di modificare `sim.launch.py`.

## 9. Nomi principali

| Tipo | Nome |
|---|---|
| Mondo | `officina` |
| Modelli | `iiwa`, `fra2mo`, `tool_suction`, `tool_drill`, `workpiece` |
| Topic camera fissa | `/overhead_camera/{image, depth_image, camera_info}` |
| Topic fra2mo | `/lidar`, `/cmd_vel`, `/model/fra2mo/odometry`, `/fra2mo/camera/{image, depth_image, camera_info}` |
| Topic DetachableJoint | `/iiwa/tool_suction/*`, `/iiwa/tool_drill/*`, `/tool_suction/workpiece/*`, `/fra2mo/clamp/*` (`attach`, `detach`) |
| Topic stato scena | `/officina/sim_ready` (`std_msgs/Bool`, latched) |
| Controller | `joint_state_broadcaster`, `iiwa_arm_trajectory_controller` |
| Action braccio | `/iiwa_arm_trajectory_controller/follow_joint_trajectory` |
| Frame | `world`, `link_7`, `tool0`, `overhead_camera_optical_frame`, `odom`, `base_footprint`, `deck_link`, `laser_frame` |
