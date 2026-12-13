# Officina robotica

Progetto finale del corso Robotics Lab 2026 (Prof. M. Selvaggio).

**Video della missione completa:** [Google Drive](https://drive.google.com/file/d/1YvBPOJj2os5Q6l1lEoA3gE8LikumVcRX/view?usp=sharing)

Un robot mobile fra2mo porta una lamiera dalla sua postazione alla cella di lavoro di un KUKA LBR iiwa 14. Nav2 lo guida fino all'ingresso della corsia, poi un docking visivo su un tag ArUco lo ferma sul punto di carico. Il braccio, controllato in coppia, prende la lamiera dal pianale e la appoggia sul banco. Una camera RGB-D fissa ne misura la posa senza marker; il braccio la riprende in quella posa e la rimette sul fra2mo, che torna alla postazione di partenza. Un orchestratore coordina il tutto con action ROS 2: ogni fase parte solo quando la precedente è finita.
Nella [prova con l'operatore](#prova-con-loperatore), tra le fasi 3 e 4 la missione aspetta che qualcuno sposti la lamiera sul banco: la camera la ritrova dove è stata lasciata.


![Pianta dell'officina](officina_navigation/maps/officina_topview.png)

*Pianta dell'officina nel frame `world` (12 × 8 m)*

## La missione

| # | Fase | Chi | Action |
|---|---|---|---|
| 1 | HOME (−5.0, −2.5) → ingresso corsia (2.9, −0.6) | fra2mo | `NavigateToPose` |
| 2 | docking sul tag fino al punto di carico (3.95, −0.6) | fra2mo | `Dock` |
| 3 | lamiera dal pianale alla zona A del banco (4.00, 0.70) | iiwa | `PickPlace` |
| 4 | posa della lamiera sul banco | camera fissa | `LocateWorkpiece` |
| 5 | lamiera dal banco, nella posa misurata, al pianale | iiwa | `PickPlace` |
| 6 | punto di carico → HOME | fra2mo | `NavigateToPose` |


## Architettura

```mermaid
flowchart LR
    orch["orchestrator"]
    nav["Nav2 + AMCL"]
    dock["visual_dock"]
    aruco["aruco_single"]
    loc["workpiece_locator"]
    pp["pick_place_server"]
    mg["move_group (Pilz)"]
    pd["pd_gravity_controller"]
    gz[("Gazebo: fra2mo, iiwa, lamiera")]

    orch -->|NavigateToPose| nav
    orch -->|Dock| dock
    orch -->|LocateWorkpiece| loc
    orch -->|PickPlace| pp
    orch -.->|"/initialpose"| nav
    gz -->|camera di bordo| aruco
    aruco -->|posa del tag| dock
    gz -->|camera fissa RGB-D| loc
    nav -->|"/cmd_vel"| gz
    dock -->|"/cmd_vel"| gz
    pp -->|MoveGroup| mg
    mg -->|FollowJointTrajectory| pd
    pd -->|coppie ai giunti| gz
    pp -.->|"attach / detach"| gz
```

| Action | Tipo | Server |
|---|---|---|
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | `bt_navigator` (Nav2) |
| `/dock` | `officina_interfaces/action/Dock` | `visual_dock` |
| `/locate_workpiece` | `officina_interfaces/action/LocateWorkpiece` | `workpiece_locator` |
| `/pick_place` | `officina_interfaces/action/PickPlace` | `pick_place_server` |
| `/pd_gravity_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `pd_gravity_controller` |

**Braccio.** Il controllo in coppia è un nodo mio, `pd_gravity_controller`: legge `/joint_states` e scrive le coppie su un `JointGroupEffortController` a 500 Hz con la legge che ho studiato al corso di FoR di Siciliano.

    τ = Kp (q_d − q) − Kd q̇ + g(q_d)

dove g(q) viene da KDL sull'URDF e tiene conto della lamiera quando è agganciata. Lo stesso nodo fa da server di `FollowJointTrajectory`, quindi MoveIt lo usa come un controller qualsiasi. Non ho usato il `JointTrajectoryController` in effort perché in Humble non ha un ingresso di coppia in feedforward e la gravità non si può compensare.

I moti sono pianificati con Pilz: PTP per i trasferimenti, LIN (traiettoria rettilinea in spazio cartesiano) negli ultimi 10 cm di presa e rilascio. Le configurazioni sopra i punti di presa vengono da una IK, accettata solo se resta vicina al seme: a ogni run il braccio passa per le stesse configurazioni.

La presa è un DetachableJoint di Gazebo tra `link_7` e la lamiera; un secondo giunto, il "morsetto", la tiene sul pianale durante la navigazione. I due non sono mai agganciati insieme.

**Robot mobile.** La mappa è stata costruita una volta con slam_toolbox ed esplorazione autonoma (explore_lite), poi spostata nel frame `world`. In missione AMCL localizza il robot su questa mappa fissa, così Nav2 e MoveIt usano le stesse coordinate. Rispetto alla configurazione del corso cambiano `robot_radius` (0.21 m, il pianale sporge dal corpo), `inflation_radius` (0.5 m) e AMCL, che aggiorna la stima ogni 5 cm o 3° e dà più peso al LiDAR (`z_hit` 0.9, `sigma_hit` 0.2, 120 raggi). Serve perché l'odometria del fra2mo sovrastima le rotazioni di circa l'11 %: con i parametri del corso AMCL arrivava all'ingresso della corsia con errori fino a 0.74 m e il tag poteva finire fuori dal campo della camera.

Il docking è un controllo visivo basato sulla posa (PBVS). `aruco_ros` stima la posa del tag id 10 (dizionario ArUco, lato 13.5 cm) nel frame `base_footprint`; `visual_dock` ne ricava gli errori rispetto al punto di carico, segue l'asse del tag e alla fine corregge l'orientamento sulla media di 15 misure. Se l'errore laterale resta sopra 10 mm arretra e riprova, al massimo due volte.

**Visione.** La lamiera non ha marker. Una camera RGB-D fissa, 1.84 m sopra il pavimento e rivolta verso il banco, ne misura la posa dopo il primo trasferimento. Per ogni goal `workpiece_locator` prende 5 coppie RGB e profondità con lo stesso timestamp e su ciascuna:

1. isola i pixel bianchi (min(R, G, B) > 230: la lamiera è a 254, il banco intorno a 200, il tappetino che ho messo verde è tra 100 e 165) e li ripulisce con apertura e chiusura morfologica per definire meglio i contorni;
2. tiene il contorno esterno con area e rapporto dei lati compatibili con una lamiera 0.30 × 0.20 m vista da quella distanza, e ne ricava centro e lato lungo con `minAreaRect`;
3. prende come Z la mediana della profondità dentro la sagoma, scartandola se si discosta più di 1.5 cm da quella attesa;
4. con le opportune formule de-proietta centro e lato lungo con la matrice intrinseca K letta da `camera_info` e porta i punti nel frame `world` con tf2.

Il risultato è la mediana sulle 5 coppie di x, y, z e yaw (modulo π, perché la lamiera è simmetrica). La profondità serve a de-proiettare il pixel, che da solo individua una direzione e non un punto, e fa da controllo di coerenza. Per avere più contrasto ho scelto il tappetino scuro del banco. Dettagli e prove in [docs/visione_5b.md](docs/visione_5b.md).

Prima della seconda presa l'orchestrator controlla che la posa misurata stia nella zona in cui il braccio può riprendere la lamiera: centro a 0.66–0.71 m dalla base, x tra 3.75 e 4.01 m, yaw tra −0.45 e +0.25 rad. Più vicino alla base la IK esce dalla tolleranza attorno al seme, più lontano ρ supera 0.6 (vedi [Controllore PD](#controllore-pd)), con yaw maggiori è il giunto a7 a uscirne, e verso +x il fondo della lamiera passerebbe sotto lo spigolo del banco durante il PTP verso HOME. Fuori dalla zona la missione si ferma con il braccio in HOME.

**Coordinamento.** `orchestrator` è client delle quattro action e manda ogni goal all'esito del precedente: nella missione non ci sono attese a tempo. Esito e durata di ogni fase finiscono in `logs/step5_mission.csv`.

## Struttura del repository

```
officina_project/
├── project_docker/          Dockerfile e script per immagine e container
├── officina_gazebo/         mondo officina.sdf, modelli, launch di mondo e spawn dei robot
├── officina_description/    xacro di iiwa (con piedistallo) e fra2mo (pianale, camera), controller
├── officina_sim/            lamiera, DetachableJoint, scena completa, planning scene della cella
├── officina_control/        controllore PD con compensazione di gravità, verifica dei guadagni
├── officina_moveit_config/  SRDF, controller per MoveIt (JTC o PD), launch di move_group
├── officina_manipulation/   libreria di moto (PTP, LIN, IK), server PickPlace
├── officina_interfaces/     Dock.action, PickPlace.action, LocateWorkpiece.action
├── officina_navigation/     mappe, Nav2 e AMCL, esplorazione, docking visivo
├── officina_vision/         visione markerless della lamiera (workpiece_locator)
├── officina_orchestrator/   orchestrator, mission.yaml, full_mission.launch.py
├── scripts/                 grafici offline
└── docs/                    comandi utili durante la missione, visione
```

## Installazione

### Sorgenti

Il container monta come `~/ros2_ws/src` la cartella che contiene il repository. Nella stessa cartella vanno le tre dipendenze esterne, che non fanno parte del repo:

| Cartella | Origine | A cosa serve |
|---|---|---|
| `ros2_iiwa` | repository del corso | modello e configurazioni MoveIt dell'iiwa |
| `ros2_fra2mo` | repository del corso (provato al commit `af2bf7b`) | modello del fra2mo, `slam.yaml` |
| `m-explore-ros2` | explore_lite, copia del Classwork 3 con `map_merge` escluso | solo per rifare la mappa |

I repository del corso non sono modificati: dove serviva un file diverso, il progetto ne ha una copia propria.

```bash
mkdir -p ~/RL26project && cd ~/RL26project
git clone -b step5-mission https://github.com/gianmarcoiovino/RL26_Project.git officina_project
git clone https://github.com/RoboticsLab2026/ros2_iiwa.git
git clone https://github.com/RoboticsLab2026/ros2_fra2mo.git
git clone --depth 1 https://github.com/gianmarcoiovino/ClassWork3.git /tmp/ClassWork3
cp -r /tmp/ClassWork3/m-explore-ros2 .
```

Il repo va clonato con il nome `officina_project`, perché i percorsi dei CSV lo usano. Il Classwork 3 va clonato fuori dalla cartella: contiene un'altra copia di `ros2_fra2mo` e colcon si fermerebbe per i pacchetti duplicati.

### Immagine Docker

```bash
cd ~/RL26project/officina_project/project_docker
./docker_build_image.sh project-img
```

L'immagine parte da `osrf/ros:humble-desktop` e aggiunge Gazebo Fortress con `ros_gz`, slam_toolbox, Nav2, aruco_ros, ros2_control con `ign_ros2_control` e MoveIt 2.

### Container

```bash
./docker_run_container.sh
```

Senza argomenti usa l'immagine `project-img`, chiama il container `project-img_cont`, monta `~/RL26project` in `~/ros2_ws/src` e abilita X11 per Gazebo e RViz. Il container parte con `--rm`: all'uscita si perdono `build/` e `install/`, mentre sorgenti e `logs/` restano sull'host. Per un altro terminale basta rilanciare lo stesso script (a container acceso apre una nuova shell) o usare `docker_connect.sh`.

### Build

Nel container:

```bash
cd ~/ros2_ws
colcon build --packages-up-to officina_orchestrator --symlink-install
source install/setup.bash
```

`officina_orchestrator` dipende da tutti gli altri pacchetti,

## Avvio della missione

```bash
ros2 launch officina_orchestrator full_mission.launch.py
```

Il launch include quelli dei singoli pacchetti e li avvia a eventi, senza ritardi fissi:

1. Gazebo con l'officina, l'iiwa in coppia e il fra2mo a HOME con la lamiera sul pianale;
2. a scena pronta (`/officina/sim_ready`): Nav2 con AMCL, `move_group`, gli ostacoli della cella nella planning scene, il docking, la visione e l'orchestrator;
3. caricata la planning scene, il server `/pick_place`.

L'orchestrator aspetta i quattro server e `bt_navigator` attivo, poi parte. A fine missione scrive `=== missione COMPLETATA in ... s simulati` e termina; il resto rimane acceso per i controlli e Ctrl+C chiude tutto. Ho deciso di spegnere per default alcuni tool che comunque si posso richiamare tramite terminale: RViz è spento per non rallentare la simulazione: su CPU (RTF 0.25–0.3) la missione dura circa 10 minuti reali.

Per una seconda missione senza riavviare, con il fra2mo di nuovo a HOME:

```bash
ros2 run officina_orchestrator orchestrator.py --ros-args --params-file \
  $(ros2 pkg prefix officina_orchestrator)/share/officina_orchestrator/config/mission.yaml \
  -p bench_pose:="[4.0, 0.7, 0.0]" -p iiwa_base_xy:="[4.0, 0.0]"
```

### Prova con l'operatore

Mostra che la visione non dipende da dove il braccio ha lasciato la lamiera. Con `wait_operator: true` l'orchestrator, dopo il rilascio sul banco, aspetta il messaggio `/officina/operator_done` prima di chiamare la camera. Non sa dove è stata messa la lamiera: lo scopre dalla misura.

```bash
sed 's/wait_operator: false/wait_operator: true/' \
  $(ros2 pkg prefix officina_orchestrator)/share/officina_orchestrator/config/mission.yaml > /tmp/mission_operatore.yaml
ros2 launch officina_orchestrator full_mission.launch.py mission_config:=/tmp/mission_operatore.yaml
```

In un altro terminale, dopo la riga `[operatore] in attesa`, si sposta la lamiera sul banco (x, y, yaw) e si manda l'evento:

```bash
operatore() { read qz qw < <(awk -v a=$3 'BEGIN{printf "%.6f %.6f\n", sin(a/2), cos(a/2)}')
  ign service -s /world/officina/set_pose --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean \
    --timeout 3000 --req "name: \"workpiece\", position: {x: $1, y: $2, z: 0.816}, orientation: {z: $qz, w: $qw}" \
  && sleep 1 && ros2 topic pub --once /officina/operator_done std_msgs/msg/Empty "{}"; }
operatore 3.85 0.684 -0.30
```

La posa scelta deve stare nella zona di ripresa descritta in [Architettura](#architettura); fuori dalla zona la missione si ferma prima della seconda presa.

### Seguire la missione

Da un altro terminale del container:

```bash
# camera del fra2mo con il tag rilevato
ros2 run rqt_image_view rqt_image_view /aruco_single/result

# camera fissa con la sagoma della lamiera (si aggiorna a ogni misura)
ros2 run rqt_image_view rqt_image_view /workpiece_locator/debug

# RViz di Nav2: mappa, costmap, percorso (pesante su CPU)
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix officina_navigation)/share/officina_navigation/rviz/navigation.rviz --ros-args -p use_sim_time:=true

# log di un nodo in diretta: orchestrator, visual_dock, workpiece_locator, pick_place_server...
logs() { ros2 topic echo /rosout | grep --line-buffered -A1 "name: $1" | grep --line-buffered "msg:"; }
logs orchestrator

# una riga per fase, quando la fase finisce
tail -f ~/ros2_ws/src/officina_project/logs/step5_mission.csv

# posa stimata da AMCL e posa vera in Gazebo
timeout 5 ros2 run tf2_ros tf2_echo map base_footprint 2>/dev/null | grep -m1 -A2 Translation
ign model -m fra2mo -p | grep -A2 XYZ
ign model -m workpiece -p | grep -A2 XYZ      # z 0.315 sul pianale, 0.815 sul banco

# grafo dei nodi, a missione in corso
rqt_graph
```

Altri comandi (stato delle action, CSV dei singoli server, log del controllore) in [docs/comandi_missione.md](docs/comandi_missione.md).

## Lanci separati

Ogni parte si può avviare da sola. Il braccio usa il `JointTrajectoryController` in posizione se non si passa `command_interface:=effort` a scena, MoveIt e server.

| Launch | Cosa avvia |
|---|---|
| `officina_sim scene.launch.py` | Gazebo, iiwa, fra2mo, lamiera. Argomenti: `command_interface`, `workpiece_location` (`fra2mo` o `bench`), `fra2mo_x`, `fra2mo_y`, `fra2mo_yaw` |
| `officina_moveit_config moveit.launch.py` | `move_group` con Pilz e OMPL, RViz (`start_rviz:=false` per spegnerla) |
| `officina_manipulation pick_place_server.launch.py` | server `/pick_place` |
| `officina_vision vision.launch.py` | server `/locate_workpiece` (camera fissa) |
| `officina_navigation navigation.launch.py` | map_server, AMCL, Nav2, TF statico `world → map` |
| `officina_navigation docking.launch.py` | `aruco_single` e server `/dock` |
| `officina_navigation explore.launch.py` | slam_toolbox, Nav2 ed explore_lite per rifare la mappa ([istruzioni](officina_navigation/maps/README.md)) |
| `officina_manipulation pick_place_test.launch.py` | collaudo del pick & place senza action |

Solo la visione, con la lamiera sul banco:

```bash
ros2 launch officina_sim scene.launch.py workpiece_location:=bench command_interface:=effort
ros2 launch officina_vision vision.launch.py
ros2 action send_goal /locate_workpiece officina_interfaces/action/LocateWorkpiece "{label: prova}"
# sposta e ruota la lamiera (yaw −0.30 rad), poi ripeti il goal
ign service -s /world/officina/set_pose --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean \
  --timeout 3000 --req 'name: "workpiece", position: {x: 3.85, y: 0.684, z: 0.816}, orientation: {z: -0.1494, w: 0.9888}'
```

Solo il braccio, con il fra2mo già fermo sul punto di carico (un comando per terminale, ognuno dopo che il precedente è pronto):

```bash
ros2 launch officina_sim scene.launch.py fra2mo_x:=3.95 fra2mo_y:=-0.6 command_interface:=effort
ros2 launch officina_moveit_config moveit.launch.py command_interface:=effort start_rviz:=false
ros2 run officina_sim cell_scene --ros-args --params-file \
  $(ros2 pkg prefix officina_sim)/share/officina_sim/config/cell_scene.yaml -p use_sim_time:=true
ros2 launch officina_manipulation pick_place_server.launch.py command_interface:=effort
ros2 action send_goal /pick_place officina_interfaces/action/PickPlace \
  "{from_station: fra2mo, from_x: 3.95, from_y: -0.60, from_yaw: 0.0,
    to_station: bench, to_x: 4.00, to_y: 0.70, to_yaw: 0.0}" --feedback
```

Solo il fra2mo:

```bash
ros2 launch officina_sim scene.launch.py
ros2 launch officina_navigation navigation.launch.py
ros2 launch officina_navigation docking.launch.py
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 2.9, y: -0.6}, orientation: {w: 1.0}}}}"
ros2 action send_goal /dock officina_interfaces/action/Dock "{label: prova}" --feedback
```

Il Dock non aggiorna AMCL: prima di un altro goal Nav2 la posa restituita dal Dock va pubblicata su `/initialpose`, come fa l'orchestrator. Se si riavvia Gazebo vanno riavviati anche gli altri launch, perché il tempo simulato riparte da zero e i nodi perdono le trasformate.

## Risultati

Misure in simulazione su CPU. I tempi sono in secondi simulati, gli errori sono calcolati rispetto alla posa vera letta da Gazebo (`ign model`). I CSV di ogni prova sono in `logs/`.

### Missione completa

Due run di collaudo con `full_mission.launch.py`:

| Fase | Missione [s] | Prova con l'operatore [s] |
|---|---:|---:|
| Nav2, HOME → ingresso corsia | 26.1 | 26.6 |
| docking visivo | 42.3 | 40.8 |
| PickPlace, pianale → banco | 28.0 | 28.0 |
| attesa dell'operatore | | 7.1 |
| visione | 1.2 | 1.1 |
| PickPlace, banco → pianale | 28.0 | 28.0 |
| Nav2, punto di carico → HOME | 35.4 | 33.6 |
| **totale** | **160.9** | **165.2** |

Nella prova con l'operatore la lamiera è stata spostata in (3.85, 0.684) e ruotata di −17° dopo il rilascio sul banco. La camera l'ha misurata con un errore di +0.9 / +0.9 mm e −0.001°, il braccio l'ha ripresa da lì e il fra2mo l'ha riportata a HOME, sul pianale a circa 2 mm dal centro e di nuovo allineata al robot.

### Precisione

| Misura | Risultato |
|---|---|
| Docking, 7 prove con partenze fino a 0.65 m e 18° fuori asse | 7/7 riuscite, errore finale ≤ 4.6 mm e ≤ 0.43° |
| Errore di AMCL all'ingresso corsia | 0.35–0.74 m con i parametri del corso, 0.03–0.07 m con quelli nuovi |
| Visione, 7 misure (5 da terminale, 2 in missione) | ≤ 1.4 mm in x e y, ≤ 0.3° in yaw |
| Flangia a fine tratto LIN | ≤ 0.04 mm dalla posa richiesta |
| Lamiera sul pianale a fine missione | circa 2 mm dal centro del pianale |
| fra2mo a HOME a fine missione | 5–9 cm (tolleranza del goal Nav2: 10 cm) |

### Visione

Misure da terminale con la lamiera spostata sul banco:

| Posa vera (x, y), yaw | Errore x | Errore y | Errore yaw |
|---|---:|---:|---:|
| (4.000, 0.700), 0° | +0.88 mm | +0.77 mm | +0.006° |
| (3.850, 0.684), −17.2° | +0.92 mm | +0.91 mm | −0.001° |
| (3.900, 0.693), +14.3° | +0.91 mm | +0.91 mm | −0.001° |
| (3.800, 0.671), 0° | +1.42 mm | +0.76 mm | 0.000° |
| (4.200, 0.850), +68.8° | +0.89 mm | +0.92 mm | −0.005° |

L'errore in z è al massimo 0.05 mm e ogni misura richiede circa 0.3 s (5 coppie di immagini a 15 Hz). Con la lamiera fuori dal campo della camera l'action termina con `lamiera non trovata`.

Lo scarto quasi costante di +0.9 mm vale mezzo pixel (1.82 mm/px sulla lamiera). Gazebo pubblica il centro ottico a cx = W/2 = 320, mentre con i centri dei pixel sulle coordinate intere, come in OpenCV, cadrebbe a 319.5. Si correggerebbe aggiungendo 0.5 alle coordinate del pixel; per la presa non serve.

### Controllore PD

Guadagni (giunti a1…a7):

    Kp = [1600, 2000, 240, 1100, 95, 54, 26]
    Kd = [83, 100, 17, 36, 3.4, 2.2, 0.9]

Sono stati tarati con gradini di 0.1 rad su un giunto alla volta, imponendo margine di fase ≥ 45° con il ritardo dell'anello (un ciclo, 3 ms equivalenti) e ρ = T·λmax(M(q)⁻¹Kd) ≤ 0.6 per stare lontani dall'instabilità del controllo a tempo discreto. Tutti i 14 gradini rispettano le specifiche: sovraelongazione massima 3.5 %, assestamento entro 0.28 s, coppie entro il 72 % dei limiti dell'URDF.

Lo stesso pick & place eseguito in posizione e in coppia passa per configurazioni identiche (13/13 moti); l'errore a fine LIN sale da 0.000 a 0.002–0.006 mm. In missione, con i PTP al 40 % della velocità massima, l'errore di inseguimento più grande è 0.027 rad sul giunto a1.

## Limiti e note

- La lamiera si riprende solo nella zona descritta in [Architettura](#architettura).
- Non ci sono nuovi tentativi: se una fase fallisce (per esempio il Dock con `tag mai visto`) la missione si ferma e nel CSV compare `STOP`.
- Con il braccio quasi disteso (a2 ≈ −0.17 rad) ρ arriva a 1.98 e il PD oscilla. Tutte le pose della missione sono a braccio piegato, con ρ ≤ 0.6.
- nessuna GPU nel container.

## Storia dello sviluppo

Ogni step ha un branch che parte dal precedente, senza merge. la versione completa è su `step5-mission`.

| Branch | Contenuto |
|---|---|
| `new_main` | mondo, robot, lamiera e DetachableJoint (Step 2–3b) |
| `step4-moveit` | MoveIt 2 e Pilz, controllore PD in coppia, IK ripetibile |
| `step4b-nav2` | mappa, AMCL e Nav2, docking visivo |
| `step5-mission` | action `Dock`, `PickPlace` e `LocateWorkpiece`, orchestrator, visione markerless, missione con un solo launch |
