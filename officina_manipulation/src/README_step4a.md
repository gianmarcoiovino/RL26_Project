## Step 4a — braccio: MoveIt 2, Pilz, controllo in coppia

### Cosa è stato fatto
- **MoveIt 2** per l'iiwa (`officina_moveit_config`): SRDF nostro (piedistallo, pose `home`/`observe`), yaml del corso riusati senza copia, planning scene letta dagli SDF del mondo (`cell_scene`), config RViz con il display MotionPlanning.
- **Pick & place sul banco** (`officina_manipulation/pick_place_test`): presa diretta della lamiera con la flangia (DetachableJoint `link_7 → workpiece`), **Pilz PTP** per i trasferimenti e **Pilz LIN** per gli ultimi 10 cm, pose assolute in `world`.
- **IK ripetibile** (`ArmMotion::ikNear`): seme = configurazione di riferimento ruotata verso il target; la soluzione è sempre la stessa (o un errore esplicito), quindi ogni run fa gli stessi moti.
- **Controllo in coppia** (`officina_control`): nodo C++ `pd_gravity_controller`, **PD con compensazione di gravità** τ = Kp·(q_d − q) − Kd·q̇ + g(q_d), con g(q) calcolata con **KDL** dallo stesso URDF di Gazebo; coppie su `effort_controllers/JointGroupEffortController`.
- **Taratura** dei guadagni con gradini da 0.1 rad (14/14) e vincoli di progetto: Kp_i > α_i, ζ ≥ 0.7, margine di fase ≥ 45° con il ritardo misurato dell'anello, ρ = T·λmax(B⁻¹Kd) ≤ 0.6 per l'anello di velocità accoppiato.
- **Il PD è server dell'action `FollowJointTrajectory`** (`/pd_gravity_controller/follow_joint_trajectory`), come il JointTrajectoryController: MoveIt lo usa senza modifiche. Riferimento con cubica di Hermite tra i punti di MoveIt; goal riuscito quando la traiettoria è finita e l'errore è sotto 0.005 rad.

### Lancio (4 terminali, `source install/setup.bash` in ognuno)
Default `position` (baseline con il JTC); per il controllo in coppia aggiungere `command_interface:=effort` a T1, T2 e T4.
```bash
ros2 launch officina_sim scene.launch.py workpiece_location:=bench command_interface:=effort       # T1: attendi "scena pronta"
ros2 launch officina_moveit_config moveit.launch.py command_interface:=effort                       # T2: "You can start planning now!"
ros2 run officina_sim cell_scene --ros-args --params-file $(ros2 pkg prefix officina_sim)/share/officina_sim/config/cell_scene.yaml -p use_sim_time:=true   # T3
ros2 launch officina_manipulation pick_place_test.launch.py command_interface:=effort                # T4
```
Strumenti in effort:
```bash
ros2 run officina_control gravity_check --ros-args --params-file $(ros2 pkg prefix officina_control)/share/officina_control/config/gravity_check.yaml   # g, alfa, tabella guadagni, rho
ros2 run officina_control pd_step_test.py --ros-args --params-file $(ros2 pkg prefix officina_control)/share/officina_control/config/pd_step_test.yaml -p label:=<nome>   # gradini
ros2 action list -t | grep follow_joint                     # /pd_gravity_controller/follow_joint_trajectory
grep -h "goal SUCCEEDED" ~/.ros/log/pd_gravity_controller_*.log | tail -13   # errore di inseguimento per moto
```

### Risultati (`pick_place_test`, 13 moti)
| | position (JTC) | effort (PD + g) |
|---|---|---|
| moti riusciti | 13/13 | 13/13 |
| errore finale LIN | 0.000 mm | 0.002–0.006 mm |
| errore finale PTP | 0.000° | 0.001–0.004° |
| errore di inseguimento max durante il moto | — | 0.014 rad (a1, PTP) |
| configurazioni di giunto | identiche nei due run (IK ripetibile) | |

Limite noto: col braccio teso (a2 vicino a 0) l'anello del PD diventa instabile (ρ ≈ 2): le pose di lavoro sono col braccio piegato (ρ ≤ 0.6).

CSV in `logs/` (non versionati): `step4a5b_pick_place.csv` (colonna `interface`), `step4a6_tuning.csv`; grafico dei gradini `logs/step4a6_step_response.png` (`scripts/plot_step_response.py`).
