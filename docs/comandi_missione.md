# Comandi utili durante la missione (Step 5.3)

In ogni terminale nuovo: `cd ~/ros2_ws && source install/setup.bash`. Le funzioni shell (`logs`, `pose`) valgono solo nel terminale dove si definiscono e si perdono al riavvio del container.

## Risultato del 5.3 (11/12, run `20261211_180652`)

Missione completa con un comando, **162.6 s simulati** (5.2, 7 terminali: 164.5 e 163.4 s), partita a t = 8.2 s simulati (server e `bt_navigator` pronti a eventi).

| Fase | Inizio [s] | Durata [s] |
|---|---|---|
| nav_ingresso | 8.2 | 26.1 |
| dock | 34.3 | 42.0 |
| pick_fra2mo_bench | 76.3 | 28.0 |
| attesa | 104.3 | 5.0 |
| pick_bench_fra2mo | 109.3 | 28.0 |
| nav_home | 137.3 | 33.6 |
| **totale** | 8.2 | **162.6** |

Dock: partenza vera (2.795, −0.598), yaw +10.3°; errore vero **−1.72 / +3.14 mm, −0.32°**; errore della posa stimata dal tag −0.18 / −1.62 mm; 1 ritentativo, 40.2 s.

## Comandi

```bash
# Lancio (un solo terminale: tutti i processi, righe con prefisso [nome-N])
ros2 launch officina_orchestrator full_mission.launch.py

# --- Finestre da aprire a mano
ros2 run rqt_image_view rqt_image_view /aruco_single/result      # camera del fra2mo con il tag disegnato
ros2 run rqt_image_view rqt_image_view /fra2mo/camera/image       # camera del fra2mo senza annotazioni
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix officina_navigation)/share/officina_navigation/rviz/navigation.rviz --ros-args -p use_sim_time:=true   # RViz di Nav2 (lenta: CPU)
rqt_graph                                                          # grafo dei nodi: farlo a missione in corso

# --- Seguire la missione
logs() { ros2 topic echo /rosout | grep --line-buffered -A1 "name: $1" | grep --line-buffered "msg:"; }   # log in diretta di un nodo
logs orchestrator                     # fasi, goal inviati, esiti
logs visual_dock                      # docking (APPROACH, ritentativi, errori)
logs pick_place_server                # fasi del braccio
tail -f ~/ros2_ws/src/officina_project/logs/step5_mission.csv      # una riga per fase quando finisce

# --- Posa e localizzazione del fra2mo
pose() { timeout 5 ros2 run tf2_ros tf2_echo map base_footprint 2>/dev/null | grep -m1 -A2 Translation
         ign model -m fra2mo -p | grep -A2 XYZ; }
pose                                   # stima AMCL vs posa vera
ign model -m workpiece -p | grep -A2 XYZ                           # lamiera: sul pianale z 0.315, sul banco 0.815

# --- Stato dei nodi e delle action
ros2 node list | sort                                              # /orchestrator sparisce a fine missione
ros2 lifecycle get /bt_navigator                                   # active [3]
ros2 action info /dock; ros2 action info /pick_place; ros2 action info /navigate_to_pose   # client (orchestrator) e server
ros2 param get /orchestrator bench_pose                            # [4.0, 0.7, 0.0] da workpiece.yaml

# --- Risultati per fase (CSV dei server)
cat ~/ros2_ws/src/officina_project/logs/step5_mission.csv | tail -7  # righe dell'ultimo run
tail -1 ~/ros2_ws/src/officina_project/logs/step4c_docking.csv     # docking: errore vero vs ign model
tail -12 ~/ros2_ws/src/officina_project/logs/step5_pick_place.csv  # moti dei due PickPlace (LIN, PTP)
grep -h "goal SUCCEEDED\|goal ABORTED" ~/.ros/log/pd_gravity_controller_*.log | tail -6   # PD: esito e inseguimento

# --- Carico
# RTF in basso a destra nella finestra di Gazebo

# --- Seconda missione senza riavviare (fra2mo di nuovo a HOME)
ros2 run officina_orchestrator orchestrator.py --ros-args --params-file \
  $(ros2 pkg prefix officina_orchestrator)/share/officina_orchestrator/config/mission.yaml \
  -p bench_pose:="[4.0, 0.7, 0.0]"
```
