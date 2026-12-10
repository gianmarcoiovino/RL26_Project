# Mappe dell'officina (Step 4b)

| File | Frame | Contenuto |
|---|---|---|
| `officina_slam.pgm`, `officina_slam.yaml` | SLAM: origine nella posa iniziale del fra2mo (HOME = −5.0, −2.5, yaw 0 in `world`) | mappa grezza di slam_toolbox + explore_lite (`explore.launch.py`), salvata con `map_saver_cli`; non si modifica |

Per rifarla (scena avviata, fra2mo fermo in HOME):
```bash
ros2 launch officina_navigation explore.launch.py
# a fine esplorazione, con lo SLAM ancora attivo, da questa cartella:
ros2 run nav2_map_server map_saver_cli -f officina_slam --ros-args -p use_sim_time:=true
```

| `officina.yaml` | `world` (= `map` in navigazione, `navigation.launch.py`) | stessa immagine `officina_slam.pgm`, `origin` traslata di HOME: [−1.02, −1.54] → [−6.02, −4.04] (Step 4b.2) |
