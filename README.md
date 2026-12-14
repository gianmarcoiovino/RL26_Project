# Robotic workshop

Final project for the Robotics Lab 2026 course (Prof. M. Selvaggio).

**Video of the complete mission:** [Google Drive](https://drive.google.com/file/d/1YvBPOJj2os5Q6l1lEoA3gE8LikumVcRX/view?usp=sharing)

A fra2mo mobile robot carries a metal sheet from its station to the work cell of a KUKA iiwa. Nav2 guides fra2mo to the entrance of the aisle, then visual docking on an ArUco tag stops it at the loading point. The arm, under torque control, takes the sheet from the deck and lays it on the workbench. A fixed RGB-D camera measures its pose without markers; the arm picks it up again in that pose and puts it back on the fra2mo, which returns to its starting station. An orchestrator coordinates everything with ROS 2 actions: each phase starts only when the previous one has finished.
In the [operator test](#operator-test), between phases 3 and 4 the mission waits for someone to move the sheet on the workbench: the camera finds it wherever it was left.


![Workshop floor plan](officina_navigation/maps/officina_topview.png)

*Workshop floor plan in the `world` frame (12 × 8 m)*

## The mission

| # | Phase | Who | Action |
|---|---|---|---|
| 1 | HOME (−5.0, −2.5) → aisle entrance (2.9, −0.6) | fra2mo | `NavigateToPose` |
| 2 | docking on the tag up to the loading point (3.95, −0.6) | fra2mo | `Dock` |
| 3 | sheet from the deck to zone A of the workbench (4.00, 0.70) | iiwa | `PickPlace` |
| 4 | pose of the sheet on the workbench | fixed camera | `LocateWorkpiece` |
| 5 | sheet from the workbench, in the measured pose, to the deck | iiwa | `PickPlace` |
| 6 | loading point → HOME | fra2mo | `NavigateToPose` |



**Arm.** The torque control is my own node, `pd_gravity_controller`, with the control law I studied in Siciliano's FoR course.

    τ = Kp (q_d − q) − Kd q̇ + g(q_d)

where g(q) comes from KDL on the URDF and accounts for the sheet only when it is attached.

The grasp is a Gazebo DetachableJoint between `link_7` and the sheet; a second joint, the "clamp", holds it on the deck during navigation.

**Mobile robot.** The map was built once with slam_toolbox and autonomous exploration (explore_lite), then moved into the `world` frame. Compared with the course configuration, `robot_radius` (0.21 m, the deck sticks out beyond the body), `inflation_radius` (0.5 m) and AMCL were changed: `z_hit` 0.9, `sigma_hit` 0.2, 120 beams. This is needed because with the course parameters AMCL reached the aisle entrance with errors of up to 0.74 m and the tag could end up outside the camera's field of view.

Docking is a pose-based visual servoing (PBVS) controller. `aruco_ros` estimates the pose of tag id 10 (ArUco dictionary, 13.5 cm side) in the `base_footprint` frame; the robot follows the tag's axis and at the end corrects its orientation using the average of 15 measurements. If the lateral error stays above 10 mm, it backs up and tries again, at most twice.

**Vision.** The sheet has no markers. A fixed RGB-D camera, 1.84 m above the floor and facing the workbench, measures its pose after the first transfer. For each goal, `workpiece_locator` takes 5 RGB and depth pairs with the same timestamp, averages them, and on each one:

1. isolates the white pixels (min(R, G, B) > 230: the sheet is at 254, the workbench around 200, the mat, which I made green, between 100 and 165) and cleans them up with morphological opening and closing to better define the contours;
2. keeps the outer contour whose area and side ratio are compatible with a 0.30 × 0.20 m sheet seen from that distance, and derives its centre and long side with `minAreaRect`;
3. with the appropriate formulas, back-projects the centre and long side using the intrinsic matrix K read from `camera_info` and brings the points into the `world` frame with tf2.

To get more contrast I chose a dark mat for the workbench. Details and tests in [docs/visione_5b.md](docs/visione_5b.md).

Following tests, before the second grasp the orchestrator checks that the measured pose lies within the zone where the arm can pick the sheet up again: closer to the base the IK falls outside the tolerance around the seed, farther away ρ exceeds 0.6 (see [PD controller](#pd-controller)), with larger yaw angles it is joint a7 that goes out of range, and towards +x the bottom of the sheet would pass under the edge of the workbench during the PTP move to HOME. Outside the zone the mission stops with the arm at HOME.

**Coordination.** `orchestrator` is a client of the four actions and sends each goal upon the result of the previous one: there are no timed waits in the mission.

## Repository structure

```
officina_project/
├── project_docker/          Dockerfile and scripts for image and container
├── officina_gazebo/         officina.sdf world, models, world and robot spawn launch files
├── officina_description/    xacro of iiwa (with pedestal) and fra2mo (deck, camera), controllers
├── officina_sim/            sheet, DetachableJoint, complete scene, cell planning scene
├── officina_control/        PD controller with gravity compensation, gain verification
├── officina_moveit_config/  SRDF, controllers for MoveIt (JTC or PD), move_group launch
├── officina_manipulation/   motion library (PTP, LIN, IK), PickPlace server
├── officina_interfaces/     Dock.action, PickPlace.action, LocateWorkpiece.action
├── officina_navigation/     maps, Nav2 and AMCL, exploration, visual docking
├── officina_vision/         markerless vision of the sheet (workpiece_locator)
├── officina_orchestrator/   orchestrator, mission.yaml, full_mission.launch.py
├── scripts/                 offline plots
└── docs/                    useful commands during the mission, vision
```

## Installation

### Sources

The container mounts the folder that contains the repository as `~/ros2_ws/src`. The three external dependencies, which are not part of my repo, go in the same folder:

| Folder | Origin | Purpose |
|---|---|---|
| `ros2_iiwa` | course repository | iiwa model and MoveIt configurations |
| `ros2_fra2mo` | course repository (tested at commit `af2bf7b`) | fra2mo model, `slam.yaml` |
| `m-explore-ros2` | explore_lite, copy from Classwork 3 with `map_merge` excluded | only to rebuild the map |

The course repositories were not modified: where a different file was needed, the project has its own copy.

```bash
mkdir -p ~/RL26project && cd ~/RL26project
git clone -b step5-mission https://github.com/gianmarcoiovino/RL26_Project.git officina_project
git clone https://github.com/RoboticsLab2026/ros2_iiwa.git
git clone https://github.com/RoboticsLab2026/ros2_fra2mo.git
git clone --depth 1 https://github.com/gianmarcoiovino/ClassWork3.git /tmp/ClassWork3
cp -r /tmp/ClassWork3/m-explore-ros2 .
```

The repo must be cloned with the name `officina_project`. Classwork 3 must be cloned outside the folder: it contains another copy of `ros2_fra2mo` and colcon would stop because of the duplicate packages.

### Docker image

```bash
cd ~/RL26project/officina_project/project_docker
./docker_build_image.sh project-img
```

The image starts from `osrf/ros:humble-desktop` and adds Gazebo Fortress with `ros_gz`, slam_toolbox, Nav2, aruco_ros, ros2_control with `ign_ros2_control` and MoveIt 2.

### Container

```bash
./docker_run_container.sh
```

Without arguments it uses the `project-img` image. For another terminal, just run the same script again (with the container running it opens a new shell) or use `docker_connect.sh`.

### Build

Inside the container:

```bash
cd ~/ros2_ws
colcon build --packages-up-to officina_orchestrator --symlink-install
source install/setup.bash
```


## Running the mission

```bash
ros2 launch officina_orchestrator full_mission.launch.py
```

The launch file includes those of the individual packages and starts them on events, without fixed delays:

The orchestrator waits for the four servers and for `bt_navigator` to be active, then starts. At the end of the mission it prints `=== missione COMPLETATA in ... s simulati` and terminates; Ctrl+C closes everything. I decided to turn off by default some tools, which can still be started from the terminal: RViz is off so as not to slow down the simulation: on CPU (RTF 0.25–0.3) the mission takes about 10 minutes.

For a second mission without restarting, with the fra2mo back at HOME:

```bash
ros2 run officina_orchestrator orchestrator.py --ros-args --params-file \
  $(ros2 pkg prefix officina_orchestrator)/share/officina_orchestrator/config/mission.yaml \
  -p bench_pose:="[4.0, 0.7, 0.0]" -p iiwa_base_xy:="[4.0, 0.0]"
```

### Operator test

Shows that the vision does not depend on where the arm left the sheet. With `wait_operator: true` the orchestrator, after releasing the sheet on the workbench, waits for the `/officina/operator_done` message before calling the camera. It does not know where the sheet was placed: it finds out from the measurement.

```bash
sed 's/wait_operator: false/wait_operator: true/' \
  $(ros2 pkg prefix officina_orchestrator)/share/officina_orchestrator/config/mission.yaml > /tmp/mission_operatore.yaml
ros2 launch officina_orchestrator full_mission.launch.py mission_config:=/tmp/mission_operatore.yaml
```

In another terminal, after the line `[operatore] in attesa`, move the sheet on the workbench (x, y, yaw) and send the event:

```bash
operatore() { read qz qw < <(awk -v a=$3 'BEGIN{printf "%.6f %.6f\n", sin(a/2), cos(a/2)}')
  ign service -s /world/officina/set_pose --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean \
    --timeout 3000 --req "name: \"workpiece\", position: {x: $1, y: $2, z: 0.816}, orientation: {z: $qz, w: $qw}" \
  && sleep 1 && ros2 topic pub --once /officina/operator_done std_msgs/msg/Empty "{}"; }
operatore 3.85 0.684 -0.30
```

The chosen pose must lie within the pick-up zone described in [Architecture](#architecture); outside the zone the mission stops before the second grasp.

### Following the mission

From another terminal in the container:

```bash
# fra2mo camera with the detected tag
ros2 run rqt_image_view rqt_image_view /aruco_single/result

# fixed camera with the outline of the sheet (updated at every measurement)
ros2 run rqt_image_view rqt_image_view /workpiece_locator/debug

# Nav2 RViz: map, costmap, path (heavy on CPU)
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix officina_navigation)/share/officina_navigation/rviz/navigation.rviz --ros-args -p use_sim_time:=true

# live log of a node: orchestrator, visual_dock, workpiece_locator, pick_place_server...
logs() { ros2 topic echo /rosout | grep --line-buffered -A1 "name: $1" | grep --line-buffered "msg:"; }
logs orchestrator

# one line per phase, when the phase ends
tail -f ~/ros2_ws/src/officina_project/logs/step5_mission.csv

# pose estimated by AMCL and true pose in Gazebo
timeout 5 ros2 run tf2_ros tf2_echo map base_footprint 2>/dev/null | grep -m1 -A2 Translation
ign model -m fra2mo -p | grep -A2 XYZ
ign model -m workpiece -p | grep -A2 XYZ      # z 0.315 on the deck, 0.815 on the workbench

# node graph, while the mission is running
rqt_graph
```

More commands (action status, CSV files of the individual servers, controller log) in [docs/comandi_missione.md](docs/comandi_missione.md).

## Separate launches

Each part can be started on its own. The arm uses the position `JointTrajectoryController` by default unless `command_interface:=effort` is passed to the scene, MoveIt and server.

| Launch | What it starts |
|---|---|
| `officina_sim scene.launch.py` | Gazebo, iiwa, fra2mo, sheet. Arguments: `command_interface`, `workpiece_location` (`fra2mo` or `bench`), `fra2mo_x`, `fra2mo_y`, `fra2mo_yaw` |
| `officina_moveit_config moveit.launch.py` | `move_group` with Pilz and OMPL, RViz (`start_rviz:=false` to turn it off) |
| `officina_manipulation pick_place_server.launch.py` | `/pick_place` server |
| `officina_vision vision.launch.py` | `/locate_workpiece` server (fixed camera) |
| `officina_navigation navigation.launch.py` | map_server, AMCL, Nav2, static TF `world → map` |
| `officina_navigation docking.launch.py` | `aruco_single` and `/dock` server |
| `officina_navigation explore.launch.py` | slam_toolbox, Nav2 and explore_lite to rebuild the map ([instructions](officina_navigation/maps/README.md)) |
| `officina_manipulation pick_place_test.launch.py` | pick & place test without actions |


## Results

Measurements in simulation on CPU. Times are in simulated seconds; errors are computed against the true pose read from Gazebo (`ign model`).

### Complete mission

Two test runs with `full_mission.launch.py`:

| Phase | Mission [s] | Operator test [s] |
|---|---:|---:|
| Nav2, HOME → aisle entrance | 26.1 | 26.6 |
| visual docking | 42.3 | 40.8 |
| PickPlace, deck → workbench | 28.0 | 28.0 |
| waiting for the operator | | 7.1 |
| vision | 1.2 | 1.1 |
| PickPlace, workbench → deck | 28.0 | 28.0 |
| Nav2, loading point → HOME | 35.4 | 33.6 |
| **total** | **160.9** | **165.2** |

In the operator test the sheet was moved to (3.85, 0.684) and rotated by −17° after being released on the workbench. The camera measured it with an error of +0.9 / +0.9 mm and −0.001°, the arm picked it up from there and the fra2mo brought it back to HOME, on the deck about 2 mm from the centre and aligned with the robot again.

### Accuracy

| Measurement | Result |
|---|---|
| Docking, 7 trials with starts up to 0.65 m and 18° off-axis | 7/7 successful, final error ≤ 4.6 mm and ≤ 0.43° |
| AMCL error at the aisle entrance | 0.35–0.74 m with the course parameters, 0.03–0.07 m with the new ones |
| Vision, 7 measurements (5 from terminal, 2 in mission) | ≤ 1.4 mm in x and y, ≤ 0.3° in yaw |
| Flange at the end of a LIN segment | ≤ 0.04 mm from the requested pose |
| Sheet on the deck at the end of the mission | about 2 mm from the centre of the deck |
| fra2mo at HOME at the end of the mission | 5–9 cm (Nav2 goal tolerance: 10 cm) |

### Vision

Measurements from the terminal with the sheet moved on the workbench:

| True pose (x, y), yaw | x error | y error | yaw error |
|---|---:|---:|---:|
| (4.000, 0.700), 0° | +0.88 mm | +0.77 mm | +0.006° |
| (3.850, 0.684), −17.2° | +0.92 mm | +0.91 mm | −0.001° |
| (3.900, 0.693), +14.3° | +0.91 mm | +0.91 mm | −0.001° |
| (3.800, 0.671), 0° | +1.42 mm | +0.76 mm | 0.000° |
| (4.200, 0.850), +68.8° | +0.89 mm | +0.92 mm | −0.005° |

The error in z is at most 0.05 mm and each measurement takes about 0.3 s (5 image pairs at 15 Hz). With the sheet outside the camera's field of view, the action ends with `lamiera non trovata`.

The almost constant offset of +0.9 mm is half a pixel (1.82 mm/px on the sheet). Gazebo publishes the optical centre at cx = W/2 = 320, whereas with pixel centres at integer coordinates, as in OpenCV, it would fall at 319.5. It could be corrected by adding 0.5 to the pixel coordinates; it is not needed for grasping.

### PD controller

Gains (joints a1…a7):

    Kp = [1600, 2000, 240, 1100, 95, 54, 26]
    Kd = [83, 100, 17, 36, 3.4, 2.2, 0.9]

They were tuned with 0.1 rad steps on one joint at a time, requiring a phase margin ≥ 45° with the loop delay (one cycle, 3 ms equivalent) and ρ = T·λmax(M(q)⁻¹Kd) ≤ 0.6 to stay away from the instability of discrete-time control. All 14 steps meet the specifications: maximum overshoot 3.5 %, settling within 0.28 s, torques within 72 % of the URDF limits.

## Limitations and notes

- The sheet can only be picked up again within the zone described in [Architecture](#architecture).
- There are no retries: if a phase fails (for example Dock with `tag mai visto`) the mission stops and `STOP` appears in the CSV.
- With the arm almost fully extended (a2 ≈ −0.17 rad) ρ reaches 1.98 and the PD oscillates. All mission poses have the arm bent, with ρ ≤ 0.6.
- no GPU in the container.

## Development history

Each step has a branch that starts from the previous one, without merges. The complete version is on `step5-mission`.

| Branch | Content |
|---|---|
| `new_main` | world, robots, sheet and DetachableJoint (Steps 2–3b) |
| `step4-moveit` | MoveIt 2 and Pilz, torque PD controller, repeatable IK |
| `step4b-nav2` | map, AMCL and Nav2, visual docking |
| `step5-mission` | `Dock`, `PickPlace` and `LocateWorkpiece` actions, orchestrator, markerless vision, mission with a single launch |
