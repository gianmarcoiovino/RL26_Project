"""Missione completa con un comando (Step 5.3): quello che nel 5.2 stava in 7 terminali.

  ros2 launch officina_orchestrator full_mission.launch.py
      [mission_config:=<mission.yaml>] [workpiece_config:=<workpiece.yaml>]

Riusa i launch esistenti (IncludeLaunchDescription), senza riscriverli. iiwa sempre in effort.
Ordine di avvio, solo a eventi (nessun ritardo a tempo aggiunto qui):
  1. subito: scene.launch.py (T1: Gazebo, iiwa effort + PD, fra2mo a HOME con la lamiera,
     props_manager) e 'attesa_scena' = ros2 topic echo --once di /officina/sim_ready
     (subscriber RELIABLE + TRANSIENT_LOCAL: riceve il True anche se pubblicato prima, poi esce);
  2. all'uscita di attesa_scena (OnProcessExit), cioe' a "scena pronta":
     navigation.launch.py (T2: map_server, AMCL, Nav2, world_map_tf; RViz spenta),
     moveit.launch.py (T3: move_group, effort, RViz spenta), cell_scene (T4, one-shot: aspetta
     /apply_planning_scene), docking.launch.py (T5: aruco_single + visual_dock = server /dock),
     orchestrator (T7: aspetta da solo i tre server e bt_navigator attivo);
  3. all'uscita di cell_scene (OnProcessExit): pick_place_server.launch.py (T6: server
     /pick_place), cosi' /pick_place compare solo con la planning scene completa.
A fine missione l'orchestrator termina, il resto resta acceso (controlli con ign model, rqt_graph);
Ctrl+C chiude tutto. Il CSV della missione e' in logs/step5_mission.csv.

bench_pose dell'orchestrator: letta qui da workpiece.yaml (spawn.bench_pose x, y; spawn.yaw_offset)
e passata al nodo; NON sta in mission.yaml (lo yaml per nome di nodo vincerebbe sul launch).

Finestre da aprire a mano se servono (in un altro terminale, dopo source install/setup.bash):
  ros2 run rviz2 rviz2 -d $(ros2 pkg prefix officina_navigation)/share/officina_navigation/rviz/navigation.rviz --ros-args -p use_sim_time:=true
  ros2 run rqt_image_view rqt_image_view /aruco_single/result     # camera del fra2mo con il tag
  rqt_graph                                                        # grafo dei nodi (slide Architettura)
Seconda missione senza riavviare (fra2mo di nuovo a HOME):
  ros2 run officina_orchestrator orchestrator.py --ros-args --params-file \\
    $(ros2 pkg prefix officina_orchestrator)/share/officina_orchestrator/config/mission.yaml \\
    -p bench_pose:="[4.0, 0.7, 0.0]"
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _include(pkg, launch_file, args=None):
    path = os.path.join(get_package_share_directory(pkg), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=(args or {}).items())


def _setup(context):
    mission_config = LaunchConfiguration('mission_config').perform(context)
    workpiece_config = LaunchConfiguration('workpiece_config').perform(context)

    # Zona A del banco dall'unica fonte di verita' (come pick_place_server.launch.py).
    with open(workpiece_config) as f:
        spawn = yaml.safe_load(f)['workpiece']['spawn']
    bench_pose = [float(spawn['bench_pose'][0]), float(spawn['bench_pose'][1]),
                  float(spawn.get('yaw_offset', 0.0))]

    # 5b: base dell'iiwa per la zona di ripresa dell'orchestrator (unica fonte: iiwa_cell.yaml)
    with open(os.path.join(get_package_share_directory('officina_description'),
                           'config', 'iiwa_cell.yaml')) as f:
        cell = yaml.safe_load(f)['iiwa_cell']
    iiwa_base_xy = [float(cell['x']), float(cell['y'])]

    effort = {'command_interface': 'effort'}   # fisso: criterio Arm Controller della rubrica

    # T1. workpiece_config arriva a props.launch.py (configurazioni condivise tra launch inclusi).
    scene = _include('officina_sim', 'scene.launch.py',
                     {**effort, 'workpiece_location': 'fra2mo', 'workpiece_config': workpiece_config})

    # "scena pronta": esce al primo messaggio di /officina/sim_ready (latched da props_manager).
    wait_scene = ExecuteProcess(
        cmd=['ros2', 'topic', 'echo', '--once',
             '--qos-reliability', 'reliable', '--qos-durability', 'transient_local',
             '/officina/sim_ready', 'std_msgs/msg/Bool'],
        name='attesa_scena', output='log')

    navigation = _include('officina_navigation', 'navigation.launch.py')                  # T2
    moveit = _include('officina_moveit_config', 'moveit.launch.py',
                      {**effort, 'start_rviz': 'false'})                                  # T3
    cell_scene = Node(                                                                    # T4
        package='officina_sim', executable='cell_scene', output='screen',
        parameters=[os.path.join(get_package_share_directory('officina_sim'),
                                 'config', 'cell_scene.yaml'),
                    {'use_sim_time': True}])
    docking = _include('officina_navigation', 'docking.launch.py')                        # T5
    vision = _include('officina_vision', 'vision.launch.py',
                      {'workpiece_config': workpiece_config})                            # 5b
    pick_place = _include('officina_manipulation', 'pick_place_server.launch.py',
                          {**effort, 'workpiece_config': workpiece_config})               # T6
    orchestrator = Node(                                                                  # T7
        package='officina_orchestrator', executable='orchestrator.py', name='orchestrator',
        output='screen', parameters=[mission_config, {'bench_pose': bench_pose,
                                                      'iiwa_base_xy': iiwa_base_xy}])    # 5b

    def after_scene(event, _context):
        if event.returncode != 0:                 # Ctrl+C prima di "scena pronta": non avviare nulla
            return None
        return [navigation, moveit, cell_scene, docking, vision, orchestrator,          # 5b: vision
                RegisterEventHandler(OnProcessExit(target_action=cell_scene,
                                                   on_exit=[pick_place]))]

    return [scene, wait_scene,
            RegisterEventHandler(OnProcessExit(target_action=wait_scene, on_exit=after_scene))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mission_config', default_value=os.path.join(
            get_package_share_directory('officina_orchestrator'), 'config', 'mission.yaml')),
        DeclareLaunchArgument('workpiece_config', default_value=os.path.join(
            get_package_share_directory('officina_sim'), 'config', 'workpiece.yaml')),
        OpaqueFunction(function=_setup),
    ])
