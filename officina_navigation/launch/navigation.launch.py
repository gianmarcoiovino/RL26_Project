"""AMCL + Nav2 sulla mappa dell'officina (Step 4b.3), come fra2mo_navigation.launch.py del CW3.

Con la scena già avviata (T1: ros2 launch officina_sim scene.launch.py) e il fra2mo fermo in HOME:
  ros2 launch officina_navigation navigation.launch.py

Stessa composizione del corso:
  - nav2_bringup/bringup_launch.py: map_server con la mappa, AMCL (posa iniziale HOME dallo yaml)
    e Nav2 (planner, controller RPP, behavior, bt_navigator...), parametri config/navigation.yaml
    (copia di quello del CW3 con posa iniziale HOME e pianale);
  - RViz con rviz/navigation.rviz (navigation.rviz del CW3 con il modello del fra2mo).
  
      Dal 5.3 RViz e' commentata (CPU con AMCL del 5.2; Nav2 non ne ha bisogno). Per aprirla a mano:
      ros2 run rviz2 rviz2 -d $(ros2 pkg prefix officina_navigation)/share/officina_navigation/rviz/navigation.rviz --ros-args -p use_sim_time:=true
      
Differenze dal corso:
  - mappa maps/officina.yaml: la mappa dello SLAM (4b.1) traslata nel frame world -> map = world;
  - TF statico world -> map (identità): unisce l'albero di MoveIt (radice world) a quello del
    fra2mo (map -> fra2mo/odom da AMCL). Solo qui: nell'esplorazione map è il frame dello SLAM;
  - percorsi fissi e use_sim_time true, senza argomenti (come explore.launch.py).
Non lanciarlo insieme a explore.launch.py (due /map e due padri di fra2mo/odom).

Goal da terminale (come nel CW3):
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
    "{pose: {header: {frame_id: map}, pose: {position: {x: 2.9, y: -0.6}, orientation: {w: 1.0}}}}"
    
    In pratica accende tutta la navigazione del robot con un solo comando. Una volta avviato succede questo:

Carica la mappa (map_server): legge il .yaml e il .pgm e pubblica la mappa su /map.
Localizza il robot (amcl): confronta il LiDAR (/lidar) con la mappa e pubblica il TF map → odom, cioè dove si trova il robot nella mappa. Serve una posa iniziale (da RViz con 2D Pose Estimate, oppure da parametro).
Costruisce le costmap: la global (tutta la mappa) e la local (attorno al robot), con l'inflation degli ostacoli.
Resta in attesa di un goal sull'action /navigate_to_pose. Quando lo riceve:
il bt_navigator coordina tutto tramite un behavior tree;
il planner_server calcola il percorso sulla global costmap;
il controller_server lo segue e pubblica /cmd_vel istante per istante, usando la local costmap;
se il robot si blocca, il behavior_server esegue manovre di recupero (ruota, arretra, aspetta);
alla fine risponde con succeeded o aborted.
Il lifecycle_manager avvia i nodi nell'ordine giusto e li porta nello stato active (con autostart:=True).

Nel progetto il goal lo manderà l'orchestrator (fra2mo → ingresso corsia), e /cmd_vel arriverà al DiffDrive in Gazebo tramite il fra2mo_bridge.

"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('officina_navigation')
    map_yaml_file = os.path.join(share, 'maps', 'officina.yaml')
    params_file = os.path.join(share, 'config', 'navigation.yaml')
    rviz_config_file = os.path.join(share, 'rviz', 'navigation.rviz')

    # Come fra2mo_navigation.launch.py: map_server + AMCL + Nav2.
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={'map': map_yaml_file,
                          'params_file': params_file,
                          'use_sim_time': 'true'}.items())

    # world -> map identità (stessa forma dei TF statici di world.launch.py; x, y, z, rpy = 0).
    world_map_tf = Node(package='tf2_ros', executable='static_transform_publisher',
                        name='world_map_tf', output='log',
                        arguments=['--frame-id', 'world', '--child-frame-id', 'map'],
                        parameters=[{'use_sim_time': True}])

    rviz_node = Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                     arguments=['-d', rviz_config_file], parameters=[{'use_sim_time': True}])

    # return LaunchDescription([world_map_tf, nav2_bringup_launch, rviz_node])
    return LaunchDescription([world_map_tf, nav2_bringup_launch])  # officina 5.3: RViz a mano (docstring)
