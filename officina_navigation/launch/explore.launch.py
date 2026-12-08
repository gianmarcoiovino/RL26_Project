"""Esplorazione autonoma e mappa dell'officina (Step 4b.1), come fra2mo_explore.launch.py del CW3.

Con la scena già avviata (T1: ros2 launch officina_sim scene.launch.py) e il fra2mo fermo in HOME:
  ros2 launch officina_navigation explore.launch.py

Stessa composizione del corso:
  - slam_toolbox (async) con config/slam.yaml del corso (ros2_fra2mo), letto senza copia:
    frame fra2mo/odom, base_footprint, map e topic /lidar sono quelli del nostro fra2mo;
  - Nav2 senza AMCL né map_server (nav2_bringup/navigation_launch.py): mappa e TF map -> odom
    li dà lo SLAM; parametri config/explore.yaml (copia di quello del corso con il pianale);
  - explore_lite con i suoi parametri, come nel CW3: manda a Nav2 le frontiere (confini tra
    noto e ignoto) come goal NavigateToPose; return_to_init: a fine esplorazione torna alla
    posa iniziale (HOME);
  - RViz con rviz/explore.rviz: explore.rviz del corso con il modello del fra2mo
    (/fra2mo/robot_description; quello del corso mostra /robot_description, che qui è l'iiwa).
Differenza dal corso: fra2mo_slam.launch.py non è incluso perché aprirebbe una seconda RViz
(senza GPU pesa sulla CPU); lo slam_toolbox è avviato qui con gli stessi parametri.

Mappa: lo SLAM ha l'origine nella posa del fra2mo all'avvio dell'odometria (HOME): il robot
non va mosso prima di questo launch. A fine esplorazione, con lo SLAM ancora attivo:
  cd ~/ros2_ws/src/officina_project/officina_navigation/maps
  ros2 run nav2_map_server map_saver_cli -f officina_slam --ros-args -p use_sim_time:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('officina_navigation')
    slam_params = os.path.join(get_package_share_directory('ros2_fra2mo'), 'config', 'slam.yaml')
    nav2_params = os.path.join(share, 'config', 'explore.yaml')
    rviz_config = os.path.join(share, 'rviz', 'explore.rviz')

    # Come fra2mo_slam.launch.py del corso (nome 'slam' = chiave di slam.yaml).
    slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam',
                parameters=[slam_params, {'use_sim_time': True}])

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'params_file': nav2_params}.items())

    explore = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('explore_lite'), 'launch', 'explore.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items())

    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                arguments=['-d', rviz_config], parameters=[{'use_sim_time': True}])

    return LaunchDescription([slam, nav2, explore, rviz])
