"""Rilevamento del tag di docking (Step 4c), come fra2mo_aruco.launch.py del CW3 (Task 4).

Con la scena avviata (T1: ros2 launch officina_sim scene.launch.py):
  ros2 launch officina_navigation docking.launch.py

Differenze dal CW3:
  - nodo `single` invece di `marker_publisher`: un solo marker di id noto (10) e uscita PoseStamped
    (/aruco_single/pose), comoda per l'anello di docking;
  - reference_frame base_footprint invece di map: posa del tag rispetto al robot (conclusione del
    Task 4: in map la posa eredita l'errore di AMCL);
  - parametri in config/docking.yaml; topic della D435 del fra2mo (/fra2mo/camera/...).
Immagine con il tag disegnato: /aruco_single/result (RViz: Add -> By topic -> Image).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(get_package_share_directory('officina_navigation'),
                               'config', 'docking.yaml')

    aruco_single = Node(
        package='aruco_ros', executable='single', name='aruco_single', output='screen',
        parameters=[params_file],
        remappings=[('/image', '/fra2mo/camera/image'),
                    ('/camera_info', '/fra2mo/camera/camera_info')])

    # Step 5.0: server dell'action /dock (stesso docking.yaml, sezione visual_dock)
    visual_dock = Node(
        package='officina_navigation', executable='visual_dock.py', name='visual_dock',
        output='screen', parameters=[params_file])

    return LaunchDescription([aruco_single, visual_dock])
