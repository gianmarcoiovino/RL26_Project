"""Visione markerless della lamiera (Step 5b): server dell'action /locate_workpiece.

Con la scena avviata (camera fissa, TF world -> overhead_camera_optical_frame):
  ros2 launch officina_vision vision.launch.py [workpiece_config:=<workpiece.yaml>]
Nodo: workpiece_locator (parametri in config/vision.yaml). Dimensioni della lamiera e quota della
sua faccia superiore sul banco (piano + spessore) lette da workpiece.yaml (unica fonte di verita').
Prova:   ros2 action send_goal /locate_workpiece officina_interfaces/action/LocateWorkpiece "{label: prova}"
Immagine con la sagoma:  ros2 run rqt_image_view rqt_image_view /workpiece_locator/debug
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _node(context):
    with open(LaunchConfiguration('workpiece_config').perform(context)) as f:
        wp = yaml.safe_load(f)['workpiece']
    size = [float(v) for v in wp['size']]
    surface_z = float(wp['spawn']['bench_pose'][2]) + size[2]      # piano del banco + spessore
    return [Node(
        package='officina_vision', executable='workpiece_locator.py', name='workpiece_locator',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('officina_vision'), 'config', 'vision.yaml'),
                    {'workpiece_size': size, 'surface_z': surface_z}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('workpiece_config', default_value=os.path.join(
            get_package_share_directory('officina_sim'), 'config', 'workpiece.yaml')),
        OpaqueFunction(function=_node),
    ])
