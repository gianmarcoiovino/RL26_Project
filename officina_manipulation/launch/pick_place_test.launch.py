"""Collaudo dello Step 4a.5b: presa diretta della lamiera, pick&place sul banco (Pilz PTP/LIN).

Da lanciare con la scena "bench", move_group e cell_scene gia' attivi:
    ros2 launch officina_sim scene.launch.py workpiece_location:=bench
    ros2 launch officina_moveit_config moveit.launch.py
    ros2 run officina_sim cell_scene ...
    ros2 launch officina_manipulation pick_place_test.launch.py [command_interface:=position]

Dimensioni della lamiera e zona A si leggono da officina_sim/config/workpiece.yaml (unica
fonte di verita', la stessa usata per generare l'SDF della lamiera) e si passano al nodo.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _node(context):
    iiwa_moveit = os.path.join(get_package_share_directory('iiwa_description'), 'moveit2')
    moveit_cfg = get_package_share_directory('officina_moveit_config')
    urdf_xacro = os.path.join(get_package_share_directory('officina_description'),
                              'urdf', 'officina_iiwa.urdf.xacro')
    srdf_xacro = os.path.join(moveit_cfg, 'srdf', 'officina_iiwa.srdf.xacro')
    command_interface = LaunchConfiguration('command_interface')

    with open(LaunchConfiguration('workpiece_config').perform(context)) as f:
        wp = yaml.safe_load(f)['workpiece']
    size = [float(v) for v in wp['size']]
    bx, by, bz = (float(v) for v in wp['spawn']['bench_pose'])   # bz = piano del banco
    zone_a = [bx, by, bz + size[2]]                                # superficie della lamiera

    robot_description = {'robot_description': ParameterValue(Command([
        'xacro ', urdf_xacro, ' command_interface:=', command_interface,
    ]), value_type=str)}
    robot_description_semantic = {'robot_description_semantic': ParameterValue(
        Command(['xacro ', srdf_xacro]), value_type=str)}

    return [Node(
        package='officina_manipulation', executable='pick_place_test', name='pick_place_test',
        output='screen',
        parameters=[robot_description, robot_description_semantic,
                    os.path.join(iiwa_moveit, 'kinematics.yaml'),
                    os.path.join(iiwa_moveit, 'iiwa_joint_limits.yaml'),
                    os.path.join(moveit_cfg, 'config', 'moveit_overrides.yaml'),
                    LaunchConfiguration('test_config'),
                    {'use_sim_time': LaunchConfiguration('use_sim_time'),
                     'command_interface': command_interface,
                     'workpiece_size': size,
                     'zone_a_xyz': zone_a}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('command_interface', default_value='position'),
        DeclareLaunchArgument('test_config', default_value=os.path.join(
            get_package_share_directory('officina_manipulation'), 'config',
            'pick_place_test.yaml')),
        DeclareLaunchArgument('workpiece_config', default_value=os.path.join(
            get_package_share_directory('officina_sim'), 'config', 'workpiece.yaml')),
        OpaqueFunction(function=_node),
    ])
