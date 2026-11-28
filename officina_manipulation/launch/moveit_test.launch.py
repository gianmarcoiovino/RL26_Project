"""Nodo di prova MoveGroupInterface (Step 4a.4).

Da lanciare con scena, move_group e cell_scene già attivi:
    ros2 launch officina_manipulation moveit_test.launch.py [test_config:=<yaml>]

MoveGroupInterface carica il modello del robot dai parametri del PROPRIO nodo:
gli si passano gli stessi robot_description / SRDF / kinematics di moveit.launch.py.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    iiwa_moveit = os.path.join(get_package_share_directory('iiwa_description'), 'moveit2')
    moveit_cfg = get_package_share_directory('officina_moveit_config')
    urdf_xacro = os.path.join(get_package_share_directory('officina_description'),
                              'urdf', 'officina_iiwa.urdf.xacro')
    srdf_xacro = os.path.join(moveit_cfg, 'srdf', 'officina_iiwa.srdf.xacro')

    robot_description = {'robot_description': ParameterValue(Command([
        'xacro ', urdf_xacro, ' command_interface:=', LaunchConfiguration('command_interface'),
    ]), value_type=str)}
    robot_description_semantic = {'robot_description_semantic': ParameterValue(
        Command(['xacro ', srdf_xacro]), value_type=str)}

    node = Node(
        package='officina_manipulation', executable='moveit_test', name='moveit_test',
        output='screen',
        parameters=[robot_description, robot_description_semantic,
                    os.path.join(iiwa_moveit, 'kinematics.yaml'),
                    os.path.join(moveit_cfg, 'config', 'moveit_overrides.yaml'),  # timeout IK 0.05 s
                    LaunchConfiguration('test_config'),
                    {'use_sim_time': LaunchConfiguration('use_sim_time')}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('command_interface', default_value='position'),
        DeclareLaunchArgument('test_config', default_value=os.path.join(
            get_package_share_directory('officina_manipulation'), 'config', 'moveit_test.yaml')),
        node,
    ])
