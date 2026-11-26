"""Scena completa Step 3b: mondo + robot (officina_gazebo/sim.launch.py) + tool e lamiera.

Composizione invece di modificare sim.launch.py: officina_sim dipende da
officina_gazebo e non viceversa (niente dipendenze circolari).
Gli argomenti dichiarati qui sono visibili anche ai launch inclusi
(stesso launch context), quindi fra2mo_x/y/yaw restano coerenti tra
spawn del robot e posa della lamiera.

  ros2 launch officina_sim scene.launch.py                       # missione: lamiera sul fra2mo
  ros2 launch officina_sim scene.launch.py workpiece_location:=bench   # test visione
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = [
        DeclareLaunchArgument('workpiece_location', default_value='fra2mo',
                              choices=['fra2mo', 'bench']),
        DeclareLaunchArgument('fra2mo_x', default_value='-5.0'),
        DeclareLaunchArgument('fra2mo_y', default_value='-2.5'),
        DeclareLaunchArgument('fra2mo_yaw', default_value='0.0'),
    ]
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare('officina_gazebo'), 'launch', 'sim.launch.py'])))
    props = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('officina_sim'), 'launch', 'props.launch.py'])),
        launch_arguments={
            'workpiece_location': LaunchConfiguration('workpiece_location'),
            'fra2mo_x': LaunchConfiguration('fra2mo_x'),
            'fra2mo_y': LaunchConfiguration('fra2mo_y'),
            'fra2mo_yaw': LaunchConfiguration('fra2mo_yaw'),
        }.items())
    return LaunchDescription(args + [sim, props])
