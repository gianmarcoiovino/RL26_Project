"""Mondo officina + robot (iiwa su piedistallo, fra2mo a HOME).

ros2 launch officina_gazebo sim.launch.py [gui:=true] [spawn_delay:=3.0] + argomenti di
world.launch.py e spawn_robots.launch.py (vengono inoltrati).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _mesh_paths():
    """Cartelle 'share' dei pacchetti robot: servono a Gazebo per risolvere package:// nelle mesh."""
    paths = []
    for pkg in ('iiwa_description', 'ros2_fra2mo'):
        try:
            paths.append(os.path.dirname(get_package_share_directory(pkg)))
        except Exception:  # pacchetto non trovato: lo segnalerà lo spawn
            pass
    return os.pathsep.join(dict.fromkeys(paths))


def launch_setup(context, *args, **kwargs):
    launch_dir = os.path.join(get_package_share_directory('officina_gazebo'), 'launch')
    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'world.launch.py')),
        launch_arguments={'extra_resource_paths': _mesh_paths()}.items())
    robots = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'spawn_robots.launch.py')))
    delay = float(LaunchConfiguration('spawn_delay').perform(context))
    return [world, TimerAction(period=delay, actions=[robots])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('spawn_delay', default_value='3.0',
                              description='Attesa [s] tra avvio di Gazebo e spawn dei robot'),
        OpaqueFunction(function=launch_setup),
    ])
