"""Avvia il mondo officina in Ignition Gazebo Fortress + bridge ROS 2 della camera fissa.

ros2 launch officina_gazebo world.launch.py [gui:=true] [paused:=false] [verbose:=3]
                                            [bridge_points:=false] [world:=<path .sdf>]
                                            [extra_resource_paths:=<dir1:dir2>]

Il TF world -> overhead_camera_link viene ricavato dall'SDF (posa dell'include
'overhead_camera' + posa del sensore nel model.sdf): una sola fonte di verità.
"""
import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'officina_gazebo'
CAMERA_INCLUDE = 'overhead_camera'


def _pose(text):
    vals = [float(v) for v in (text or '0 0 0 0 0 0').split()]
    return vals + [0.0] * (6 - len(vals))


def camera_tf_from_sdf(world_file, models_dir):
    """Ritorna (x, y, z, roll, pitch, yaw) di overhead_camera_link in world."""
    inc_pose = None
    for inc in ET.parse(world_file).getroot().iter('include'):
        if inc.findtext('name') == CAMERA_INCLUDE:
            inc_pose = _pose(inc.findtext('pose'))
    if inc_pose is None:
        raise RuntimeError(f"include '{CAMERA_INCLUDE}' non trovata in {world_file}")
    x, y, z, r, p, yaw = inc_pose
    if abs(r) > 1e-6 or abs(p) > 1e-6:
        raise RuntimeError('overhead_camera: nella include è ammesso solo lo yaw')

    sensor = ET.parse(os.path.join(models_dir, CAMERA_INCLUDE, 'model.sdf')).getroot().find('.//sensor')
    sx, sy, sz, sr, sp, syaw = _pose(sensor.findtext('pose'))
    if abs(sr) > 1e-6 or abs(syaw) > 1e-6:
        raise RuntimeError('overhead_camera: nel sensore è ammesso solo il pitch')

    # R = Rz(yaw) * Ry(pitch): coincide con la convenzione RPY di static_transform_publisher.
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * sx - s * sy, y + s * sx + c * sy, z + sz, 0.0, sp, yaw)


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory(PKG)
    models_dir = os.path.join(share, 'models')
    world = LaunchConfiguration('world').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    paused = LaunchConfiguration('paused').perform(context).lower() == 'true'
    verbose = LaunchConfiguration('verbose').perform(context)
    bridge_points = LaunchConfiguration('bridge_points').perform(context).lower() == 'true'

    # Comando Fortress: 'ign gazebo' (non 'gz sim').
    cmd = ['ign', 'gazebo', '-v', verbose]
    if not paused:
        cmd.append('-r')
    if not gui:
        cmd.append('-s')
    cmd.append(world)

    extra = LaunchConfiguration('extra_resource_paths').perform(context)
    resource_path = os.pathsep.join(
        p for p in [models_dir, extra, os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')] if p)

    
    # Come ros_gz_sim/gz_sim.launch.py: Gazebo cerca i system plugin dei robot
    # (es. ign_ros2_control-system) in IGN_GAZEBO_SYSTEM_PLUGIN_PATH, non in LD_LIBRARY_PATH.
    plugin_path = os.pathsep.join(
        p for p in [os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', ''),
                    os.environ.get('LD_LIBRARY_PATH', '')] if p)

    
    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        '/overhead_camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
        '/overhead_camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
        '/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
    ]
    if bridge_points:
        bridge_args.append('/overhead_camera/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked')

    cx, cy, cz, cr, cp, cyaw = camera_tf_from_sdf(world, models_dir)

    def static_tf(name, xyz, rpy, parent, child):
        return Node(
            package='tf2_ros', executable='static_transform_publisher', name=name, output='log',
            arguments=['--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
                       '--roll', str(rpy[0]), '--pitch', str(rpy[1]), '--yaw', str(rpy[2]),
                       '--frame-id', parent, '--child-frame-id', child],
            parameters=[{'use_sim_time': True}])

    return [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', plugin_path),   # <-- riga nuova
        ExecuteProcess(cmd=cmd, output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='officina_world_bridge',
             arguments=bridge_args, parameters=[{'use_sim_time': True}], output='screen'),
        static_tf('overhead_camera_tf', (cx, cy, cz), (cr, cp, cyaw), 'world', 'overhead_camera_link'),
        # Convenzione ottica ROS (REP 103): z avanti, x destra, y giù.
        static_tf('overhead_camera_optical_tf', (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2),
                  'overhead_camera_link', 'overhead_camera_optical_frame'),
    ]


def generate_launch_description():
    default_world = os.path.join(get_package_share_directory(PKG), 'worlds', 'officina.sdf')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world, description='File SDF del mondo'),
        DeclareLaunchArgument('gui', default_value='true', description='false = solo server (-s)'),
        DeclareLaunchArgument('paused', default_value='false', description='true = parte in pausa'),
        DeclareLaunchArgument('verbose', default_value='3', description='Verbosità Gazebo 0..4'),
        DeclareLaunchArgument('bridge_points', default_value='false',
                              description='Bridge anche della PointCloud2 (pesante)'),
        DeclareLaunchArgument('extra_resource_paths', default_value='',
                              description='Percorsi aggiuntivi per IGN_GAZEBO_RESOURCE_PATH (mesh dei robot)'),
        OpaqueFunction(function=launch_setup),
    ])
