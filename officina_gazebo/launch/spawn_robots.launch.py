"""Spawn di iiwa (su piedistallo) e fra2mo (con pianale e D435) nel mondo officina già avviato.

ros2 launch officina_gazebo spawn_robots.launch.py [spawn_iiwa:=true] [spawn_fra2mo:=true]
    [iiwa_controller:=iiwa_arm_trajectory_controller] [command_interface:=position]
    [fra2mo_x:=-5.0] [fra2mo_y:=-2.5] [fra2mo_yaw:=0.0] [deck_top_z:=0.30]

Perché non iiwa.launch.py del corso: con use_sim:=true avvia sempre un proprio Gazebo e
pubblica /robot_description, che collide con quello del fra2mo. Qui:
  - iiwa: robot_state_publisher nel namespace root con nome 'robot_state_publisher'
    (il plugin ign_ros2_control legge il parametro robot_description da quel nodo);
  - fra2mo: robot_state_publisher nel namespace 'fra2mo' -> /fra2mo/robot_description.
I TF di entrambi vanno su /tf e /tf_static (i broadcaster tf2 usano nomi assoluti).
"""
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD_NAME = 'officina'


def _iiwa(context):
        
    xacro_file = os.path.join(get_package_share_directory('officina_description'),
                              'urdf', 'officina_iiwa.urdf.xacro')
    description = ParameterValue(Command([
        'xacro ', xacro_file,
        ' command_interface:=', LaunchConfiguration('command_interface'),
    ]), value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               name='robot_state_publisher', output='screen',
               parameters=[{'robot_description': description, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', WORLD_NAME, '-topic', '/robot_description', '-name', 'iiwa'])

    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'])
               
               
    """ aggiunto con controllo in effort"""
    if LaunchConfiguration('command_interface').perform(context) == 'effort':
        return _iiwa_effort(rsp, spawn, jsb)
        

    arm = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=[LaunchConfiguration('iiwa_controller'),
                          '--controller-manager', '/controller_manager'])

    return [
        rsp, spawn,
        # Stessa sequenza del corso: spawn -> joint_state_broadcaster -> controller del braccio.
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm])),
    ]
    
    """ aggiunto con controllo in effort"""

def _iiwa_effort(rsp, spawn, jsb):
    """Step 4a.6: iiwa in effort = JointGroupEffortController + PD con g(q_d) (nodo nostro).

    In effort, finché nessuno comanda, la coppia è 0 e il braccio cade: i due spawner partono
    insieme subito dopo lo spawn (non in sequenza) e il PD è già in ascolto. Il target iniziale
    del PD è la HOME del corso (initial_positions.yaml), la stessa posa dello spawn.
    """
    pd_config = os.path.join(get_package_share_directory('officina_control'),
                             'config', 'pd_gravity.yaml')
    with open(pd_config) as f:
        joints = yaml.safe_load(f)['pd_gravity_controller']['ros__parameters']['joints']
    with open(os.path.join(get_package_share_directory('iiwa_description'),
                           'config', 'initial_positions.yaml')) as f:
        home = yaml.safe_load(f)['initial_positions']

    pd = Node(package='officina_control', executable='pd_gravity_controller',
              name='pd_gravity_controller', output='screen',
              parameters=[pd_config, {'use_sim_time': True,
                                      'initial_target': [float(home[j]) for j in joints]}])

    arm = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['iiwa_effort_controller', '--controller-manager', '/controller_manager'])

    return [
        rsp, spawn, pd,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb, arm])),
    ]



def _fra2mo(context):
    xacro_file = os.path.join(get_package_share_directory('officina_description'),
                              'urdf', 'officina_fra2mo.urdf.xacro')
    description = ParameterValue(Command([
        'xacro ', xacro_file, ' deck_top_z:=', LaunchConfiguration('deck_top_z'),
    ]), value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               namespace='fra2mo', output='screen',
               parameters=[{'robot_description': description, 'use_sim_time': True}])

    # Ruote continue: come nel launch del corso, stato giunti da joint_state_publisher.
    jsp = Node(package='joint_state_publisher', executable='joint_state_publisher',
               namespace='fra2mo', parameters=[{'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', WORLD_NAME, '-topic', '/fra2mo/robot_description',
                            '-name', 'fra2mo',
                            '-x', LaunchConfiguration('fra2mo_x'),
                            '-y', LaunchConfiguration('fra2mo_y'),
                            '-z', '0.05',
                            '-Y', LaunchConfiguration('fra2mo_yaw')])

    # Topic identici al launch del corso (compatibilità con amcl.yaml / navigation.yaml),
    # più la camera di bordo. /clock è già fatto da world.launch.py.
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='fra2mo_bridge',
                  output='screen', parameters=[{'use_sim_time': True}],
                  arguments=[
                      '/cmd_vel@geometry_msgs/msg/Twist@ignition.msgs.Twist',
                      '/model/fra2mo/odometry@nav_msgs/msg/Odometry@ignition.msgs.Odometry',
                      '/model/fra2mo/tf@tf2_msgs/msg/TFMessage@ignition.msgs.Pose_V',
                      '/lidar@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                      '/fra2mo/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                      '/fra2mo/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
                      '/fra2mo/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
                  ])

    # odom -> base_footprint, nodo del corso.
    odom_tf = Node(package='ros2_fra2mo', executable='dynamic_tf_publisher', name='odom_tf',
                   parameters=[{'use_sim_time': True}])

    return [rsp, jsp, spawn, bridge, odom_tf]


def launch_setup(context, *args, **kwargs):
    actions = []
    if LaunchConfiguration('spawn_iiwa').perform(context).lower() == 'true':
        actions += _iiwa(context)
    if LaunchConfiguration('spawn_fra2mo').perform(context).lower() == 'true':
        actions += _fra2mo(context)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('spawn_iiwa', default_value='true'),
        DeclareLaunchArgument('spawn_fra2mo', default_value='true'),
        DeclareLaunchArgument('iiwa_controller', default_value='iiwa_arm_trajectory_controller'),
        DeclareLaunchArgument('command_interface', default_value='position',
                              description='position | effort (effort dallo Step 4)'),
        DeclareLaunchArgument('fra2mo_x', default_value='-5.0', description='HOME x'),
        DeclareLaunchArgument('fra2mo_y', default_value='-2.5', description='HOME y'),
        DeclareLaunchArgument('fra2mo_yaw', default_value='0.0', description='HOME yaw'),
        DeclareLaunchArgument('deck_top_z', default_value='0.30',
                              description='Quota del piano del pianale da terra [m]'),
        OpaqueFunction(function=launch_setup),
    ])
