"""Tool, lamiera e bridge dei DetachableJoint.

Incluso da officina_gazebo/sim.launch.py DOPO spawn_robots: gli argomenti
fra2mo_x/y/yaw, se già impostati dal launch padre o da riga di comando,
NON vengono sovrascritti dai default qui sotto (stesso launch context).

  ros2 launch officina_sim props.launch.py workpiece_location:=bench
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Gazebo topic == ROS topic. Direzione ROS -> GZ (']').
ATTACH_TOPICS = [
    '/iiwa/tool_suction/attach', '/iiwa/tool_suction/detach',
    '/iiwa/tool_drill/attach', '/iiwa/tool_drill/detach',
    '/tool_suction/workpiece/attach', '/tool_suction/workpiece/detach',
    '/fra2mo/clamp/attach', '/fra2mo/clamp/detach',
    '/iiwa/workpiece/attach', '/iiwa/workpiece/detach',     # presa diretta (4a.5b)
]


def generate_launch_description():
    share = FindPackageShare('officina_sim')
    args = [
        DeclareLaunchArgument('workpiece_location', default_value='fra2mo',
                              choices=['fra2mo', 'bench'],
                              description='fra2mo = sul pianale a HOME (missione); '
                                          'bench = sul banco sotto la camera (test visione)'),
        DeclareLaunchArgument('workpiece_config',
                              default_value=PathJoinSubstitution([share, 'config', 'workpiece.yaml'])),
        DeclareLaunchArgument('props_config',
                              default_value=PathJoinSubstitution([share, 'config', 'props.yaml'])),
        DeclareLaunchArgument('fra2mo_x', default_value='-5.0'),
        DeclareLaunchArgument('fra2mo_y', default_value='-2.5'),
        DeclareLaunchArgument('fra2mo_yaw', default_value='0.0'),
    ]

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='officina_attach_bridge', output='screen',
        arguments=[f'{t}@std_msgs/msg/Empty]ignition.msgs.Empty' for t in ATTACH_TOPICS],
    )

    props = Node(
        package='officina_sim', executable='props_manager', name='props_manager',
        output='screen',
        parameters=[
            LaunchConfiguration('props_config'),
            {
                'use_sim_time': True,
                'workpiece_config': LaunchConfiguration('workpiece_config'),
                'workpiece_location': LaunchConfiguration('workpiece_location'),
                'fra2mo_x': ParameterValue(LaunchConfiguration('fra2mo_x'), value_type=float),
                'fra2mo_y': ParameterValue(LaunchConfiguration('fra2mo_y'), value_type=float),
                'fra2mo_yaw': ParameterValue(LaunchConfiguration('fra2mo_yaw'), value_type=float),
            },
        ],
    )
    return LaunchDescription(args + [bridge, props])
