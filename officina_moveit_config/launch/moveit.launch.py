"""move_group (MoveIt 2) per l'iiwa dell'officina. Step 4a.

Da lanciare DOPO la scena (sim_time, /joint_states, controller attivi):
    ros2 launch officina_sim scene.launch.py
    ros2 launch officina_moveit_config moveit.launch.py [start_rviz:=true] [command_interface:=position]

Scelte:
  - robot_description generato dallo STESSO xacro dello spawn (officina_iiwa.urdf.xacro):
    MoveIt e Gazebo vedono lo stesso robot, piedistallo compreso.
  - Yaml del corso (iiwa_description/moveit2) riusati senza modifiche; le differenze stanno in
    config/moveit_overrides.yaml (caricato dopo) e config/moveit_controllers.yaml (nome del nostro JTC).
  - SRDF nostro (srdf/officina_iiwa.srdf.xacro): niente virtual joint, piedistallo, pose home/observe.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    iiwa_moveit = os.path.join(get_package_share_directory('iiwa_description'), 'moveit2')
    ours = get_package_share_directory('officina_moveit_config')
    urdf_xacro = os.path.join(get_package_share_directory('officina_description'),
                              'urdf', 'officina_iiwa.urdf.xacro')
    srdf_xacro = os.path.join(ours, 'srdf', 'officina_iiwa.srdf.xacro')

    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_description = {'robot_description': ParameterValue(Command([
        'xacro ', urdf_xacro, ' command_interface:=', LaunchConfiguration('command_interface'),
    ]), value_type=str)}
    robot_description_semantic = {'robot_description_semantic': ParameterValue(
        Command(['xacro ', srdf_xacro]), value_type=str)}

    # Ordine = priorità: i file successivi sovrascrivono i precedenti.
    planning_params = [
        os.path.join(iiwa_moveit, 'kinematics.yaml'),
        os.path.join(iiwa_moveit, 'iiwa_joint_limits.yaml'),
        os.path.join(iiwa_moveit, 'iiwa_cartesian_limits.yaml'),
        os.path.join(iiwa_moveit, 'planning_pipelines_config.yaml'),
        os.path.join(iiwa_moveit, 'ompl_planning.yaml'),
        os.path.join(ours, 'config', 'moveit_overrides.yaml'),
    ]

    trajectory_execution = {
        # MoveItSimpleControllerManager non attiva/disattiva controller: lo fanno gli spawner.
        'moveit_manage_controllers': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }
    planning_scene_monitor = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }
    capabilities = {'capabilities':
                    'pilz_industrial_motion_planner/MoveGroupSequenceAction '
                    'pilz_industrial_motion_planner/MoveGroupSequenceService'}

    # 4a.6.3: controller di MoveIt scelto da command_interface, stessa espressione di ctrl_file
    # nello xacro: position -> JTC, effort -> PD (/pd_gravity_controller/follow_joint_trajectory).
    moveit_controllers = PathJoinSubstitution([ours, 'config', PythonExpression([
        "'moveit_controllers_effort.yaml' if '", LaunchConfiguration('command_interface'),
        "' == 'effort' else 'moveit_controllers.yaml'"])])

    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='screen',
        parameters=[robot_description, robot_description_semantic, *planning_params,
                    # os.path.join(ours, 'config', 'moveit_controllers.yaml'),   # fino al 4a.6.2
                    moveit_controllers,
                    trajectory_execution, planning_scene_monitor, capabilities,
                    {'use_sim_time': use_sim_time}],
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[robot_description, robot_description_semantic, *planning_params,
                    {'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('start_rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('command_interface', default_value='position',
                              description='Uguale a quello dello spawn (position | effort)'),
        #DeclareLaunchArgument('rviz_config',
        #                      default_value=os.path.join(get_package_share_directory('iiwa_description'),
        #                                                 'rviz', 'iiwa.rviz'),
        #                      description='Config RViz (default: quella del corso)'), 
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(ours, 'rviz', 'officina_moveit.rviz'),
                              description='Config RViz (MotionPlanning, frame world)'),
        move_group,
        rviz,
    ])
