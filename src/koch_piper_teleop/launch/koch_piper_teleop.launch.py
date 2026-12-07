"""Koch -> Piper joint teleoperation.

Starts the teleop controller_manager (/piper_teleop: mock Piper whose joint limits ros2_control enforces),
its position controller, the teleop node and the clutch window. Optionally also the Koch leader.
It does NOT start the Piper driver: run agx_arm_ctrl start_single_agx_arm.launch.py yourself.

  ros2 launch koch_piper_teleop koch_piper_teleop.launch.py                  # dry run: Piper does not move
  ros2 launch koch_piper_teleop koch_piper_teleop.launch.py dry_run:=false   # commands the Piper
  ros2 launch koch_piper_teleop koch_piper_teleop.launch.py koch:=true       # also bring up the Koch leader
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

NS = 'piper_teleop'


def generate_launch_description():
    share = FindPackageShare('koch_piper_teleop')
    lc = LaunchConfiguration
    description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([share, 'urdf', 'piper_command_limits.urdf.xacro']),
        ' v_base:=', lc('v_base'), ' v_wrist:=', lc('v_wrist'), ' v_gripper:=', lc('v_gripper')]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('dry_run', default_value='true',
                              description='true: commands only on /koch_piper_teleop/preview; the Piper does not move.'),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([share, 'config', 'koch_to_piper.yaml'])),
        DeclareLaunchArgument('clutch_gui', default_value='true'),
        DeclareLaunchArgument('koch', default_value='false', description='also launch koch_bringup (leader mode)'),
        DeclareLaunchArgument('koch_port', default_value='/dev/u2d2'),
        DeclareLaunchArgument('koch_mock', default_value='false'),
        DeclareLaunchArgument('v_base', default_value='1.0', description='velocity limit of Piper joints 1-3, rad/s'),
        DeclareLaunchArgument('v_wrist', default_value='2.0', description='velocity limit of Piper joints 4-6, rad/s'),
        DeclareLaunchArgument('v_gripper', default_value='0.1', description='gripper speed limit, m/s'),

        # publishes the command-limits URDF on /piper_teleop/robot_description for the controller_manager;
        # its TF goes to /piper_teleop/tf so these frames stay out of the real Piper's /tf
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=NS,
             parameters=[{'robot_description': description}],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='controller_manager', executable='ros2_control_node', namespace=NS, output='screen',
             parameters=[PathJoinSubstitution([share, 'config', 'piper_controllers.yaml'])]),
        Node(package='controller_manager', executable='spawner', namespace=NS,     # one spawner, one lock
             arguments=['joint_state_broadcaster', 'position_controller',
                        '--controller-manager', f'/{NS}/controller_manager']),

        Node(package='koch_piper_teleop', executable='koch_piper_teleop.py', name='koch_piper_teleop', output='screen',
             parameters=[lc('config'), {'dry_run': ParameterValue(lc('dry_run'), value_type=bool)}]),
        Node(package='koch_piper_teleop', executable='clutch_gui.py', name='teleop_clutch_gui', output='screen',
             condition=IfCondition(lc('clutch_gui'))),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('koch_bringup'), 'launch', 'koch.launch.py'])),
            launch_arguments={'port_name': lc('koch_port'), 'use_mock_hardware': lc('koch_mock'),
                              'mode': 'leader', 'rviz': 'false'}.items(),
            condition=IfCondition(lc('koch'))),
    ])
