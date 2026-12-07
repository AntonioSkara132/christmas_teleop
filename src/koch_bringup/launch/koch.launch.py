"""Bring up the Koch arm through ros2_control.

    # real leader arm, move it by hand (torque off IDs 1-5, trigger is a soft spring)
    ros2 launch koch_bringup koch.launch.py

    # real arm, completely limp (torque off on all six, read-only)
    ros2 launch koch_bringup koch.launch.py mode:=limp

    # real arm, all six servos hold their pose (torque on)
    ros2 launch koch_bringup koch.launch.py mode:=hold

    # real arm holds where you leave it but gives way when pushed
    ros2 launch koch_bringup koch.launch.py mode:=compliant

    # mock hardware, no arm needed
    ros2 launch koch_bringup koch.launch.py use_mock_hardware:=true

    # also load arm_controller (inactive; activate it yourself when ready)
    ros2 launch koch_bringup koch.launch.py load_arm_controller:=true

Everything lives in the /koch namespace; frames are prefixed koch_.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

NS = 'koch'


def generate_launch_description():
    desc = FindPackageShare('koch_description')
    bringup = FindPackageShare('koch_bringup')
    lc = LaunchConfiguration

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([desc, 'urdf', 'koch.urdf.xacro']),
        ' port_name:=', lc('port_name'),
        ' baud_rate:=', lc('baud_rate'),
        ' use_mock_hardware:=', lc('use_mock_hardware'),
        ' variant:=', lc('variant'),
        ' mode:=', lc('mode'),
        ' with_platform:=', lc('with_platform'),
        ' shoulder_lift_offset:=', lc('shoulder_lift_offset'),
        ' wrist_roll_offset:=', lc('wrist_roll_offset'),
    ]), value_type=str)

    controllers = PathJoinSubstitution([bringup, 'config', 'koch_controllers.yaml'])

    def spawner(name, *extra):
        return Node(package='controller_manager', executable='spawner', namespace=NS,
                    arguments=[name, '--controller-manager', f'/{NS}/controller_manager',
                               *extra])

    return LaunchDescription([
        DeclareLaunchArgument('port_name', default_value='/dev/u2d2'),
        DeclareLaunchArgument('baud_rate', default_value='1000000'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false'),
        DeclareLaunchArgument('variant', default_value='leader',
                              description='leader | follower (meshes/kinematics)'),
        DeclareLaunchArgument('mode', default_value='leader',
                              description='limp: torque off on all six | '
                                          'leader: torque off IDs 1-5, trigger spring | '
                                          'hold: torque on, all position mode | '
                                          'compliant: current-capped, holds where you leave it'),
        DeclareLaunchArgument('with_platform', default_value='false'),
        DeclareLaunchArgument('shoulder_lift_offset', default_value='0.0',
                              description='leader: shoulder_lift motor zero vs. model zero, rad'),
        DeclareLaunchArgument('wrist_roll_offset', default_value='-1.5707963',
                              description='leader: wrist_roll motor zero vs. model zero, rad'),
        DeclareLaunchArgument('load_arm_controller', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=NS, parameters=[{'robot_description': robot_description}]),
        Node(package='controller_manager', executable='ros2_control_node',
             namespace=NS, parameters=[controllers], output='screen'),

        spawner('joint_state_broadcaster'),
        Node(package='controller_manager', executable='spawner', namespace=NS,
             arguments=['arm_controller', '--controller-manager', f'/{NS}/controller_manager',
                        '--inactive'],
             condition=IfCondition(lc('load_arm_controller'))),

        # compliant mode: forward position controller + node that moves goals to where you push
        Node(package='controller_manager', executable='spawner', namespace=NS,
             arguments=['position_controller', '--controller-manager', f'/{NS}/controller_manager'],
             condition=LaunchConfigurationEquals('mode', 'compliant')),
        Node(package='koch_bringup', executable='compliant_hold', namespace=NS, output='screen',
             condition=LaunchConfigurationEquals('mode', 'compliant')),

        Node(package='rviz2', executable='rviz2', namespace=NS,
             arguments=['-d', PathJoinSubstitution([desc, 'rviz', 'koch.rviz'])],
             condition=IfCondition(lc('rviz'))),
    ])
