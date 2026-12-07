"""Show the Koch arm in RViz with joint sliders (no hardware).

    ros2 launch koch_description display.launch.py
    ros2 launch koch_description display.launch.py gui:=false   # no slider window

Topics live under /koch (robot_description, joint_states); TF frames are
prefixed koch_ so this can run next to the UR/Kinova stacks.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('koch_description')
    prefix = LaunchConfiguration('prefix')
    gui = LaunchConfiguration('gui')

    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([pkg, 'urdf', 'koch.urdf.xacro']),
                 ' prefix:=', prefix]),
        value_type=str)

    ns = 'koch'
    return LaunchDescription([
        DeclareLaunchArgument('prefix', default_value='koch_'),
        DeclareLaunchArgument('gui', default_value='true'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=ns, parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             namespace=ns, condition=IfCondition(gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             namespace=ns, condition=UnlessCondition(gui)),
        Node(package='rviz2', executable='rviz2', namespace=ns,
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'koch.rviz'])]),
    ])
