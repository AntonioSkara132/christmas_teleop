"""Christmas extruder driver and flow controller (extruder_node.py).

  ros2 launch christmas_extruder extruder.launch.py               # real MX-64 on /dev/ttyUSB0 (config/extruder.yaml)
  ros2 launch christmas_extruder extruder.launch.py sim:=true     # no hardware: simulated plunger
  ros2 launch christmas_extruder extruder.launch.py port:=/dev/serial/by-id/usb-...

It only listens to /extruder/flow (0 = off, 1 = nominal); the drawing program (rf_lab_cookie_draw) publishes it.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('christmas_extruder'), 'config', 'extruder.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config, description='Parameter file of the extruder node.'),
        DeclareLaunchArgument('sim', default_value='false', description='true: no hardware, simulated plunger.'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0', description='Serial port of the U2D2 / USB adapter.'),
        Node(package='christmas_extruder', executable='extruder_node.py', name='christmas_extruder', output='screen',
             parameters=[LaunchConfiguration('config'),
                         {'sim': ParameterValue(LaunchConfiguration('sim'), value_type=bool),
                          'port': LaunchConfiguration('port')}]),
    ])
