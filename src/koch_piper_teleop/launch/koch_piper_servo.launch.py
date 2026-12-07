"""Koch -> Piper teleoperation through MoveIt Servo, kept inside the planning space.

Starts
  * the Piper driver (real:=true) with its control gate closed; the teleop node opens it while the clutch is held,
  * the vendor MoveIt launch (move_group, RViz, ros2_control mock + arm_controller/gripper_controller),
  * MoveIt Servo for the group "arm" (config/piper_servo.yaml),
  * the planning-space boxes (config/planning_space.yaml) added to MoveIt's planning scene,
  * the teleop node, the clutch window and optionally the Koch leader.

  ros2 launch koch_piper_teleop koch_piper_servo.launch.py real:=false              # no Piper: mock only, see it in RViz
  ros2 launch koch_piper_teleop koch_piper_servo.launch.py                          # real Piper, dry run: gate stays closed
  ros2 launch koch_piper_teleop koch_piper_servo.launch.py dry_run:=false           # real Piper moves
  ... koch:=true                                                                    # also bring up the Koch leader

Do not run start_single_agx_arm(_moveit).launch.py at the same time: this launch starts them.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

AGX_MOVEIT_LAUNCH = os.path.join(get_package_share_directory('agx_arm_moveit'), 'launch')
sys.path.insert(0, AGX_MOVEIT_LAUNCH)
from _moveit_config_builder import build_moveit_config  # noqa: E402  (vendor helper, same config as move_group)


def _servo_and_teleop(context):
    lc = LaunchConfiguration
    share = get_package_share_directory('koch_piper_teleop')
    real = lc('real').perform(context) == 'true'
    effector = lc('effector_type').perform(context)
    moveit_config = build_moveit_config(context)

    import yaml
    with open(lc('servo_config').perform(context)) as f:
        servo_params = {'moveit_servo': yaml.safe_load(f)}

    return [
        Node(package='moveit_servo', executable='servo_node', name='servo_node', output='screen',
             parameters=[servo_params,
                         {'update_period': 0.01, 'planning_group_name': 'arm'},   # acceleration-limiting filter
                         moveit_config.robot_description,
                         moveit_config.robot_description_semantic,
                         moveit_config.robot_description_kinematics,
                         moveit_config.joint_limits]),
        Node(package='koch_piper_teleop', executable='koch_piper_servo.py', name='koch_piper_teleop', output='screen',
             parameters=[lc('config').perform(context), {
                 'dry_run': lc('dry_run').perform(context) == 'true',
                 'use_gripper': effector == 'agx_gripper',
                 # without the real arm the mock state is the only state there is
                 'piper_feedback': 'feedback/joint_states' if real else 'control/joint_states',
             }]),
        # move_group needs a few seconds to come up; the script also waits for it
        TimerAction(period=3.0, actions=[
            Node(package='koch_piper_teleop', executable='load_planning_space.py', name='load_planning_space',
                 output='screen', arguments=[lc('planning_space').perform(context)])]),
    ]


def generate_launch_description():
    share = FindPackageShare('koch_piper_teleop')
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('real', default_value='true', description='true: start the Piper driver too'),
        DeclareLaunchArgument('dry_run', default_value='true',
                              description='true: never open the driver gate, the real Piper does not move'),
        DeclareLaunchArgument('can_port', default_value='can0'),
        DeclareLaunchArgument('arm_type', default_value='piper'),
        DeclareLaunchArgument('effector_type', default_value='agx_gripper', description='none or agx_gripper'),
        DeclareLaunchArgument('revo2_type', default_value='left'),
        DeclareLaunchArgument('tcp_offset', default_value='[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]'),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([share, 'config', 'koch_to_piper.yaml'])),
        DeclareLaunchArgument('servo_config', default_value=PathJoinSubstitution([share, 'config', 'piper_servo.yaml'])),
        DeclareLaunchArgument('planning_space', default_value=PathJoinSubstitution([share, 'config', 'planning_space.yaml'])),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('clutch_gui', default_value='true'),
        DeclareLaunchArgument('koch', default_value='false', description='also launch koch_bringup (leader mode)'),
        DeclareLaunchArgument('koch_port', default_value='/dev/u2d2'),
        DeclareLaunchArgument('koch_mock', default_value='false'),

        # Piper driver, gate closed at start: it ignores control/joint_states until the teleop node opens it
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('agx_arm_ctrl'), 'launch', 'start_single_agx_arm.launch.py'])),
            launch_arguments={'can_port': lc('can_port'), 'arm_type': lc('arm_type'),
                              'effector_type': lc('effector_type'), 'revo2_type': lc('revo2_type'),
                              'tcp_offset': lc('tcp_offset'), 'control_enabled': 'false'}.items(),
            condition=IfCondition(lc('real'))),
        # move_group, RViz, ros2_control mock; move_group follows the real arm when there is one
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(AGX_MOVEIT_LAUNCH, 'demo.launch.py')),
            launch_arguments={'arm_type': lc('arm_type'), 'effector_type': lc('effector_type'),
                              'revo2_type': lc('revo2_type'), 'tcp_offset': lc('tcp_offset'),
                              'follow': lc('real'), 'use_rviz': lc('rviz'),
                              'auto_control_gate': 'false'}.items()),
        OpaqueFunction(function=_servo_and_teleop),

        Node(package='koch_piper_teleop', executable='clutch_gui.py', name='teleop_clutch_gui', output='screen',
             condition=IfCondition(lc('clutch_gui'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('koch_bringup'), 'launch', 'koch.launch.py'])),
            launch_arguments={'port_name': lc('koch_port'), 'use_mock_hardware': lc('koch_mock'),
                              'mode': 'leader', 'rviz': 'false'}.items(),
            condition=IfCondition(lc('koch'))),
    ])
