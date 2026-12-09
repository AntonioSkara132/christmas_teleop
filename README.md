# christmas_teleop

Teleoperation of an AgileX **Piper** with a **Koch v1.1 leader** arm, ROS 2 Jazzy.

| Package | What it does |
|---|---|
| `src/koch_description` | Koch URDF and meshes, ros2_control with `dynamixel_hardware_interface` |
| `src/koch_bringup` | Starts the Koch and publishes `/koch/joint_states` |
| `src/koch_piper_teleop` | Maps Koch joints onto the Piper, with a clutch; details in its [README](src/koch_piper_teleop/README.md) |
| `src/christmas_extruder` | Piping extruder tool: model, and the Dynamixel MX-64 driver that turns `/extruder/flow` into plunger speed |
| `src/agx_arm_ros` | Piper driver, git submodule of [agilexrobotics/agx_arm_ros](https://github.com/agilexrobotics/agx_arm_ros) |

## Install

```bash
git clone --recursive https://github.com/AntonioSkara132/christmas_teleop.git ~/christmas_ws
cd ~/christmas_ws

# Piper SDK and the driver's dependencies
pip3 install --break-system-packages git+https://github.com/agilexrobotics/pyAgxArm.git
bash src/agx_arm_ros/scripts/agx_arm_install_deps.sh

# Koch (Dynamixel) and everything else
sudo apt install ros-jazzy-dynamixel-hardware-interface ros-jazzy-moveit-servo
rosdep install --from-paths src --ignore-src -y

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

1. Connect the Piper's CAN adapter and bring the bus up:
   `bash src/agx_arm_ros/scripts/can_activate.sh can0 1000000`
2. Plug in the Koch's U2D2. The launch files expect `/dev/u2d2`; pass `koch_port:=/dev/ttyUSB0` for a different port.
3. Start the teleop. The default is a dry run: RViz moves but the Piper does not.
   ```bash
   ros2 launch koch_piper_teleop koch_piper_servo.launch.py koch:=true
   ```
4. Hold the clutch in the clutch window and move the Koch. When the directions look right, let the Piper move:
   ```bash
   ros2 launch koch_piper_teleop koch_piper_servo.launch.py koch:=true dry_run:=false
   ```

This launch starts the Piper driver itself, so do not also run `start_single_agx_arm.launch.py`.
To try it without hardware, use `real:=false koch_mock:=true`.
Before the first live run, measure the table and walls and edit `src/koch_piper_teleop/config/planning_space.yaml`.
