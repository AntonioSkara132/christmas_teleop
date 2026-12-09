# christmas_extruder

Piping extruder for cookie decoration: a Dynamixel MX-64 pushes a cartridge's plunger through gears and a rack.
The package has the driver node, a test window with a hold-to-extrude button, and the tool model.

## Requirements

Software:

- ROS 2 Jazzy (`rclpy`, `std_msgs`, `std_srvs`, `sensor_msgs`, `launch`, `launch_ros`, `xacro`)
- `dynamixel_sdk` and `python3-serial`, for the real servo only (`sim:=true` runs without them)
- `python3-tk`, for the test window only

```bash
rosdep install --from-paths src/christmas_extruder --ignore-src -y
# or
sudo apt install ros-jazzy-dynamixel-sdk python3-serial python3-tk ros-jazzy-xacro
```

Hardware (not needed with `sim:=true`):

- Dynamixel MX-64: protocol 1.0, 1 Mbps, ID 2, wheel mode
- USB serial adapter for the servo bus (U2D2 or similar) and the servo's 12 V supply
- Read/write access to the serial port (root, or membership of the `dialout` group)
- A display for the test window

## Build

```bash
colcon build --symlink-install --packages-select christmas_extruder
source install/setup.bash
```

## Run without hardware

```bash
ros2 launch christmas_extruder extruder.launch.py sim:=true
ros2 run christmas_extruder extruder_button.py      # second terminal
```

Hold the button (or SPACE) to extrude at the flow set by the slider. Releasing it stops the flow and starts the
anti-drip retract. The window shows the status, plunger position and motor load, and has buttons for the services.

## Run with the servo

```bash
ros2 launch christmas_extruder extruder.launch.py port:=/dev/ttyUSB1
```

- Always pass `port:=`. The launch argument defaults to `/dev/ttyUSB0` and takes precedence over the `port` in
  `config/extruder.yaml`. A `/dev/serial/by-id/...` path stays the same when the adapter is re-plugged.
- A servo that is not in wheel mode is left alone. Set `configure_wheel_mode: true` in the config once to let the
  node write wheel mode to the servo's EEPROM.
- After a refill call `/extruder/set_full`. The node stops as `empty` after `max_travel_mm` of plunger travel.

## Interface

Publish `std_msgs/Float32` on `/extruder/flow` continuously: 0 is off, 1.0 is nominal flow. After `flow_timeout`
(0.3 s) without a message the node treats the flow as 0.

```bash
ros2 topic pub -r 50 /extruder/flow std_msgs/msg/Float32 "{data: 1.0}"
```

| Topic | Type | Content |
|---|---|---|
| `/extruder/flow` (in) | `std_msgs/Float32` | 0 = off, 1.0 = nominal flow |
| `/extruder/state` | `sensor_msgs/JointState` | plunger position [m], velocity [m/s], motor load [% of max torque] |
| `/extruder/current` | `std_msgs/Float32` | motor current [mA] |
| `/extruder/status` | `std_msgs/String` | `idle`, `boost`, `extruding`, `retracting`, `priming`, `stopped`, `empty`, `jammed`, `no servo` |

Services, all `std_srvs/srv/Trigger`:

| Service | Effect |
|---|---|
| `/extruder/stop` | Stop and stay stopped until reset |
| `/extruder/reset` | Clear a `stopped`, `empty` or `jammed` state |
| `/extruder/prime` | Push at the boost speed for `prime_time` |
| `/extruder/retract` | One retract |
| `/extruder/set_full` | Set the plunger position to 0 |

```bash
ros2 service call /extruder/prime std_srvs/srv/Trigger
```

## Settings

`config/extruder.yaml`:

- Speed profile: `feed_speed`, `boost_speed`, `boost_time`, `retract_speed`, `retract_time`, `prime_time`
- Protection: `flow_timeout`, `max_travel_mm`, `load_limit`, `load_time`
- Mechanics, measured on the tool on 2026-12-08: `mm_per_rev`, `push_direction`, `max_travel_mm`. Measure them
  again if the gearing, the motor mounting or the cartridge changes; the end-of-travel protection depends on them.

## Tool model

`urdf/christmas_extruder_macro.xacro` defines the `piping_extruder` macro (`prefix`, `parent`, `yaw`) with a
`piping_tcp` frame at the nozzle tip. Check the tip offset with a touch test before drawing.
