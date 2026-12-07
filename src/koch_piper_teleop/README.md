# koch_piper_teleop

Joint-space teleoperation: the **Koch leader** arm, moved by hand, drives an **AgileX Piper**.
Every Piper command passes through a ros2_control position controller whose controller_manager enforces the
Piper's joint position and velocity limits (`enforce_command_limits`).

Status: passes `test/closed_loop_test.py` against a simulated Piper. It has **not** run on the arms yet.

## How the command reaches the Piper

```
/koch/joint_states ──> koch_piper_teleop.py ──> /piper_teleop/position_controller/commands
                                                  │  controller_manager (/piper_teleop), mock Piper hardware,
                                                  │  enforce_command_limits: URDF position + velocity limits
                       /piper_teleop/joint_states <┘  (state of the mock = the limited command)
                                  │
     only while the clutch is held ┴──> /control/joint_states ──> agx_arm_ctrl ──> Piper (move_j)
```

The limits are in `urdf/piper_command_limits.urdf.xacro`: position limits are the Piper's own (pyAgxArm),
velocity limits are launch arguments (`v_base` 1.0 rad/s for joints 1-3, `v_wrist` 2.0 for 4-6, `v_gripper`
0.1 m/s). The node also clips its target 0.05 rad inside the position limits.

## Mapping

| Piper | Koch |
|---|---|
| joint1 (base yaw) | shoulder_pan |
| joint2 (shoulder) | shoulder_lift |
| joint3 (elbow) | elbow_flex |
| joint4 (forearm roll) | — holds its pose |
| joint5 (wrist pitch) | wrist_flex |
| joint6 (wrist roll) | wrist_roll |
| gripper (width) | trigger angle |

- **relative** (default): while the clutch is held the Piper moves by what the Koch moved since the press.
  No calibration needed; release, reposition the Koch, press again.
- **absolute**: `piper = offset + sign * scale * koch`. Needs `offsets`; on press it waits until the Koch is
  within `engage_tolerance` of the Piper pose (the status line says which joint is off).

`signs` are all +1 until checked on the arms. The trigger range (`trigger_closed`, `trigger_open`) is a
placeholder: read both ends from `ros2 topic echo /koch/joint_states`.

## It stops by itself

State `FAULT` (until the clutch is released) when the Koch or Piper joint states stop, or when the Piper is
more than `max_tracking_error` (0.35 rad) from its command. The clutch is a dead-man: `/teleop/clutch` True at
least every 0.3 s. The Piper then holds the last command it was sent.

It has no collision checking, and the clutch window is not an emergency stop.

## First run on the arms

1. Piper driver: `ros2 launch agx_arm_ctrl start_single_agx_arm.launch.py can_port:=can0 effector_type:=agx_gripper`
   (without a gripper: `effector_type:=none` and set `use_gripper: false`).
2. Koch + teleop, dry run: `ros2 launch koch_piper_teleop koch_piper_teleop.launch.py koch:=true`
   Hold the clutch, move one Koch joint at a time, and watch `ros2 topic echo /koch_piper_teleop/preview`.
   Flip `signs` until each Piper joint turns the way you want. Squeeze the trigger and set the trigger range.
3. Live, slow: `... dry_run:=false v_base:=0.3 v_wrist:=0.5`, Piper clear of everything.
4. Raise `v_base` / `v_wrist`.

## Checking without the arms

```bash
export ROS_DOMAIN_ID=77
ros2 launch koch_piper_teleop koch_piper_teleop.launch.py dry_run:=false clutch_gui:=false &
ros2 run koch_piper_teleop fake_piper.py &
ros2 run koch_piper_teleop closed_loop_test.py
```

## MoveIt Servo version (keeps the Piper inside a planning space)

`koch_piper_servo.launch.py` runs the same mapping and clutch, but the Piper is moved by MoveIt Servo.
Before every step Servo checks the joint limits, self-collision and the boxes in
`config/planning_space.yaml` (table, walls, ceiling), and slows down and then stops before contact.
The old version (`koch_piper_teleop.launch.py`, ros2_control limits only) still works.

    ros2 launch koch_piper_teleop koch_piper_servo.launch.py real:=false     # no Piper: mock, watch in RViz
    ros2 launch koch_piper_teleop koch_piper_servo.launch.py                 # real Piper, dry run
    ros2 launch koch_piper_teleop koch_piper_servo.launch.py dry_run:=false  # real Piper moves
    ... koch:=true                                                           # also start the Koch leader

This launch starts the Piper driver and the vendor MoveIt itself; do not run
`start_single_agx_arm(_moveit).launch.py` next to it. The driver starts with its control gate closed
(it ignores `control/joint_states`). On a clutch press the node moves the MoveIt mock to the Piper's
measured pose, then opens the gate; on release or a fault it closes the gate and pauses Servo.
With `dry_run` the gate never opens: the mock and RViz move, the Piper does not.

The planning-space boxes are placeholders: measure your table and space and edit
`config/planning_space.yaml` (metres, box centres, frame `base_link`). `allowed_contacts` lists pairs that
may touch, such as the table and the base standing on it. Servo settings (thresholds, limit margin) are in
`config/piper_servo.yaml`; the gain and per-joint speed limits are in `config/koch_to_piper.yaml`.
