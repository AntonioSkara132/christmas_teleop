#!/usr/bin/env python3
"""Koch leader -> Piper follower, in joint space.

The operator moves the Koch leader by hand. While the clutch is held, each Piper joint follows one Koch
joint (or holds still), and the Koch trigger opens and closes the Piper gripper.

  relative mode (default): piper_j = piper_j_at_press + sign_j * scale_j * (koch_j - koch_j_at_press)
  absolute mode:           piper_j = offset_j + sign_j * scale_j * koch_j
  gripper:                 width   = linear map of the trigger angle, trigger_closed -> 0, trigger_open -> gripper_max

The target goes to a ros2_control JointGroupPositionController (/piper_teleop/position_controller/commands).
Its controller_manager runs with enforce_command_limits, so the URDF position and velocity limits of
piper_command_limits.urdf.xacro clamp and rate-limit the command, on a mock hardware. The mock's state (the
limited command, from /piper_teleop/joint_states) is what is sent to the Piper driver, on control/joint_states,
and only while the clutch is held and the node is ENGAGED.

While not engaged, the node keeps the mock at the Piper's measured position, so pressing the clutch starts
from where the Piper is and nothing jumps. In absolute mode it also waits on press until the Koch is within
engage_tolerance of the Piper's pose.

It stops forwarding (state FAULT until the clutch is released) when
  * the Koch or Piper joint states stop arriving,
  * the Piper is further than max_tracking_error from the command it was sent (blocked, or not following).
The Piper then holds the last command, which is never more than one control step from its limited path.

Topics
  in   /teleop/clutch                 std_msgs/Bool    True at least every clutch_timeout s
  in   <koch_joint_states>            sensor_msgs/JointState
  in   <piper_feedback>               sensor_msgs/JointState   (driver's feedback/joint_states)
  in   /piper_teleop/joint_states     sensor_msgs/JointState   (limited command, from the mock)
  out  /piper_teleop/position_controller/commands   std_msgs/Float64MultiArray
  out  <piper_command>                sensor_msgs/JointState   (driver's control/joint_states; ~/preview with dry_run)
  out  /teleop/status                 std_msgs/String
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String

PIPER_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
ALL_JOINTS = PIPER_JOINTS + ['gripper']


class Stream:
    """Latest positions of a JointState topic, by name, and when they last arrived."""

    def __init__(self):
        self.pos, self.time = {}, None

    def update(self, msg, now):
        self.pos.update(zip(msg.name, msg.position)); self.time = now

    def fresh(self, now, timeout):
        return self.time is not None and now - self.time <= timeout

    def get(self, names):
        if any(n not in self.pos for n in names):
            return None
        return np.array([self.pos[n] for n in names], float)


class KochPiperTeleop(Node):
    def __init__(self):
        super().__init__('koch_piper_teleop')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.mode = p('mode', 'relative')
        self.koch_names = list(p('koch_joints', ['koch_shoulder_pan', 'koch_shoulder_lift', 'koch_elbow_flex', '',
                                                 'koch_wrist_flex', 'koch_wrist_roll']))
        self.signs = np.array(p('signs', [1.0] * 6), float)
        self.scales = np.array(p('scales', [1.0] * 6), float)
        self.offsets = np.array(p('offsets', [0.0] * 6), float)
        self.lower = np.array(p('piper_lower', [-2.617994, 0.0, -2.96706, -1.74533, -1.22173, -2.96706]), float)
        self.upper = np.array(p('piper_upper', [2.617994, 3.141593, 0.0, 1.74533, 1.22173, 2.96706]), float)
        self.margin = float(p('limit_margin', 0.05))
        self.use_gripper = bool(p('use_gripper', True))
        self.trigger_name = p('koch_trigger', 'koch_gripper')
        self.trigger_closed, self.trigger_open = float(p('trigger_closed', 0.0)), float(p('trigger_open', 0.6))
        self.gripper_max, self.gripper_force = float(p('gripper_max', 0.07)), float(p('gripper_force', 1.0))
        self.rate = float(p('rate', 100.0))
        self.engage_tolerance = float(p('engage_tolerance', 0.15))
        self.sync_tolerance = float(p('sync_tolerance', 0.02))
        self.max_tracking_error = float(p('max_tracking_error', 0.35))
        self.clutch_timeout = float(p('clutch_timeout', 0.3))
        self.state_timeout = float(p('state_timeout', 0.25))
        self.dry_run = bool(p('dry_run', True))
        koch_topic = p('koch_joint_states', '/koch/joint_states')
        feedback_topic = p('piper_feedback', '/feedback/joint_states')
        command_topic = p('piper_command', '/control/joint_states')
        if self.mode not in ('relative', 'absolute'):
            raise ValueError("mode must be 'relative' or 'absolute'")
        for name, arr in (('koch_joints', self.koch_names), ('signs', self.signs), ('scales', self.scales),
                          ('offsets', self.offsets), ('piper_lower', self.lower), ('piper_upper', self.upper)):
            if len(arr) != 6:
                raise ValueError(f'{name} needs one value per Piper joint (6)')
        if not np.all(np.abs(self.signs) == 1.0):
            raise ValueError('signs must be +1 or -1')
        self.mapped = np.array([bool(n) for n in self.koch_names])
        self.koch_used = [n for n in self.koch_names if n] + ([self.trigger_name] if self.use_gripper else [])
        self.lo, self.hi = self.lower + self.margin, self.upper - self.margin

        self.koch, self.piper, self.mock = Stream(), Stream(), Stream()
        self.create_subscription(JointState, koch_topic, lambda m: self.koch.update(m, self._now()), 10)
        self.create_subscription(JointState, feedback_topic, lambda m: self.piper.update(m, self._now()), 10)
        self.create_subscription(JointState, '/piper_teleop/joint_states', lambda m: self.mock.update(m, self._now()), 10)
        self.create_subscription(Bool, '/teleop/clutch', self._clutch_cb, 10)
        self.controller_pub = self.create_publisher(Float64MultiArray, '/piper_teleop/position_controller/commands', 10)
        out = '~/preview' if self.dry_run else command_topic
        self.command_pub = self.create_publisher(JointState, out, 10)
        self.status_pub = self.create_publisher(String, '/teleop/status', 10)

        self.clutch, self.clutch_time = False, -1e9
        self.state, self.reason = 'IDLE', 'waiting for the clutch'
        self.K0 = self.P0 = None
        self.err = 0.0
        self.create_timer(1.0 / self.rate, self._step)
        self.create_timer(0.2, self._status)
        pairs = ', '.join(f'{j}<-{k or "hold"}' for j, k in zip(PIPER_JOINTS, self.koch_names))
        self.get_logger().info(f'{self.mode} mapping: {pairs}; gripper<-{self.trigger_name if self.use_gripper else "off"}; '
                               + ('DRY RUN: commands go to ~/preview only' if self.dry_run else f'commanding {out}'))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _clutch_cb(self, msg):
        self.clutch, self.clutch_time = bool(msg.data), self._now()

    # ---- helpers
    def _koch_arm(self):
        v = np.zeros(6)
        for i, n in enumerate(self.koch_names):
            if n:
                v[i] = self.koch.pos[n]
        return v

    def _gripper_target(self):
        t = self.koch.pos[self.trigger_name]
        frac = (t - self.trigger_closed) / (self.trigger_open - self.trigger_closed)
        return float(np.clip(frac, 0.0, 1.0) * self.gripper_max)

    def _command_controller(self, q7):
        self.controller_pub.publish(Float64MultiArray(data=[float(x) for x in q7]))

    def _piper7(self):
        """Piper measured position as the 7 controller values; a missing gripper reads as closed."""
        arm = self.piper.get(PIPER_JOINTS)
        if arm is None:
            return None
        return np.append(arm, abs(self.piper.pos.get('gripper', 0.0)))

    def _set_state(self, state, reason):
        if (state, reason) != (self.state, self.reason):
            if state == 'FAULT':                      # rclpy allows one severity per logging call site
                self.get_logger().error(f'{state}: {reason}')
            else:
                self.get_logger().info(f'{state}: {reason}')
        self.state, self.reason = state, reason

    def _status(self):
        self.status_pub.publish(String(data=f'{self.state} | {self.reason} | Piper off its command by '
                                            f'{np.degrees(self.err):.1f} deg' + (' | DRY RUN' if self.dry_run else '')))

    # ---- control loop
    def _step(self):
        now = self._now()
        held = self.clutch and now - self.clutch_time <= self.clutch_timeout
        piper_ok = self.piper.fresh(now, self.state_timeout) and self._piper7() is not None
        koch_ok = self.koch.fresh(now, self.state_timeout) and self.koch.get(self.koch_used) is not None
        mock_ok = self.mock.fresh(now, self.state_timeout) and self.mock.get(ALL_JOINTS) is not None

        if not held or self.state == 'FAULT':
            if piper_ok:                                   # keep the mock on the real arm, ready for the next press
                self._command_controller(self._piper7())
            if not held:
                self._set_state('IDLE', 'waiting for the clutch' if not self.clutch else 'clutch signal lost')
            return

        problem = None if piper_ok else 'no Piper joint states (driver running? piper_feedback topic?)'
        problem = problem or (None if koch_ok else f'no Koch joint states with {self.koch_used}')
        problem = problem or (None if mock_ok else 'no /piper_teleop/joint_states (teleop controller_manager running?)')
        if problem:
            if self.state == 'ENGAGED':
                self._set_state('FAULT', problem + ': release the clutch')
            else:
                self._set_state('IDLE', 'waiting: ' + problem)
            return

        piper7, mock7 = self._piper7(), self.mock.get(ALL_JOINTS)
        if self.state != 'ENGAGED':
            self._command_controller(piper7)
            if np.max(np.abs(mock7[:6] - piper7[:6])) > self.sync_tolerance:
                self._set_state('IDLE', 'waiting: command not yet at the Piper position')
                return
            if self.mode == 'absolute':
                target = self.offsets + self.signs * self.scales * self._koch_arm()
                off = np.where(self.mapped, np.abs(target - piper7[:6]), 0.0)
                if off.max() > self.engage_tolerance:
                    j = int(off.argmax())
                    self._set_state('IDLE', f'move the Koch to the Piper pose: {PIPER_JOINTS[j]} is '
                                            f'{np.degrees(off[j]):.0f} deg off (tolerance {np.degrees(self.engage_tolerance):.0f})')
                    return
            self.K0, self.P0 = self._koch_arm(), piper7[:6].copy()
            self._set_state('ENGAGED', 'following')

        if self.mode == 'relative':
            arm = self.P0 + self.signs * self.scales * (self._koch_arm() - self.K0)
        else:
            arm = self.offsets + self.signs * self.scales * self._koch_arm()
        arm = np.where(self.mapped, arm, self.P0)              # unmapped joints hold their pose at press
        arm = np.clip(arm, self.lo, self.hi)
        grip = self._gripper_target() if self.use_gripper else piper7[6]
        self._command_controller(np.append(arm, grip))

        # forward the limited command (the mock's state), not the raw target
        self.err = float(np.max(np.abs(mock7[:6] - piper7[:6])))
        if self.err > self.max_tracking_error:
            self._set_state('FAULT', f'Piper is {np.degrees(self.err):.0f} deg off its command: '
                                     'blocked or not following; release the clutch')
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = PIPER_JOINTS + (['gripper'] if self.use_gripper else [])
        msg.position = [float(x) for x in (mock7 if self.use_gripper else mock7[:6])]
        msg.effort = [0.0] * 6 + ([self.gripper_force] if self.use_gripper else [])
        self.command_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = KochPiperTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except (Exception, KeyboardInterrupt):
            pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except KeyboardInterrupt:
                pass


if __name__ == '__main__':
    main()
