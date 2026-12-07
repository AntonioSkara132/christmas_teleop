#!/usr/bin/env python3
"""Koch leader -> Piper follower through MoveIt Servo, in joint space.

Same mapping and clutch as koch_piper_teleop.py, but the Piper is moved by MoveIt Servo, which keeps it
inside its joint limits and away from self-collision and from the planning-space objects (walls, table).

Command path
  Koch target -> joint velocities (P-control on the mock state) -> Servo (~/delta_joint_cmds, JointJog)
  -> arm_controller (vendor JointTrajectoryController, mock hardware) -> control/joint_states
  -> Piper driver, which only acts on it while its control_enable gate is open.

The node opens the driver's gate only while the clutch is held and it is ENGAGED, and closes it on release
or on a fault. Before engaging, it moves the mock (gate closed) to the Piper's measured pose, so the Piper
starts from where it is and nothing jumps. While idle, Servo is paused.

  relative mode (default): target_j = piper_j_at_press + sign_j * scale_j * (koch_j - koch_j_at_press)
  absolute mode:           target_j = offset_j + sign_j * scale_j * koch_j
  velocity sent to Servo:  clip(gain * (target - mock), -max_velocity, max_velocity)
  gripper:                 trigger angle -> width, sent to gripper_controller directly (not checked by Servo)

FAULT (gate closed until the clutch is released) when
  * the Koch, Piper or mock joint states stop arriving,
  * the Piper is further than max_tracking_error from the mock (blocked, or not following).

dry_run: the gate is never opened. The mock (and RViz) moves, the real Piper does not.
"""
import numpy as np
import rclpy
from control_msgs.msg import JointJog
from moveit_msgs.msg import ServoStatus
from moveit_msgs.srv import ServoCommandType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

PIPER_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']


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


class KochPiperServo(Node):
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
        self.gain = float(p('gain', 8.0))
        self.vmax = np.array(p('max_velocity', [1.0, 1.0, 1.0, 2.0, 2.0, 2.0]), float)
        self.use_gripper = bool(p('use_gripper', True))
        self.trigger_name = p('koch_trigger', 'koch_gripper')
        self.trigger_closed, self.trigger_open = float(p('trigger_closed', 0.0)), float(p('trigger_open', 0.6))
        self.gripper_max = float(p('gripper_max', 0.07))
        self.rate = float(p('rate', 100.0))
        self.engage_tolerance = float(p('engage_tolerance', 0.15))
        self.sync_tolerance = float(p('sync_tolerance', 0.02))
        self.max_tracking_error = float(p('max_tracking_error', 0.35))
        self.clutch_timeout = float(p('clutch_timeout', 0.3))
        self.state_timeout = float(p('state_timeout', 0.25))
        self.dry_run = bool(p('dry_run', True))
        koch_topic = p('koch_joint_states', '/koch/joint_states')
        feedback_topic = p('piper_feedback', 'feedback/joint_states')
        mock_topic = p('mock_joint_states', 'control/joint_states')
        servo = p('servo_node', 'servo_node')
        gate = p('gate_service', 'control_enable')
        if self.mode not in ('relative', 'absolute'):
            raise ValueError("mode must be 'relative' or 'absolute'")
        for name, arr in (('koch_joints', self.koch_names), ('signs', self.signs), ('scales', self.scales),
                          ('offsets', self.offsets), ('piper_lower', self.lower), ('piper_upper', self.upper),
                          ('max_velocity', self.vmax)):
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
        self.create_subscription(JointState, mock_topic, lambda m: self.mock.update(m, self._now()), 10)
        self.create_subscription(Bool, '/teleop/clutch', self._clutch_cb, 10)
        self.create_subscription(ServoStatus, f'{servo}/status', self._servo_status_cb, 10)
        self.jog_pub = self.create_publisher(JointJog, f'{servo}/delta_joint_cmds', 10)
        self.arm_pub = self.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 10)
        self.grip_pub = self.create_publisher(JointTrajectory, 'gripper_controller/joint_trajectory', 10)
        self.status_pub = self.create_publisher(String, '/teleop/status', 10)
        self.pause_cli = self.create_client(SetBool, f'{servo}/pause_servo')
        self.type_cli = self.create_client(ServoCommandType, f'{servo}/switch_command_type')
        self.gate_cli = self.create_client(SetBool, gate)

        self.clutch, self.clutch_time = False, -1e9
        self.state, self.reason = 'IDLE', 'waiting for the clutch'
        self.servo_paused = None          # last value sent
        self.gate_open = None             # last value confirmed by the driver
        self.gate_pending = None          # value of a request still in flight
        self.servo_msg = ''
        self.K0 = self.P0 = None
        self.err = 0.0
        self.step_count = 0
        self.create_timer(1.0 / self.rate, self._step)
        self.create_timer(0.2, self._status)
        pairs = ', '.join(f'{j}<-{k or "hold"}' for j, k in zip(PIPER_JOINTS, self.koch_names))
        self.get_logger().info(f'{self.mode} mapping through MoveIt Servo: {pairs}; '
                               f'gripper<-{self.trigger_name if self.use_gripper else "off"}; '
                               + ('DRY RUN: the driver gate stays closed' if self.dry_run else 'LIVE: the Piper will move'))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _clutch_cb(self, msg):
        self.clutch, self.clutch_time = bool(msg.data), self._now()

    def _servo_status_cb(self, msg):
        self.servo_msg = '' if msg.code == 0 else msg.message

    # ---- services
    def _pause_servo(self, pause):
        if self.servo_paused is pause or not self.pause_cli.service_is_ready():
            return
        self.pause_cli.call_async(SetBool.Request(data=pause))
        if not pause and self.type_cli.service_is_ready():
            self.type_cli.call_async(ServoCommandType.Request(command_type=ServoCommandType.Request.JOINT_JOG))
        self.servo_paused = pause

    def _set_gate(self, open_):
        """Ask the driver to open/close its control gate. Returns True once the driver has confirmed open_."""
        if self.gate_open is open_:
            return True
        if self.gate_pending is not None or not self.gate_cli.service_is_ready():
            return False
        self.gate_pending = open_
        fut = self.gate_cli.call_async(SetBool.Request(data=open_))

        def done(f, v=open_):
            self.gate_pending = None
            if f.result() is not None and f.result().success:
                self.gate_open = v
        fut.add_done_callback(done)
        return False

    def _stop(self):
        """Close the gate and pause Servo."""
        self._set_gate(False)
        self._pause_servo(True)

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

    def _trajectory(self, pub, names, positions, seconds):
        msg = JointTrajectory(joint_names=names)
        msg.points.append(JointTrajectoryPoint(positions=[float(x) for x in positions],
                                               time_from_start=Duration(seconds=seconds).to_msg()))
        pub.publish(msg)

    def _set_state(self, state, reason):
        if (state, reason) != (self.state, self.reason):
            if state == 'FAULT':                      # rclpy allows one severity per logging call site
                self.get_logger().error(f'{state}: {reason}')
            else:
                self.get_logger().info(f'{state}: {reason}')
        self.state, self.reason = state, reason

    def _status(self):
        gate = {True: 'open', False: 'closed', None: 'unknown'}[self.gate_open]
        text = (f'{self.state} | {self.reason} | gate {gate} | Piper off the command by {np.degrees(self.err):.1f} deg'
                + (f' | Servo: {self.servo_msg}' if self.servo_msg else '') + (' | DRY RUN' if self.dry_run else ''))
        self.status_pub.publish(String(data=text))

    # ---- control loop
    def _step(self):
        now = self._now()
        self.step_count += 1
        held = self.clutch and now - self.clutch_time <= self.clutch_timeout
        piper_ok = self.piper.fresh(now, self.state_timeout) and self.piper.get(PIPER_JOINTS) is not None
        koch_ok = self.koch.fresh(now, self.state_timeout) and self.koch.get(self.koch_used) is not None
        mock_ok = self.mock.fresh(now, self.state_timeout) and self.mock.get(PIPER_JOINTS) is not None

        if not held:
            self._stop()
            self._set_state('IDLE', 'waiting for the clutch' if not self.clutch else 'clutch signal lost')
            return
        if self.state == 'FAULT':
            self._stop()
            return

        problem = None if piper_ok else 'no Piper joint states (driver running? piper_feedback topic?)'
        problem = problem or (None if koch_ok else f'no Koch joint states with {self.koch_used}')
        problem = problem or (None if mock_ok else 'no control/joint_states (vendor MoveIt launch running?)')
        problem = problem or (None if self.pause_cli.service_is_ready() else 'MoveIt Servo not running')
        if not self.dry_run:
            problem = problem or (None if self.gate_cli.service_is_ready()
                                  else 'no driver control_enable service (driver running?)')
        if problem:
            if self.state == 'ENGAGED':
                self._stop()
                self._set_state('FAULT', problem + ': release the clutch')
            else:
                self._set_state('IDLE', 'waiting: ' + problem)
            return

        piper, mock = self.piper.get(PIPER_JOINTS), self.mock.get(PIPER_JOINTS)
        self.err = float(np.max(np.abs(mock - piper)))

        if self.state != 'ENGAGED':
            # gate closed and Servo paused: put the mock on the Piper's measured pose, then engage
            gate_closed = (self.dry_run and not self.gate_cli.service_is_ready()) or self._set_gate(False)
            if not gate_closed:
                self._set_state('IDLE', 'waiting: closing the driver gate')
                return
            self._pause_servo(True)
            if self.err > self.sync_tolerance:
                if self.step_count % 5 == 0:
                    self._trajectory(self.arm_pub, PIPER_JOINTS, piper, 0.05)
                self._set_state('IDLE', 'waiting: moving the command to the Piper position')
                return
            if self.mode == 'absolute':
                target = self.offsets + self.signs * self.scales * self._koch_arm()
                off = np.where(self.mapped, np.abs(target - piper), 0.0)
                if off.max() > self.engage_tolerance:
                    j = int(off.argmax())
                    self._set_state('IDLE', f'move the Koch to the Piper pose: {PIPER_JOINTS[j]} is '
                                            f'{np.degrees(off[j]):.0f} deg off (tolerance {np.degrees(self.engage_tolerance):.0f})')
                    return
            if not self.dry_run and not self._set_gate(True):
                self._set_state('IDLE', 'waiting: opening the driver gate')
                return
            self.K0, self.P0 = self._koch_arm(), piper.copy()
            self._pause_servo(False)
            self._set_state('ENGAGED', 'following')

        if self.err > self.max_tracking_error:
            self._stop()
            self._set_state('FAULT', f'Piper is {np.degrees(self.err):.0f} deg off its command: '
                                     'blocked or not following; release the clutch')
            return

        if self.mode == 'relative':
            target = self.P0 + self.signs * self.scales * (self._koch_arm() - self.K0)
        else:
            target = self.offsets + self.signs * self.scales * self._koch_arm()
        target = np.where(self.mapped, target, self.P0)        # unmapped joints hold their pose at press
        # keep clear of the limits, but a joint that started inside the margin is not pushed out of it on its own
        target = np.clip(target, np.minimum(self.lo, self.P0), np.maximum(self.hi, self.P0))
        vel = np.clip(self.gain * (target - mock), -self.vmax, self.vmax)

        jog = JointJog(joint_names=PIPER_JOINTS, velocities=[float(v) for v in vel])
        jog.header.stamp = self.get_clock().now().to_msg()
        self.jog_pub.publish(jog)
        if self.use_gripper and self.step_count % 5 == 0:
            self._trajectory(self.grip_pub, ['gripper'], [self._gripper_target()], 0.1)


def main(args=None):
    rclpy.init(args=args)
    node = KochPiperServo()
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
