#!/usr/bin/env python3
"""Stand-in for the agx_arm_ctrl driver, for testing without the Piper: takes control/joint_states like the
driver does (move_j: go to the position) and publishes feedback/joint_states. Each joint moves towards its last
command at up to max_speed rad/s (the real arm's own speed, not the teleop limit)."""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper']


class FakePiper(Node):
    def __init__(self):
        super().__init__('fake_piper')
        self.q = np.array(self.declare_parameter('start', [0.0, 0.6, -0.6, 0.0, 0.3, 0.0, 0.0]).value, float)
        self.max_speed = float(self.declare_parameter('max_speed', 3.0).value)
        self.goal = self.q.copy()
        self.pub = self.create_publisher(JointState, '/feedback/joint_states', 10)
        self.create_subscription(JointState, '/control/joint_states', self._cmd, 10)
        self.dt = 1.0 / 200
        self.create_timer(self.dt, self._tick)

    def _cmd(self, msg):
        for n, x in zip(msg.name, msg.position):
            if n in NAMES:
                self.goal[NAMES.index(n)] = abs(x) if n == 'gripper' else x

    def _tick(self):
        step = np.clip(self.goal - self.q, -self.max_speed * self.dt, self.max_speed * self.dt)
        self.q += step
        msg = JointState(); msg.header.stamp = self.get_clock().now().to_msg()
        msg.name, msg.position = NAMES, [float(x) for x in self.q]
        self.pub.publish(msg)


def main():
    rclpy.init(); n = FakePiper()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
