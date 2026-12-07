#!/usr/bin/env python3
"""Closed-loop check of koch_piper_teleop against fake_piper.py, with a scripted Koch.

Start first (same ROS_DOMAIN_ID, one the lab does not use):
  ros2 launch koch_piper_teleop koch_piper_teleop.launch.py dry_run:=false clutch_gui:=false
  ros2 run koch_piper_teleop fake_piper.py
then run this. It prints one PASS / FAIL line per property, with default config (relative mode, all signs +1,
v_base 1.0 rad/s)."""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

KOCH = ['koch_shoulder_pan', 'koch_shoulder_lift', 'koch_elbow_flex', 'koch_wrist_flex', 'koch_wrist_roll', 'koch_gripper']
PIPER = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'gripper']


class Test(Node):
    def __init__(self):
        super().__init__('koch_piper_closed_loop_test')
        self.k = np.zeros(6); self.koch_on = True; self.clutch = False
        self.piper, self.hist, self.status = None, [], ''
        self.kpub = self.create_publisher(JointState, '/koch/joint_states', 10)
        self.cpub = self.create_publisher(Bool, '/teleop/clutch', 10)
        self.create_subscription(JointState, '/feedback/joint_states', self._fb, 10)
        self.create_subscription(String, '/teleop/status', lambda m: setattr(self, 'status', m.data), 10)
        self.create_timer(0.01, self._tick)

    def _fb(self, m):
        q = dict(zip(m.name, m.position)); self.piper = np.array([q[n] for n in PIPER])
        self.hist.append((time.monotonic(), self.piper.copy()))

    def _tick(self):
        if self.koch_on:
            m = JointState(); m.header.stamp = self.get_clock().now().to_msg()
            m.name, m.position = KOCH, [float(x) for x in self.k]; self.kpub.publish(m)
        if self.clutch:
            self.cpub.publish(Bool(data=True))

    def run(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def ramp(self, i, delta, seconds):
        start = self.k[i]; t0 = time.monotonic()
        while (f := (time.monotonic() - t0) / seconds) < 1.0:
            self.k[i] = start + f * delta; self.run(0.01)
        self.k[i] = start + delta; self.run(0.01)

    def max_speed(self, j, since):
        h = [(t, q[j]) for t, q in self.hist if t >= since]      # averaged over 0.1 s (20 feedback samples)
        return max(abs(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(h[:-20], h[20:]))


results = []


def check(name, ok, detail):
    results.append(ok); print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)


def main():
    rclpy.init(); t = Test()
    t.run(3.0)
    if t.piper is None:
        print('no /feedback/joint_states: is fake_piper.py running?'); return 1
    start = t.piper.copy()

    t.ramp(0, 0.4, 1.0); t.run(0.5)
    check('nothing moves before the clutch', np.abs(t.piper - start).max() < 1e-3, f'max change {np.abs(t.piper - start).max():.4f} rad')

    t.clutch = True; t.run(1.0)
    check('engaging does not jump', np.abs(t.piper - start).max() < 0.01, f'{np.abs(t.piper - start).max():.4f} rad; status: {t.status}')

    t.ramp(0, 0.3, 1.5); t.run(1.0)
    d = t.piper[0] - start[0]
    check('joint1 follows shoulder_pan', abs(d - 0.3) < 0.02, f'Koch +0.300, Piper {d:+.3f} rad')
    check('joint4 (unmapped) holds', abs(t.piper[3] - start[3]) < 1e-3, f'{t.piper[3] - start[3]:+.4f} rad')

    t0 = time.monotonic(); t.k[0] += 1.0; t.run(2.0)
    v = t.max_speed(0, t0)
    check('velocity limit (v_base 1.0 rad/s, 0.1 s average)', v <= 1.05, f'Koch jumped 1.0 rad, Piper peak {v:.2f} rad/s')
    check('...and still arrives', abs(t.piper[0] - (start[0] + 1.3)) < 0.02, f'joint1 at {t.piper[0]:.3f}, expected {start[0] + 1.3:.3f}')

    t.ramp(2, 1.5, 1.5); t.run(1.5)
    check('position limit (joint3 <= 0 - margin)', t.piper[2] <= -0.05 + 1e-3, f'Koch elbow +1.5 from {start[2]:.2f}, joint3 at {t.piper[2]:.3f}')
    t.ramp(2, -1.5, 1.5); t.run(1.5)

    t.k[5] = 0.3; t.run(1.5)
    check('trigger drives the gripper', abs(t.piper[6] - 0.035) < 0.002, f'trigger 0.3 rad -> width {t.piper[6]:.4f} m (expected 0.035)')

    t.clutch = False; t.run(0.5); held = t.piper.copy()
    t.ramp(1, 0.5, 1.0); t.run(0.5)
    check('release stops it; Koch moves freely', np.abs(t.piper - held).max() < 1e-3, f'moved {np.abs(t.piper - held).max():.4f} rad after release')

    t.clutch = True; t.run(1.0)
    check('re-press from a new Koch pose does not jump', np.abs(t.piper - held).max() < 0.01, f'{np.abs(t.piper - held).max():.4f} rad')

    t.koch_on = False; t.run(0.6); stopped = t.piper.copy(); t.run(1.0)
    check('Koch stream lost -> FAULT and stop', t.status.startswith('FAULT') and np.abs(t.piper - stopped).max() < 1e-3,
          f'status: {t.status[:60]}')
    t.clutch = False; t.koch_on = True; t.run(0.5)
    print(f'{sum(results)}/{len(results)} passed'); rclpy.shutdown()
    return 0 if all(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
