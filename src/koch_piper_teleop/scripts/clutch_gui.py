#!/usr/bin/env python3
"""Clutch for koch_piper_teleop.py: a window with one hold-to-run button.

While the button (or the space bar, with the window focused) is held, /teleop/clutch is published True at
20 Hz. Releasing it, the window losing focus, or this program dying stops the stream, and koch_piper_teleop
stops the follower within its clutch_timeout (0.3 s). ESC releases as well.
The window also shows /teleop/status.
"""
import tkinter as tk

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

PERIOD_MS = 50


class Clutch(Node):
    def __init__(self):
        super().__init__('teleop_clutch_gui')
        self.pub = self.create_publisher(Bool, '/teleop/clutch', 10)
        self.status = 'no status yet: is koch_piper_teleop running?'
        self.create_subscription(String, '/teleop/status', lambda m: setattr(self, 'status', m.data), 10)
        self.held, self.release_job = False, None
        self.root = tk.Tk(); self.root.title('Teleoperation clutch')
        self.button = tk.Label(self.root, text='HOLD TO TELEOPERATE\n(mouse or space)', font=('Helvetica', 22, 'bold'),
                               bg='#444444', fg='white', width=26, height=4)
        self.button.pack(padx=12, pady=12)
        self.label = tk.Label(self.root, text=self.status, font=('Helvetica', 11), wraplength=460, justify='left')
        self.label.pack(padx=12, pady=(0, 12))
        self.button.bind('<ButtonPress-1>', lambda e: self.press())
        self.button.bind('<ButtonRelease-1>', lambda e: self.release())
        self.root.bind('<KeyPress-space>', lambda e: self.press())
        # a held key auto-repeats as release+press pairs: only believe a release that is not followed by a press
        self.root.bind('<KeyRelease-space>', lambda e: self.release(delay_ms=80))
        self.root.bind('<Escape>', lambda e: self.release())
        self.root.bind('<FocusOut>', lambda e: self.release())
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.after(PERIOD_MS, self.tick)

    def press(self):
        if self.release_job is not None:
            self.root.after_cancel(self.release_job); self.release_job = None
        self.held = True

    def release(self, delay_ms=0):
        if delay_ms:
            if self.release_job is None:
                self.release_job = self.root.after(delay_ms, self.release)
            return
        self.release_job = None
        if self.held:
            self.held = False
            self.pub.publish(Bool(data=False))

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.0)
        if self.held:
            self.pub.publish(Bool(data=True))
        engaged = self.status.startswith('ENGAGED'); fault = self.status.startswith('FAULT')
        self.button.config(bg='#b00020' if fault else '#1b8a3a' if engaged else '#b8860b' if self.held else '#444444')
        self.label.config(text=self.status)
        self.root.after(PERIOD_MS, self.tick)

    def close(self):
        self.pub.publish(Bool(data=False))
        self.root.destroy()


def main():
    rclpy.init()
    node = Clutch()
    try:
        node.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Bool(data=False))
            node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
