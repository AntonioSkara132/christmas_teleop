#!/usr/bin/env python3
"""Extruder test window: HOLD TO EXTRUDE publishes /extruder/flow at 50 Hz while the button (or SPACE) is held,
with the flow from the slider; releasing it sends 0. Buttons call the extruder node's services; the window shows
its status, plunger position and motor load.

  ros2 run christmas_extruder extruder_button.py          (needs extruder_node.py running, real or sim:=true)

Releasing the button, the pointer leaving it or the window losing focus all stop the flow; if this window dies,
the extruder node stops by itself after flow_timeout (0.3 s).
"""
import threading
import tkinter as tk

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger


class Button(Node):
    def __init__(self):
        super().__init__('extruder_button')
        self.pub = self.create_publisher(Float32, '/extruder/flow', 10)
        self.status, self.pos_mm, self.load = '(no extruder node)', 0.0, 0.0
        self.create_subscription(String, '/extruder/status', lambda m: setattr(self, 'status', m.data), 10)
        self.create_subscription(JointState, '/extruder/state', self.on_state, 10)
        self.srv_clients = {n: self.create_client(Trigger, f'/extruder/{n}') for n in ('stop', 'reset', 'prime', 'retract', 'set_full')}
        self.held, self.flow = False, 1.0
        self.reply = ''
        self.create_timer(0.02, self.tick)

    def on_state(self, m):
        if m.position:
            self.pos_mm = m.position[0] * 1000.0
        if m.effort:
            self.load = m.effort[0]

    def tick(self):
        if self.held:
            self.pub.publish(Float32(data=float(self.flow)))

    def call(self, name):
        c = self.srv_clients[name]
        if not c.service_is_ready():
            self.reply = f'/extruder/{name}: no extruder node'
            return
        fut = c.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: setattr(self, 'reply', f'{name}: {f.result().message}' if f.result() else f'{name}: failed'))


def main():
    rclpy.init()
    node = Button()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    root = tk.Tk(); root.title('Christmas extruder')
    flow = tk.DoubleVar(value=1.0)
    tk.Label(root, text='flow (1.0 = nominal)').pack(pady=(8, 0))
    tk.Scale(root, from_=0.1, to=2.0, resolution=0.1, orient='horizontal', length=320, variable=flow).pack()
    btn = tk.Button(root, text='HOLD TO EXTRUDE\n(mouse or SPACE)', bg='#c2185b', fg='white', activebackground='#e91e63',
                    font=('Sans', 18, 'bold'), height=3)
    btn.pack(fill='x', padx=10, pady=8)

    def press(_e=None):
        node.flow, node.held = flow.get(), True

    def release(_e=None):
        if node.held:
            node.held = False
            for _ in range(3):
                node.pub.publish(Float32(data=0.0))

    btn.bind('<ButtonPress-1>', press); btn.bind('<ButtonRelease-1>', release); btn.bind('<Leave>', release)
    root.bind('<KeyPress-space>', press); root.bind('<KeyRelease-space>', release); root.bind('<FocusOut>', release)
    row = tk.Frame(root); row.pack(pady=4)
    for name, label in (('prime', 'Prime'), ('retract', 'Retract'), ('set_full', 'Set full'), ('reset', 'Reset')):
        tk.Button(row, text=label, width=9, command=lambda n=name: node.call(n)).pack(side='left', padx=3)
    tk.Button(root, text='STOP (ESC)', bg='#b71c1c', fg='white', font=('Sans', 14, 'bold'),
              command=lambda: (release(), node.call('stop'))).pack(fill='x', padx=10, pady=6)
    root.bind('<Escape>', lambda e: (release(), node.call('stop')))
    info = tk.Label(root, font=('Sans', 12), justify='left'); info.pack(pady=4)
    reply = tk.Label(root, font=('Sans', 10), fg='#555'); reply.pack(pady=(0, 8))

    def refresh():
        if node.held:
            node.flow = flow.get()
        info.config(text=f'status: {node.status}\nplunger: {node.pos_mm:7.2f} mm   load: {node.load:4.0f} %'
                         + ('\nSENDING flow %.1f' % node.flow if node.held else ''))
        reply.config(text=node.reply)
        root.after(100, refresh)

    root.protocol('WM_DELETE_WINDOW', lambda: (release(), root.destroy()))
    refresh()
    root.mainloop()
    release()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
