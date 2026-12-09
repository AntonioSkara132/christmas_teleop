#!/usr/bin/env python3
"""Christmas extruder: driver and flow controller for the piping extruder (Dynamixel MX-64 pushing the cartridge's
plunger through gears and a rack).

  /extruder/flow (std_msgs/Float32)  in   0 = off, 1.0 = nominal flow (the drawing program publishes it at 50 Hz)
  /extruder/state (sensor_msgs/JointState)  out  plunger position [m] (0 = cartridge full), velocity [m/s],
                                                 effort = motor load [% of max torque, + = pushing]
  /extruder/current (std_msgs/Float32)  out  motor current [mA]
  /extruder/status (std_msgs/String)  out  idle | boost | extruding | retracting | priming | stopped | empty | jammed
                                           | no servo

  services (std_srvs/Trigger): /extruder/stop (latched until reset), /extruder/reset, /extruder/prime (push at the
  boost speed for prime_time), /extruder/retract (one retract), /extruder/set_full (plunger position := 0, after a refill)

Speed profile (the one of the MX-64 frosting page / mx64_bridge.py), speeds in the servo's wheel-mode units
(0.114 rpm each, as in Dynamixel Wizard), measured on the motor (the plunger moves ~7x slower through the gears):
  flow 0 -> > 0:  BOOST   boost_speed for boost_time s (fills the nozzle quickly), then
                  FEED    feed_speed * flow while the flow stays > 0;
  flow > 0 -> 0:  RETRACT retract_speed backwards for retract_time s (anti-drip), then stop.
A new start during a retract goes straight to the boost; a stop during the boost goes straight to the retract.

Safety, in this order: STOP (latched), no flow message for flow_timeout s -> flow 0 (-> retract), end of travel
(max_travel_mm, 'empty', latched), motor load above load_limit for load_time s ('jammed', latched).

The MX-64 runs in WHEEL mode (protocol 1.0: CW and CCW angle limit 0, continuous rotation, speed control); the
plunger position is counted from the 12-bit position sensor (unwrapped every cycle, so any stroke length works).
A servo that is not in wheel mode is left alone unless configure_wheel_mode:=true (that writes its EEPROM).

sim:=true needs no hardware: the plunger is simulated, so the drawing chain can be tested in RViz.
"""
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

# MX-64, protocol 1.0 control table (addresses)
CW_LIMIT, CCW_LIMIT, TORQUE_ENABLE, MOVING_SPEED = 6, 8, 24, 32
PRESENT_POSITION = 36           # 36-43: position, speed, load, voltage, temperature (read in one go)
PRESENT_CURRENT = 68            # I = 4.5 mA * (value - 2048)
TICKS_PER_REV = 4096
RPM_PER_UNIT = 0.114            # wheel-mode speed unit
MAX_SPEED_UNITS = 1023
RESEND_S = 1.0                  # the speed register is rewritten when it changes, and at least this often


def signed11(v):
    """speed / load registers: bits 0-9 magnitude, bit 10 = CW"""
    return -(v & 0x3FF) if v & 0x400 else (v & 0x3FF)


class Extruder(Node):
    def __init__(self):
        super().__init__('christmas_extruder')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.sim = p('sim', False)
        self.port_name, self.baud, self.dxl_id = p('port', '/dev/ttyUSB0'), p('baud', 1000000), p('id', 2)
        self.configure = p('configure_wheel_mode', False)
        self.mm_per_rev = p('mm_per_rev', 0.0)            # plunger travel per motor revolution (after the gears)
        self.direction = p('push_direction', 1)           # +1: positive (CCW) motor rotation pushes the plunger
        self.feed_speed = p('feed_speed', 21)             # wheel units at flow = 1.0
        self.boost_speed, self.boost_time = p('boost_speed', 240), p('boost_time', 2.0)
        self.retract_speed, self.retract_time = p('retract_speed', 240), p('retract_time', 2.0)
        self.prime_time = p('prime_time', 2.0)
        self.max_motor_rpm = p('max_motor_rpm', 40.0)
        self.flow_timeout = p('flow_timeout', 0.3)
        self.max_travel = p('max_travel_mm', 80.0)        # full -> empty
        self.load_limit, self.load_time = p('load_limit', 80.0), p('load_time', 0.3)
        self.joint = p('joint_name', 'ur5e_piping_plunger')
        rate = p('rate', 50.0)
        if self.mm_per_rev <= 0.0:
            raise SystemExit('mm_per_rev is not set: how far the plunger moves per motor revolution (config/extruder.yaml)')
        self.max_units = min(MAX_SPEED_UNITS, int(self.max_motor_rpm / RPM_PER_UNIT))

        self.flow, self.flow_stamp = 0.0, 0.0
        self.pos_mm, self.vel_mms, self.load, self.current = 0.0, 0.0, 0.0, 0.0
        self.latched = ''                                 # stopped | empty | jammed: no motion until reset / set_full
        self.phase, self.phase_until = 'idle', 0.0        # idle | boost | feed | retract | prime
        self.overload_since = None
        self.last_ticks = None
        self.sent, self.sent_at = None, 0.0               # last speed register value written

        self.pub_state = self.create_publisher(JointState, '/extruder/state', 10)
        self.pub_status = self.create_publisher(String, '/extruder/status', 10)
        self.pub_current = self.create_publisher(Float32, '/extruder/current', 10)
        self.create_subscription(Float32, '/extruder/flow', self.on_flow, 10)
        for name, cb in (('stop', self.srv_stop), ('reset', self.srv_reset), ('prime', self.srv_prime),
                         ('retract', self.srv_retract), ('set_full', self.srv_set_full)):
            self.create_service(Trigger, f'/extruder/{name}', cb)

        self.dxl = None if self.sim else self.open_servo()
        self.t_last = time.monotonic()
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'christmas extruder ready ({"SIMULATED" if self.sim else f"MX-64 ID {self.dxl_id} on {self.port_name}"}): '
            f'boost {self.boost_speed} for {self.boost_time} s, feed {self.feed_speed} at flow 1, retract '
            f'{self.retract_speed} for {self.retract_time} s (wheel units, {RPM_PER_UNIT} rpm each); '
            f'{self.mm_per_rev} mm plunger per revolution')

    # ------------------------------------------------------------------ hardware
    def open_servo(self):
        from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
        self.ok = COMM_SUCCESS
        port, ph = PortHandler(self.port_name), PacketHandler(1.0)
        if not port.openPort() or not port.setBaudRate(self.baud):
            raise SystemExit(f'cannot open {self.port_name} at {self.baud} baud')
        for _attempt in range(5):                          # the line can be noisy right after another program released it
            model, res, _ = ph.ping(port, self.dxl_id)
            if res == COMM_SUCCESS:
                break
            time.sleep(0.2)
        if res != COMM_SUCCESS:
            raise SystemExit(f'no Dynamixel with ID {self.dxl_id} on {self.port_name} (protocol 1.0, {self.baud} baud)')
        cw, _, _ = ph.read2ByteTxRx(port, self.dxl_id, CW_LIMIT)
        ccw, _, _ = ph.read2ByteTxRx(port, self.dxl_id, CCW_LIMIT)
        if (cw, ccw) != (0, 0):
            if not self.configure:
                raise SystemExit(f'the servo is not in wheel mode (angle limits {cw}, {ccw}); start with '
                                 'configure_wheel_mode:=true to set it (writes the EEPROM)')
            ph.write1ByteTxRx(port, self.dxl_id, TORQUE_ENABLE, 0)
            ph.write2ByteTxRx(port, self.dxl_id, CW_LIMIT, 0)
            ph.write2ByteTxRx(port, self.dxl_id, CCW_LIMIT, 0)
            self.get_logger().warn('servo set to wheel mode (angle limits 0, 0)')
        ph.write2ByteTxRx(port, self.dxl_id, MOVING_SPEED, 0)
        ph.write1ByteTxRx(port, self.dxl_id, TORQUE_ENABLE, 1)
        self.get_logger().info(f'MX-64 (model {model}) found, torque on, speed 0')
        return port, ph

    def write_units(self, units, now):
        """plunger speed in wheel units (+ = push) -> speed register; returns the plunger speed [mm/s] it means"""
        units = max(-self.max_units, min(self.max_units, int(round(units))))
        motor = units * self.direction                           # + = CCW
        value = abs(motor) | (0x400 if motor < 0 else 0)         # bit 10 = CW
        if self.dxl and (value != self.sent or now - self.sent_at > RESEND_S):
            port, ph = self.dxl
            res, _ = ph.write2ByteTxRx(port, self.dxl_id, MOVING_SPEED, value)   # (result, servo error)
            if res == self.ok:
                self.sent, self.sent_at = value, now
        return units * RPM_PER_UNIT / 60.0 * self.mm_per_rev

    def read_state(self, dt, cmd_mm_s):
        if not self.dxl:                                         # simulated plunger
            self.vel_mms = cmd_mm_s
            self.pos_mm += cmd_mm_s * dt
            self.load = min(100.0, abs(cmd_mm_s) * 10.0) * (1 if cmd_mm_s >= 0 else -1)
            self.current = self.load * 5.0
            return True
        port, ph = self.dxl
        data, res, _ = ph.readTxRx(port, self.dxl_id, PRESENT_POSITION, 8)
        if res != self.ok or len(data) < 8:
            return False
        cur, res2, _ = ph.read2ByteTxRx(port, self.dxl_id, PRESENT_CURRENT)
        ticks = data[0] | data[1] << 8
        if self.last_ticks is not None:                          # unwrap the 12-bit position
            d = (ticks - self.last_ticks + TICKS_PER_REV // 2) % TICKS_PER_REV - TICKS_PER_REV // 2
            step = d / TICKS_PER_REV * self.mm_per_rev * self.direction
            self.pos_mm += step
            self.vel_mms = step / dt if dt > 0 else 0.0
        self.last_ticks = ticks
        self.load = signed11(data[4] | data[5] << 8) / 10.23 * self.direction   # % of max torque, + = pushing
        if res2 == self.ok:
            self.current = 4.5 * (cur - 2048)
        return True

    # ------------------------------------------------------------------ topics / services
    def on_flow(self, msg):
        self.flow, self.flow_stamp = max(0.0, float(msg.data)), time.monotonic()

    def srv_stop(self, _req, res):
        self.latched, self.phase = 'stopped', 'idle'
        res.success, res.message = True, 'extruder stopped (latched until /extruder/reset)'
        return res

    def srv_reset(self, _req, res):
        if self.latched == 'empty':
            res.success, res.message = False, 'cartridge empty: refill and call /extruder/set_full'
        else:
            self.latched, self.overload_since = '', None
            res.success, res.message = True, 'reset'
        return res

    def srv_set_full(self, _req, res):
        self.pos_mm, self.latched, self.phase = 0.0, '', 'idle'
        res.success, res.message = True, 'plunger position set to 0 (full cartridge)'
        return res

    def srv_prime(self, _req, res):
        return self.start_timed(res, 'prime', self.prime_time)

    def srv_retract(self, _req, res):
        return self.start_timed(res, 'retract', self.retract_time)

    def start_timed(self, res, phase, seconds):
        if self.latched or self.flowing():
            res.success, res.message = False, f'not now ({self.latched or "extruding"})'
        else:
            self.phase, self.phase_until = phase, time.monotonic() + seconds
            res.success, res.message = True, f'{phase} for {seconds} s'
        return res

    # ------------------------------------------------------------------ control loop
    def flowing(self):
        return self.flow > 0.0 and time.monotonic() - self.flow_stamp < self.flow_timeout

    def tick(self):
        now = time.monotonic(); dt = now - self.t_last; self.t_last = now
        if self.latched:
            self.phase = 'idle'
        elif self.flowing():
            if self.phase in ('idle', 'retract', 'prime'):        # flow starts: boost first
                self.phase, self.phase_until = ('boost', now + self.boost_time) if self.boost_time > 0 else ('feed', 0.0)
            if self.phase == 'boost' and now >= self.phase_until:
                self.phase = 'feed'
        else:
            if self.phase in ('boost', 'feed'):                  # flow stops: anti-drip retract
                self.phase, self.phase_until = ('retract', now + self.retract_time) if self.retract_time > 0 else ('idle', 0.0)
            if self.phase in ('retract', 'prime') and now >= self.phase_until:
                self.phase = 'idle'
        units = {'boost': self.boost_speed, 'feed': self.feed_speed * self.flow, 'retract': -self.retract_speed,
                 'prime': self.boost_speed}.get(self.phase, 0.0)
        status = {'boost': 'boost', 'feed': 'extruding', 'retract': 'retracting', 'prime': 'priming'}.get(
            self.phase, self.latched or 'idle')
        if self.pos_mm >= self.max_travel and units > 0:         # end of travel: cartridge empty
            self.latched, self.phase, units, status = 'empty', 'idle', 0, 'empty'
            self.get_logger().error(f'plunger at {self.pos_mm:.1f} mm = end of travel: cartridge empty')
        cmd_mm_s = self.write_units(units, now)
        if not self.read_state(dt, cmd_mm_s):
            status = 'no servo'
        if abs(self.load) >= self.load_limit and units != 0:     # jammed
            self.overload_since = self.overload_since or now
            if now - self.overload_since > self.load_time:
                self.latched, self.phase, status = 'jammed', 'idle', 'jammed'
                self.write_units(0, now)
                self.get_logger().error(f'motor load {self.load:.0f} % for {self.load_time} s: jammed, stopped')
        else:
            self.overload_since = None
        js = JointState(name=[self.joint], position=[self.pos_mm / 1000.0], velocity=[self.vel_mms / 1000.0],
                        effort=[self.load])
        js.header.stamp = self.get_clock().now().to_msg()
        self.pub_state.publish(js)
        self.pub_current.publish(Float32(data=float(self.current)))
        self.pub_status.publish(String(data=status))

    def shutdown(self):
        try:
            self.sent = None
            self.write_units(0, time.monotonic())
            if self.dxl:
                port, ph = self.dxl
                ph.write1ByteTxRx(port, self.dxl_id, TORQUE_ENABLE, 0)
                port.closePort()
        except Exception:
            pass


def main():
    rclpy.init()
    node = Extruder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
