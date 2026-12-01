"""joint_bridge: ESP32 (pid_all, 3 ejes) <-> sensor_msgs/JointState.

Un solo puerto serie; el firmware distingue ejes por J1/J2/J3.
"""
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
import serial

from brazo_bridge.proto import parse_s, q_to_pct

PERIOD = 0.2


class Bus:
    """Un puerto serie compartido por los 3 ejes (con reintento cada 5 s)."""

    def __init__(self, port, baud, logger):
        self.port = port
        self.baud = baud
        self.log = logger
        self.ser = None
        self.lock = threading.Lock()
        self.next_retry = 0.0

    def _open(self):
        now = time.monotonic()
        if now < self.next_retry or self.ser is not None:
            return self.ser is not None
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=1.0)
            time.sleep(0.3)
            self.ser.reset_input_buffer()
            return True
        except Exception:
            self.next_retry = now + 5.0
            self.ser = None
            return False

    def cmd(self, line):
        with self.lock:
            if not self._open():
                return []
            try:
                self.ser.write((line + '\n').encode())
                t0 = time.time()
                out = []
                while time.time() - t0 < 1.5:
                    l = self.ser.readline().decode(errors='replace')
                    if l:
                        out.append(l.rstrip())
                return out
            except Exception as e:
                self.log.warn('serie: %s' % e)
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                return []


class Joint:
    def __init__(self, name, jid, raw0, raw100, q0, q1, bus, logger, supuesto=False):
        self.name = name
        self.jid = jid
        self.raw0 = raw0
        self.raw100 = raw100
        self.q0 = q0
        self.q1 = q1
        self.bus = bus
        self.log = logger
        self.supuesto = supuesto
        self.last_pct = None
        self.last_raw = None

    def calibrated(self):
        return self.q0 is not None and self.q1 is not None

    def send_sp(self, pct):
        for line in self.bus.cmd('J%d %.1f' % (self.jid, pct)):
            d = parse_s(line)
            if d and d['jid'] in (None, str(self.jid)):
                return True
        return self.bus.ser is not None

    def poll(self):
        for line in self.bus.cmd('S%d' % self.jid):
            d = parse_s(line)
            if d and d['jid'] in (None, str(self.jid)):
                self.last_pct = d['pv']
                self.last_raw = d['raw']
                return self.last_pct, self.last_raw
        return None


class JointBridge(Node):
    def __init__(self):
        super().__init__('joint_bridge')
        cfg = self.declare_parameter('config', '').value
        import yaml
        with open(cfg, encoding='utf-8') as f:
            c = yaml.safe_load(f)
        q4 = float(self.declare_parameter('q4_fixed', 0.0).value)
        self.q4_fixed = q4
        self.bus = Bus(c['port'], int(c.get('baud', 115200)), self.get_logger())
        self.frozen = False
        self.joints = {}
        for name, jc in c['joints'].items():
            self.joints[name] = Joint(
                name, int(jc['jid']), raw0=jc['raw0'], raw100=jc['raw100'],
                q0=jc.get('q_at_0'), q1=jc.get('q_at_100'),
                bus=self.bus, logger=self.get_logger(),
                supuesto=bool(jc.get('supuesto', False)))
        for name, j in self.joints.items():
            if j.supuesto:
                self.get_logger().warn('%s: angulos SUPUESTOS, verificar al comisionar' % name)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(JointState, 'goal_joint', self.on_goal, 10)
        self.create_subscription(Empty, 'estop', lambda _: self.freeze(True), 10)
        self.create_subscription(Empty, 'resume', lambda _: self.freeze(False), 10)
        self.create_timer(PERIOD, self.tick)

    def freeze(self, on):
        self.frozen = on
        self.get_logger().info('ESTOP: consignas congeladas' if on else 'reanuda consignas')

    def on_goal(self, msg):
        if self.frozen:
            self.get_logger().warn('congelado (estop): ignoro consigna')
            return
        for name, q in zip(msg.name, msg.position):
            j = self.joints.get(name)
            if j is None:
                continue
            if j.last_pct is None or not (-5.0 <= j.last_pct <= 105.0):
                self.get_logger().warn('%s fuera de zona (feedback %s): no mando SP' % (name, j.last_pct))
                continue
            try:
                pct = q_to_pct(q, j.q0, j.q1)
            except ValueError as e:
                self.get_logger().warn('%s: %s' % (name, e))
                continue
            j.send_sp(pct)

    def tick(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for name in ('J1', 'J2', 'J3'):
            j = self.joints.get(name)
            q = float('nan')
            if j is not None:
                r = j.poll()
                if r is not None and j.calibrated():
                    pct, _ = r
                    q = j.q0 + (pct / 100.0) * (j.q1 - j.q0)
            msg.name.append(name)
            msg.position.append(q)
        msg.name.append('J4')
        msg.position.append(self.q4_fixed)
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(JointBridge())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
