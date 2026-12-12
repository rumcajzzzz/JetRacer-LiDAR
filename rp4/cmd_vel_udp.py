#!/usr/bin/env python3
import math
import socket
import struct
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

FMT = '!Iff'
CMD_TIMEOUT_S = 0.5
ODOM_TIMEOUT_S = 0.3
V_EPS = 0.02


class CmdVelUdp(Node):
    def __init__(self):
        super().__init__('cmd_vel_udp')
        self.host = self.declare_parameter('host', '10.0.0.2').value
        self.port = self.declare_parameter('port', 5005).value
        rate = self.declare_parameter('rate', 20.0).value
        self.loop = self.declare_parameter('speed_loop', False).value
        self.kp = self.declare_parameter('kp', 0.5).value
        self.ki = self.declare_parameter('ki', 0.8).value
        self.boost_max = self.declare_parameter('boost_max', 0.15).value
        self.dt = 1.0 / rate
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        self.v = 0.0
        self.w = 0.0
        self.t_cmd = 0.0
        self.v_meas = 0.0
        self.t_odom = 0.0
        self.integ = 0.0
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Odometry, '/odom_20hz', self.on_odom,
                                 10)
        self.create_timer(self.dt, self.send)
        self.get_logger().info(f'/cmd_vel -> udp://{self.host}:{self.port} @ {rate} Hz, '
                               f'petla predkosci={self.loop} kp={self.kp} ki={self.ki}')

    def on_cmd(self, msg):
        self.v = float(msg.linear.x)
        self.w = float(msg.angular.z)
        self.t_cmd = time.monotonic()

    def on_odom(self, msg):
        t = msg.twist.twist.linear
        s = math.sqrt(t.x * t.x + t.y * t.y + t.z * t.z)
        if math.isfinite(s):
            self.v_meas = s
            self.t_odom = time.monotonic()

    def boosted(self, v):
        now = time.monotonic()
        if not self.loop or abs(v) < V_EPS or now - self.t_odom > ODOM_TIMEOUT_S:
            self.integ = 0.0
            return v
        err = abs(v) - self.v_meas
        ki = self.ki if err > 0 else 4.0 * self.ki
        self.integ = min(self.boost_max, max(0.0, self.integ + ki * err * self.dt))
        boost = min(self.boost_max, max(0.0, self.kp * err + self.integ))
        return math.copysign(abs(v) + boost, v)

    def send(self):
        if time.monotonic() - self.t_cmd > CMD_TIMEOUT_S:
            self.v = self.w = 0.0
        v = self.boosted(self.v)
        w = self.w * (v / self.v) if abs(self.v) >= V_EPS else self.w
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.sock.sendto(struct.pack(FMT, self.seq, v, w), (self.host, self.port))


def main():
    rclpy.init()
    node = CmdVelUdp()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.loop = False
        for _ in range(3):
            node.v = node.w = 0.0
            node.t_cmd = time.monotonic()
            node.send()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
