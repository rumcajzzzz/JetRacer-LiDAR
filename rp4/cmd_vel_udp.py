#!/usr/bin/env python3
import socket
import struct
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

FMT = '!Iff'
CMD_TIMEOUT_S = 0.5


class CmdVelUdp(Node):
    def __init__(self):
        super().__init__('cmd_vel_udp')
        self.host = self.declare_parameter('host', '10.0.0.2').value
        self.port = self.declare_parameter('port', 5005).value
        rate = self.declare_parameter('rate', 20.0).value
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        self.v = 0.0
        self.w = 0.0
        self.t_cmd = 0.0
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(1.0 / rate, self.send)
        self.get_logger().info(f'/cmd_vel -> udp://{self.host}:{self.port} @ {rate} Hz')

    def on_cmd(self, msg):
        self.v = float(msg.linear.x)
        self.w = float(msg.angular.z)
        self.t_cmd = time.monotonic()
        self.send()

    def send(self):
        if time.monotonic() - self.t_cmd > CMD_TIMEOUT_S:
            self.v = self.w = 0.0
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self.sock.sendto(struct.pack(FMT, self.seq, self.v, self.w),
                         (self.host, self.port))


def main():
    rclpy.init()
    node = CmdVelUdp()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for _ in range(3):
            node.v = node.w = 0.0
            node.t_cmd = time.monotonic()
            node.send()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
