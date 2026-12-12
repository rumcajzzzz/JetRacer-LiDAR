#!/usr/bin/env python3
import socket
import struct
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

ODOM = struct.Struct("<4sIdB3f4f3f3f")
SCAN = struct.Struct("<4sIffffH")


def world_to_body(q, v):
    x, y, z, w = q
    x, y, z = -x, -y, -z
    vx, vy, vz = v
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


class Most(Node):
    def __init__(self):
        super().__init__('t265_most')
        self.odom_port = int(self.declare_parameter('odom_port', 5006).value)
        self.scan_port = int(self.declare_parameter('scan_port', 5007).value)
        self.scan_frame = self.declare_parameter('scan_frame', 't265_skan').value
        lens_y = float(self.declare_parameter('lens_y', 0.032).value)
        self.pose_pub = self.create_publisher(Odometry, '/camera/pose/sample', qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(LaserScan, '/camera_scan', qos_profile_sensor_data)
        self.static = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'camera_pose_frame'
        t.child_frame_id = self.scan_frame
        t.transform.translation.y = lens_y
        t.transform.rotation.w = 1.0
        self.static.sendTransform(t)
        self.n_pose = self.n_scan = self.lost = 0
        self.last_seq = None
        self.conf = -1
        self.t_pose = self.t_scan = None
        self.running = True
        self.pose_cov = [0.0] * 36
        threading.Thread(target=self.odom_loop, daemon=True).start()
        threading.Thread(target=self.scan_loop, daemon=True).start()
        self.create_timer(5.0, self.report)
        self.get_logger().info('UDP odometria :%d, skan :%d' % (self.odom_port, self.scan_port))

    def sock(self, port):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(('0.0.0.0', port))
        s.settimeout(0.5)
        return s

    def odom_loop(self):
        s = self.sock(self.odom_port)
        while self.running:
            try:
                data = s.recv(256)
            except socket.timeout:
                continue
            if len(data) != ODOM.size:
                continue
            f = ODOM.unpack(data)
            if f[0] != b'T2O1':
                continue
            seq = f[1]
            if self.last_seq is not None:
                if seq <= self.last_seq and self.last_seq - seq < 1000:
                    continue
                if seq > self.last_seq + 1:
                    self.lost += seq - self.last_seq - 1
            self.last_seq = seq
            self.conf = f[3]
            pos, quat, vel, ang = f[4:7], f[7:11], f[11:14], f[14:17]
            if not all(np.isfinite(pos)) or not all(np.isfinite(quat)):
                continue
            o = Odometry()
            o.header.stamp = self.get_clock().now().to_msg()
            o.header.frame_id = 'odom_frame'
            o.child_frame_id = 'camera_pose_frame'
            p = o.pose.pose
            p.position.x, p.position.y, p.position.z = (float(a) for a in pos)
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(a) for a in quat)
            v = world_to_body(quat, vel)
            w = world_to_body(quat, ang)
            tw = o.twist.twist
            tw.linear.x, tw.linear.y, tw.linear.z = v
            tw.angular.x, tw.angular.y, tw.angular.z = w
            var = 10.0 ** (-self.conf) if self.conf > 0 else 1.0
            cov = [0.0] * 36
            for i in range(6):
                cov[i * 7] = var
            o.pose.covariance = cov
            o.twist.covariance = cov
            self.pose_pub.publish(o)
            self.n_pose += 1
            self.t_pose = time.monotonic()
        s.close()

    def scan_loop(self):
        s = self.sock(self.scan_port)
        while self.running:
            try:
                data = s.recv(65536)
            except socket.timeout:
                continue
            if len(data) < SCAN.size:
                continue
            magic, seq, a0, da, rmin, rmax, n = SCAN.unpack_from(data)
            if magic != b'T2S1' or len(data) != SCAN.size + 4 * n:
                continue
            r = np.frombuffer(data, dtype='<f4', count=n, offset=SCAN.size)
            m = LaserScan()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = self.scan_frame
            m.angle_min = float(a0)
            m.angle_increment = float(da)
            m.angle_max = float(a0 + da * (n - 1))
            m.range_min = float(rmin)
            m.range_max = float(rmax)
            m.scan_time = 1.0 / 30.0
            m.ranges = r.astype(float).tolist()
            self.scan_pub.publish(m)
            self.n_scan += 1
            self.t_scan = time.monotonic()
        s.close()

    def report(self):
        now = time.monotonic()
        po = 'poza %d (zgubione %d, pewnosc %d)' % (self.n_pose, self.lost, self.conf) \
            if self.t_pose and now - self.t_pose < 1.0 else 'BRAK POZY'
        sk = 'skan %d' % self.n_scan if self.t_scan and now - self.t_scan < 1.0 else 'brak skanu'
        self.get_logger().info('%s | %s' % (po, sk))

    def close(self):
        self.running = False


def main():
    rclpy.init()
    node = Most()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
