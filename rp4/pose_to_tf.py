#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

TF_EVERY = 4
ODOM_EVERY = 10


class PoseToTf(Node):
    def __init__(self):
        super().__init__('pose_to_tf')
        self.br = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom_20hz', 10)
        self.n = 0
        self.k = float(self.declare_parameter('skala', 0.88).value)
        self.get_logger().info('skala T265 = %.3f' % self.k)
        self.create_subscription(Odometry, '/camera/pose/sample', self.on_pose,
                                 qos_profile_sensor_data)

    def on_pose(self, m):
        self.n += 1
        p = m.pose.pose
        if not all(math.isfinite(x) for x in (p.position.x, p.position.y, p.orientation.w)):
            return
        k = self.k
        p.position.x *= k
        p.position.y *= k
        p.position.z *= k
        v = m.twist.twist.linear
        v.x *= k
        v.y *= k
        v.z *= k
        if self.n % TF_EVERY == 0:
            t = TransformStamped()
            t.header = m.header
            t.child_frame_id = m.child_frame_id or 'camera_pose_frame'
            t.transform.translation.x = p.position.x
            t.transform.translation.y = p.position.y
            t.transform.translation.z = p.position.z
            t.transform.rotation = p.orientation
            self.br.sendTransform(t)
        if self.n % ODOM_EVERY == 0:
            self.odom_pub.publish(m)


def main():
    rclpy.init()
    node = PoseToTf()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
