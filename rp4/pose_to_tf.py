#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class PoseToTf(Node):
    def __init__(self):
        super().__init__('pose_to_tf')
        self.br = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/camera/pose/sample', self.on_pose,
                                 qos_profile_sensor_data)

    def on_pose(self, m):
        p = m.pose.pose
        if not all(math.isfinite(x) for x in (p.position.x, p.position.y, p.orientation.w)):
            return
        t = TransformStamped()
        t.header = m.header
        t.child_frame_id = m.child_frame_id or 'camera_pose_frame'
        t.transform.translation.x = p.position.x
        t.transform.translation.y = p.position.y
        t.transform.translation.z = p.position.z
        t.transform.rotation = p.orientation
        self.br.sendTransform(t)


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
