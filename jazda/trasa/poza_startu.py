#!/usr/bin/env python3
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

SIGMA_XY = 0.03
SIGMA_YAW = math.radians(2.0)


def main():
    so = json.load(open(os.path.expanduser('~/kalib/owal.json')))['start_olka']
    rclpy.init()
    node = rclpy.create_node('poza_startu')
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.pose.pose.position.x = so['x']
    m.pose.pose.position.y = so['y']
    yaw = math.radians(so['yaw_deg'])
    m.pose.pose.orientation.z = math.sin(yaw / 2)
    m.pose.pose.orientation.w = math.cos(yaw / 2)
    cov = [0.0] * 36
    cov[0] = cov[7] = SIGMA_XY ** 2
    cov[35] = SIGMA_YAW ** 2
    m.pose.covariance = cov
    t0 = time.monotonic()
    while pub.get_subscription_count() == 0 and time.monotonic() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.1)
    for _ in range(3):
        m.header.stamp = node.get_clock().now().to_msg()
        pub.publish(m)
        rclpy.spin_once(node, timeout_sec=0.3)
    print('poza startu wyslana do AMCL (%.3f, %.3f, %.1f st)' % (so['x'], so['y'], so['yaw_deg']), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
