#!/usr/bin/env python3
import sys
import time

import rclpy
from geometry_msgs.msg import Twist


def main():
    steps = [tuple(float(x) for x in s.split(',')) for s in sys.argv[1:]]
    rclpy.init()
    node = rclpy.create_node('cmd_seq')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    t0 = time.monotonic()
    while pub.get_subscription_count() == 0 and time.monotonic() - t0 < 5:
        time.sleep(0.1)
    print('subskrybenci /cmd_vel:', pub.get_subscription_count(), flush=True)
    msg = Twist()
    for v, w, dur in steps + [(0.0, 0.0, 1.0)]:
        print('v=%.2f w=%.2f przez %.1f s' % (v, w, dur), flush=True)
        msg.linear.x, msg.angular.z = v, w
        end = time.monotonic() + dur
        while time.monotonic() < end:
            pub.publish(msg)
            time.sleep(0.05)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
