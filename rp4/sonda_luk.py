#!/usr/bin/env python3
import json
import math
import os
import time

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from owal_fit import stadium_dist


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    o = json.load(open(os.path.expanduser('~/kalib/owal.json')))
    dist = lambda x, y: stadium_dist(x, y, o['CX'], o['CY'], math.radians(o['ANGLE_DEG']), o['R'], o['L'])
    rclpy.init()
    node = rclpy.create_node('sonda_luk')
    buf = Buffer()
    TransformListener(buf, node)

    def lookup(a, b):
        try:
            t = buf.lookup_transform(a, b, Time(), Duration(seconds=0.1))
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    om = None
    t0 = time.monotonic()
    while om is None and time.monotonic() - t0 < 8:
        rclpy.spin_once(node, timeout_sec=0.05)
        om = lookup('odom_frame', 'map')
    if om is None:
        print('brak TF')
        return
    c, s = math.cos(om[2]), math.sin(om[2])
    out = open(os.path.expanduser('~/logi/sonda_%s.csv' % time.strftime('%Y%m%d_%H%M%S')), 'w')
    out.write('t,x_t265,y_t265,d_t265,x_slam,y_slam,d_slam,yaw\n')
    last = None
    yaw0 = None
    print('nagrywam - pchaj auto po linii przez luk, Ctrl+C konczy', flush=True)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            po = lookup('odom_frame', 'base_link')
            ps = lookup('map', 'base_link')
            if po is None or ps is None:
                continue
            dx, dy = po[0] - om[0], po[1] - om[1]
            xt, yt = c * dx + s * dy, -s * dx + c * dy
            yaw = wrap(po[2] - om[2])
            if yaw0 is None:
                yaw0 = yaw
            if last is None or math.hypot(xt - last[0], yt - last[1]) > 0.08:
                last = (xt, yt)
                dt, ds = dist(xt, yt), dist(ps[0], ps[1])
                out.write('%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.1f\n'
                          % (time.monotonic() - t0, xt, yt, dt, ps[0], ps[1], ds, math.degrees(yaw)))
                out.flush()
                print('obrot %+5.0f deg   T265: %+5.1f cm   SLAM: %+5.1f cm   roznica %4.1f cm'
                      % (math.degrees(wrap(yaw - yaw0)), dt * 100, ds * 100,
                         100 * math.hypot(xt - ps[0], yt - ps[1])), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        out.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
