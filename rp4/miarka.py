#!/usr/bin/env python3
import json
import math
import os
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

PLIK = os.path.expanduser('~/kalib/miarka_start.json')


def read(seconds=1.5):
    rclpy.init()
    node = rclpy.create_node('miarka')
    buf = Buffer()
    TransformListener(buf, node)
    acc = {'odom_frame': [], 'map': []}
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0 + seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
        for f in acc:
            try:
                t = buf.lookup_transform(f, 'base_link', Time(), Duration(seconds=0.05))
            except Exception:
                continue
            if time.monotonic() - t0 > 3.0:
                acc[f].append((t.transform.translation.x, t.transform.translation.y))
    node.destroy_node()
    rclpy.try_shutdown()
    out = {}
    for f, v in acc.items():
        if not v:
            return None
        out[f] = (sum(p[0] for p in v) / len(v), sum(p[1] for p in v) / len(v))
    return out


def main():
    cmd = sys.argv[1]
    r = read()
    if r is None:
        print('brak TF')
        return
    if cmd == 'start':
        json.dump(r, open(PLIK, 'w'))
        print('start zapisany')
    else:
        s = json.load(open(PLIK))
        real = float(sys.argv[2])
        dt = math.dist(s['odom_frame'], r['odom_frame'])
        dm = math.dist(s['map'], r['map'])
        print('miarka %.3f m | T265 %.3f m (x%.3f) | SLAM %.3f m (x%.3f)' % (real, dt, dt / real, dm, dm / real))


if __name__ == '__main__':
    main()
