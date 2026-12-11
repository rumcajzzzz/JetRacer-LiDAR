#!/usr/bin/env python3
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

CAM_X = 0.21595
K_V = 1.0


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def fit_circle(pts):
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    suu = suv = svv = suuu = svvv = suvv = svuu = 0.0
    for x, y in pts:
        u, v = x - mx, y - my
        suu += u * u
        suv += u * v
        svv += v * v
        suuu += u ** 3
        svvv += v ** 3
        suvv += u * v * v
        svuu += v * u * u
    a1, b1, c1 = suu, suv, 0.5 * (suuu + suvv)
    a2, b2, c2 = suv, svv, 0.5 * (svvv + svuu)
    det = a1 * b2 - a2 * b1
    uc = (c1 * b2 - c2 * b1) / det
    vc = (a1 * c2 - a2 * c1) / det
    r = math.sqrt(uc * uc + vc * vc + (suu + svv) / n)
    return mx + uc, my + vc, r


def main():
    mode = sys.argv[1]
    v = float(sys.argv[2]) if len(sys.argv) > 2 else 0.3
    dur = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
    w = {'prosto': 0.0, 'lewo': 3.0, 'prawo': -3.0}.get(mode, 0.0)

    rclpy.init()
    node = rclpy.create_node('measure')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    log = []
    node.create_subscription(
        Odometry, '/camera/pose/sample',
        lambda m: log.append((time.monotonic(), m.pose.pose.position.x,
                              m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))),
        qos_profile_sensor_data)
    t0 = time.monotonic()
    while (pub.get_subscription_count() == 0 or not log) and time.monotonic() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not log:
        print('brak danych z T265, nie ruszam')
        node.destroy_node()
        rclpy.shutdown()
        return
    msg = Twist()
    if mode == 'adapt':
        thr = float(sys.argv[2])
        msg.angular.z = float(sys.argv[3])
        dur = float(sys.argv[4])
        vmin = float(sys.argv[5])

        def drain():
            for _ in range(50):
                rclpy.spin_once(node, timeout_sec=0)

        t_start = time.monotonic()
        k0 = len(log)
        hist = []
        while time.monotonic() - t_start < dur:
            msg.linear.x = thr / K_V
            wx, wy = log[-1][1], log[-1][2]
            end = time.monotonic() + 0.3
            while time.monotonic() < end:
                pub.publish(msg)
                drain()
                time.sleep(0.04)
            spd = math.hypot(log[-1][1] - wx, log[-1][2] - wy) / 0.3
            el = time.monotonic() - t_start
            hist.append((el, thr, spd))
            if el > 0.6 and spd < vmin and thr < 0.45:
                thr = round(thr + 0.02, 2)
                print('t=%.1f s predkosc %.3f m/s < %.2f -> gaz %.2f' % (el, spd, vmin, thr), flush=True)
        msg.linear.x = 0.0
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            pub.publish(msg)
            drain()
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()
        pts = log[k0:]
        rot = 0.0
        for a, b in zip(pts, pts[1:]):
            d = b[3] - a[3]
            rot += (d + math.pi) % (2 * math.pi) - math.pi
        dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(pts, pts[1:]))
        moving = [h for h in hist if h[2] >= vmin]
        print('gaz koncowy (nowe minimum) %.2f, gaz max %.2f' % (thr, max(h[1] for h in hist)))
        print('dystans %.3f m, obrot %.0f deg, srednia predkosc %.3f m/s'
              % (dist, math.degrees(rot), dist / dur))
        if moving:
            print('srednia predkosc w ruchu %.3f m/s' % (sum(h[2] for h in moving) / len(moving)))
        if abs(rot) > math.radians(45):
            cx, cy, rc = fit_circle([(p[1], p[2]) for p in pts])
            ra = math.sqrt(max(rc * rc - CAM_X * CAM_X, 0.0))
            print('promien kamery %.3f m, promien osi tylnej %.3f m' % (rc, ra))
        return
    if mode == 'rampa':
        x0, y0 = log[-1][1], log[-1][2]
        moved_at = None
        thr = float(sys.argv[2]) if len(sys.argv) > 2 else 0.20
        msg.angular.z = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
        while thr <= 0.45 + 1e-9 and moved_at is None:
            msg.linear.x = thr / K_V
            end = time.monotonic() + 1.0
            sx, sy = log[-1][1], log[-1][2]
            while time.monotonic() < end:
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.02)
            step = math.hypot(log[-1][1] - sx, log[-1][2] - sy)
            print('gaz %.2f: %.3f m w 1 s' % (thr, step), flush=True)
            if step > (float(sys.argv[4]) if len(sys.argv) > 4 else 0.04):
                moved_at = thr
            if moved_at is None:
                thr = round(thr + 0.02, 2)
        msg.linear.x = 0.0
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
        d = math.hypot(log[-1][1] - x0, log[-1][2] - y0)
        print('ruszyl przy gazie %s, przesuniecie %.3f m' % (moved_at, d))
        node.destroy_node()
        rclpy.shutdown()
        return
    msg.linear.x, msg.angular.z = v, w
    t_start = time.monotonic()
    while time.monotonic() - t_start < dur:
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
    msg.linear.x = msg.angular.z = 0.0
    t_stop = time.monotonic()
    while time.monotonic() - t_stop < 1.5:
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()

    run = [p for p in log if t_start + 0.7 <= p[0] <= t_stop]
    allp = [p for p in log if p[0] >= t_start]
    if len(run) < 20:
        print('za mało próbek T265:', len(run))
        return
    dist = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(run, run[1:]))
    speed = dist / (run[-1][0] - run[0][0])
    total = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(allp, allp[1:]))
    print('komenda v=%.2f w=%.2f przez %.1f s' % (v, w, dur))
    print('dystans calkowity %.3f m, predkosc ustalona %.3f m/s' % (total, speed))
    if mode == 'prosto':
        x0, y0, th0 = allp[0][1], allp[0][2], allp[0][3]
        xe, ye = allp[-1][1], allp[-1][2]
        dx, dy = xe - x0, ye - y0
        fwd = dx * math.cos(th0) + dy * math.sin(th0)
        lat = -dx * math.sin(th0) + dy * math.cos(th0)
        print('do przodu %.3f m, w bok %.3f m (+ = w lewo)' % (fwd, lat))
    else:
        cx, cy, rc = fit_circle([(p[1], p[2]) for p in run])
        ra = math.sqrt(max(rc * rc - CAM_X * CAM_X, 0.0))
        dyaw = run[-1][3] - run[0][3]
        dyaw = (dyaw + math.pi) % (2 * math.pi) - math.pi
        print('promien kamery %.3f m, promien osi tylnej (base_link) %.3f m' % (rc, ra))
        print('obrot w fazie ustalonej %.0f deg' % math.degrees(dyaw))


if __name__ == '__main__':
    main()
