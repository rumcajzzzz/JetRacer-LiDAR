#!/usr/bin/env python3
import argparse
import json
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

STEP = 0.02
TAU_S = 0.3
TURN_RATE = 99.0
RATE_M = 0.15
RATE_RAD = math.radians(5.0)


def stadium(cx, cy, th, r, l):
    pts = []
    per = 2 * l + 2 * math.pi * r
    n = int(per / STEP)
    c, s = math.cos(th), math.sin(th)
    for i in range(n):
        d = per * i / n
        if d < l:
            x, y, yaw = -l / 2 + d, -r, 0.0
        elif d < l + math.pi * r:
            a = -math.pi / 2 + (d - l) / r
            x, y, yaw = l / 2 + r * math.cos(a), r * math.sin(a), a + math.pi / 2
        elif d < 2 * l + math.pi * r:
            x, y, yaw = l / 2 - (d - l - math.pi * r), r, math.pi
        else:
            a = math.pi / 2 + (d - 2 * l - math.pi * r) / r
            x, y, yaw = -l / 2 + r * math.cos(a), r * math.sin(a), a + math.pi / 2
        pts.append((cx + x * c - y * s, cy + x * s + y * c, yaw + th))
    return pts


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def bezier(p0, yaw0, p3, yaw3):
    d = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
    k = d / 3
    p1 = (p0[0] + k * math.cos(yaw0), p0[1] + k * math.sin(yaw0))
    p2 = (p3[0] - k * math.cos(yaw3), p3[1] - k * math.sin(yaw3))
    m = max(2, int(d / STEP))
    out = []
    for i in range(m):
        t = i / m
        u = 1 - t
        x = u ** 3 * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t ** 3 * p3[0]
        y = u ** 3 * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t ** 3 * p3[1]
        dx = 3 * u * u * (p1[0] - p0[0]) + 6 * u * t * (p2[0] - p1[0]) + 3 * t * t * (p3[0] - p2[0])
        dy = 3 * u * u * (p1[1] - p0[1]) + 6 * u * t * (p2[1] - p1[1]) + 3 * t * t * (p3[1] - p2[1])
        out.append((x, y, math.atan2(dy, dx)))
    return out


def find_entry(pts, p, max_dist=2.0):
    best = None
    c, s = math.cos(p[2]), math.sin(p[2])
    for d in (1, -1):
        for i, (x, y, yaw) in enumerate(pts):
            ty = yaw if d > 0 else yaw + math.pi
            if abs(wrap(ty - p[2])) > math.radians(12):
                continue
            dx, dy = x - p[0], y - p[1]
            fwd = dx * c + dy * s
            dist = math.hypot(dx, dy)
            if fwd < 0.5 or dist > max_dist:
                continue
            score = dist + 2 * abs(-dx * s + dy * c)
            if best is None or score < best[0]:
                best = (score, i, d)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--okrazenia', type=float, default=3.0)
    ap.add_argument('--okno', type=float, default=1.8)
    ap.add_argument('--owal', default=os.path.expanduser('~/kalib/owal.json'))
    args = ap.parse_args()
    o = json.load(open(args.owal))
    pts = stadium(o['CX'], o['CY'], math.radians(o['ANGLE_DEG']), o['R'], o['L'])
    n = len(pts)
    win = int(args.okno / STEP)

    rclpy.init()
    node = rclpy.create_node('owal_jazda')
    buf = Buffer()
    TransformListener(buf, node)
    client = ActionClient(node, FollowPath, 'follow_path')
    stop_pub = node.create_publisher(Twist, '/cmd_vel', 10)

    def lookup(target, source):
        try:
            t = buf.lookup_transform(target, source, Time(), Duration(seconds=0.2))
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def to_map(po, om):
        dx, dy = po[0] - om[0], po[1] - om[1]
        c, s = math.cos(om[2]), math.sin(om[2])
        return c * dx + s * dy, -s * dx + c * dy, wrap(po[2] - om[2])

    flt = {'om': None, 't': 0.0, 'skok': 0.0, 'yaw': None, 'ty': 0.0, 'w': 0.0}

    def update_om(now, po):
        if po is not None:
            if flt['yaw'] is not None and now - flt['ty'] > 0.05:
                flt['w'] = abs(wrap(po[2] - flt['yaw'])) / (now - flt['ty'])
            if flt['yaw'] is None or now - flt['ty'] > 0.05:
                flt['yaw'], flt['ty'] = po[2], now
        raw = lookup('odom_frame', 'map')
        if raw is None:
            return
        om = flt['om']
        if om is None:
            flt['om'], flt['t'] = raw, now
            return
        dt = max(0.0, now - flt['t'])
        flt['t'] = now
        if flt['w'] > TURN_RATE:
            return
        ddx, ddy, dth = raw[0] - om[0], raw[1] - om[1], wrap(raw[2] - om[2])
        flt['skok'] = math.hypot(ddx, ddy)
        a = 1.0 - math.exp(-dt / TAU_S)
        sx, sy, sth = a * ddx, a * ddy, a * dth
        lim = RATE_M * dt
        n = math.hypot(sx, sy)
        if n > lim:
            sx, sy = sx * lim / n, sy * lim / n
        lim = RATE_RAD * dt
        sth = max(-lim, min(lim, sth))
        flt['om'] = (om[0] + sx, om[1] + sy, wrap(om[2] + sth))

    def pose():
        po = lookup('odom_frame', 'base_link')
        update_om(time.monotonic(), po)
        if po is None or flt['om'] is None:
            return None
        return to_map(po, flt['om'])

    t0 = time.monotonic()
    p = None
    while p is None and time.monotonic() - t0 < 10:
        rclpy.spin_once(node, timeout_sec=0.1)
        p = pose()
    if p is None:
        print('brak TF map -> base_link')
        return
    if not client.wait_for_server(timeout_sec=10):
        print('brak serwera follow_path (controller_server)')
        return

    idx = min(range(n), key=lambda i: (pts[i][0] - p[0]) ** 2 + (pts[i][1] - p[1]) ** 2)
    direction = 1 if abs(wrap(p[2] - pts[idx][2])) < math.pi / 2 else -1
    cte0 = math.hypot(pts[idx][0] - p[0], pts[idx][1] - p[1])
    print('start: indeks %d/%d, kierunek %+d, odleglosc od owalu %.2f m' % (idx, n, direction, cte0))
    approach = []
    if cte0 > 0.10:
        e = find_entry(pts, p)
        if e is None:
            print('brak dojazdu do owalu (auto za daleko albo zle skierowane)')
            return
        _, idx, direction = e
        ty = pts[idx][2] if direction > 0 else pts[idx][2] + math.pi
        approach = bezier(p, p[2], pts[idx], ty)
        print('dojazd: %.2f m do indeksu %d, kierunek %+d' % (len(approach) * STEP, idx, direction))

    os.makedirs(os.path.expanduser('~/logi'), exist_ok=True)
    logf = open(os.path.expanduser('~/logi/okrazenia_%s.csv' % time.strftime('%Y%m%d_%H%M%S')), 'w')
    logf.write('t,x,y,yaw,cte,okrazenie,skok\n')

    a_i = 0
    extra = ((0 - idx) * direction) % n
    progress = 0
    laps_done = 0
    last_send = 0.0
    last_print = 0.0
    gh_future = None
    cte_lap = []
    t_lap = time.monotonic()
    try:
        while progress < args.okrazenia * n + extra:
            rclpy.spin_once(node, timeout_sec=0.02)
            p = pose()
            if p is None:
                continue
            if approach:
                ba, bda = a_i, 1e9
                for k in range(a_i, min(len(approach), a_i + 40)):
                    d = (approach[k][0] - p[0]) ** 2 + (approach[k][1] - p[1]) ** 2
                    if d < bda:
                        ba, bda = k, d
                a_i = ba
                d_oval = math.hypot(pts[idx][0] - p[0], pts[idx][1] - p[1])
                if a_i >= len(approach) - 5 or d_oval < 0.08:
                    print('dojazd zakonczony, start okrazen', flush=True)
                    approach = []
                    t_lap = time.monotonic()
            best, bd = idx, 1e9
            for k in range(-20, 60):
                j = (idx + direction * k) % n
                d = (pts[j][0] - p[0]) ** 2 + (pts[j][1] - p[1]) ** 2
                if d < bd:
                    best, bd = j, d
            step = ((best - idx) * direction) % n
            if approach:
                step = 0
                bd = bda
            if step < n // 2:
                progress += step
                idx = best
            cte = math.sqrt(bd)
            if cte > 0.30:
                print('STOP: odchylka %.0f cm > 30 cm (skok lokalizacji?)' % (cte * 100), flush=True)
                break
            lap = max(0.0, progress - extra) / n
            now = time.monotonic()
            cte_lap.append(cte)
            logf.write('%.3f,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f\n' % (now - t0, p[0], p[1], p[2], cte, lap, flt['skok']))
            if int(lap) > laps_done:
                laps_done = int(lap)
                print('OKRAZENIE %d: czas %.1f s, odchylka srednia %.1f cm, max %.1f cm'
                      % (int(lap), now - t_lap, 100 * sum(cte_lap) / len(cte_lap), 100 * max(cte_lap)), flush=True)
                cte_lap = []
                t_lap = now
            mo = flt['om'] if now - last_send > 0.5 else None
            if mo is not None:
                ox, oy, oth = mo
                oc, osn = math.cos(oth), math.sin(oth)
                route = list(approach[a_i:])
                for k in range(win):
                    j = (idx + direction * k) % n
                    route.append((pts[j][0], pts[j][1], pts[j][2] if direction > 0 else pts[j][2] + math.pi))
                path = Path()
                path.header.frame_id = 'odom_frame'
                for mx, my, myaw in route:
                    ps = PoseStamped()
                    ps.header.frame_id = 'odom_frame'
                    ps.pose.position.x = ox + oc * mx - osn * my
                    ps.pose.position.y = oy + osn * mx + oc * my
                    yaw = oth + myaw
                    ps.pose.orientation.z = math.sin(yaw / 2)
                    ps.pose.orientation.w = math.cos(yaw / 2)
                    path.poses.append(ps)
                goal = FollowPath.Goal()
                goal.path = path
                goal.controller_id = 'FollowPath'
                goal.goal_checker_id = 'goal_checker'
                gh_future = client.send_goal_async(goal)
                last_send = now
            if now - last_print > 1.0:
                print('okrazenie %.2f  odchylka %.1f cm' % (lap, cte * 100), flush=True)
                last_print = now
    except KeyboardInterrupt:
        print('przerwane')
    finally:
        if gh_future is not None and gh_future.done():
            gh = gh_future.result()
            if gh is not None and gh.accepted and gh.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
                gh.cancel_goal_async()
        z = Twist()
        for _ in range(10):
            stop_pub.publish(z)
            rclpy.spin_once(node, timeout_sec=0.03)
        logf.close()
        node.destroy_node()
        rclpy.try_shutdown()
        print('koniec, auto zatrzymane')


if __name__ == '__main__':
    main()
