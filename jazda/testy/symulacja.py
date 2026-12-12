#!/usr/bin/env python3
import argparse
import collections
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from tf2_ros import TransformBroadcaster

import przeszkody as P
from owal_jazda import STEP, bezier, find_entry, stadium, wrap

DT = 0.02
R_MIN = 0.32


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--okrazenia', type=float, default=2.0)
    ap.add_argument('--predkosc', type=float, default=1.3)
    ap.add_argument('--opoznienie', type=float, default=0.10)
    ap.add_argument('--butelki', type=int, default=0)
    ap.add_argument('--olek', type=int, default=0)
    ap.add_argument('--stop', type=float, default=0.0)
    args = ap.parse_args()
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise SystemExit('symulacja tylko z innym ROS_DOMAIN_ID')
    o = json.load(open(os.path.expanduser('~/kalib/owal.json')))
    pts = stadium(o['CX'], o['CY'], math.radians(o['ANGLE_DEG']), o['R'], o['L'])
    n = len(pts)
    obs = []
    if args.butelki:
        for lap in range(int(args.okrazenia) + 1):
            for u, a, b, side in ((0.06, 0.05, 0.11, -1), (0.23, -0.19, -0.11, 1), (0.42, 0.10, 0.16, -1),
                                  (0.54, -0.11, -0.05, -1), (0.70, 0.03, 0.11, -1), (0.87, -0.18, -0.11, 1)):
                q = int((lap + u) * n)
                obs.append((q - 2, q + 2, a, b, side, False, [(0, a, b)]))
    rclpy.init()
    node = rclpy.create_node('symulacja')
    tfb = TransformBroadcaster(node)
    odom = node.create_publisher(Odometry, '/odom_20hz', 10)
    queue = collections.deque()
    gaps = []
    last = {'t': None}

    def on_cmd(m):
        now = time.monotonic()
        if last['t'] is not None:
            gaps.append(now - last['t'])
        last['t'] = now
        queue.append((now + args.opoznienie, m.linear.x, m.angular.z))

    node.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    client = ActionClient(node, FollowPath, 'follow_path')
    x, y, yaw = pts[0]
    idx0, approach = 0, []
    if args.olek:
        so = o['start_olka']
        x, y, yaw = so['x'], so['y'], math.radians(so['yaw_deg'])
        _, idx0, _ = find_entry(pts, (x, y, yaw))
        approach = bezier((x, y, yaw), yaw, pts[idx0], pts[idx0][2])
    v = k = vc = kc = 0.0

    def publish(w):
        st = node.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = st
        t.header.frame_id, t.child_frame_id = 'odom_frame', 'base_link'
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        tfb.sendTransform(t)
        od = Odometry()
        od.header = t.header
        od.child_frame_id = 'base_link'
        od.pose.pose.position.x, od.pose.pose.position.y = x, y
        od.pose.pose.orientation = t.transform.rotation
        od.twist.twist.linear.x, od.twist.twist.angular.z = v, w
        odom.publish(od)

    t_ready = time.monotonic() + 60
    while not client.server_is_ready() and time.monotonic() < t_ready:
        publish(0.0)
        rclpy.spin_once(node, timeout_sec=0.05)
    for _ in range(40):
        publish(0.0)
        rclpy.spin_once(node, timeout_sec=0.05)
    idx, progress, a_i = idx0, 0, 0
    end = int(args.okrazenia * n)
    stop_at = int(args.stop * n) if args.stop else None
    halt = None
    gh = None
    app_err = []
    err, off_err, ks = [], [], []
    last_send = 0.0
    t0 = t_next = time.monotonic()
    i = 0
    while time.monotonic() - t0 < 30 * args.okrazenia + 10:
        while time.monotonic() < t_next:
            rclpy.spin_once(node, timeout_sec=max(0.0, min(0.005, t_next - time.monotonic())))
        t_next += DT
        now = time.monotonic()
        while queue and queue[0][0] <= now:
            _, a, w = queue.popleft()
            vc = a
            kc = max(-1 / R_MIN, min(1 / R_MIN, w / a)) if abs(a) > 0.02 else 0.0
        v += (vc * args.predkosc - v) * DT / 0.25
        k += (kc - k) * DT / 0.10
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw = wrap(yaw + v * k * DT)
        i += 1
        if i % 2 == 0:
            publish(v * k)
        if approach and a_i < len(approach) - 1:
            a_i = min(range(a_i, min(len(approach), a_i + 25)),
                      key=lambda q: (approach[q][0] - x) ** 2 + (approach[q][1] - y) ** 2)
            app_err.append(math.hypot(approach[a_i][0] - x, approach[a_i][1] - y))
        best, bd = idx, 1e9
        for q in range(-10, 40):
            j = (idx + q) % n
            d = (pts[j][0] - x) ** 2 + (pts[j][1] - y) ** 2
            if d < bd:
                best, bd, st = j, d, q
        progress += st
        idx = best
        d = (x - pts[idx][0]) * math.sin(pts[idx][2]) - (y - pts[idx][1]) * math.cos(pts[idx][2])
        near = [ob for ob in obs if ob[0] - 100 < progress < ob[1] + 60]
        if not approach or a_i >= len(approach) - 1:
            err.append(abs(d - P.offset_at(progress, near)))
        ks.append(k)
        if halt is None and progress >= (end if stop_at is None else min(end, stop_at)):
            if gh is not None and gh.done() and gh.result() is not None:
                gh.result().cancel_goal_async()
            halt = (now, x, y, yaw, d)
        if halt is not None:
            if now - halt[0] < 2.5:
                continue
            print('zatrzymanie: droga %.0f cm, bok %.1f cm, obrot %.0f st, predkosc koncowa %.2f m/s'
                  % (100 * math.hypot(x - halt[1], y - halt[2]), 100 * abs(d), math.degrees(abs(wrap(yaw - halt[3]))), v))
            if progress >= end:
                break
            halt, stop_at, last_send = None, None, 0.0
        if now - last_send > 0.5:
            last_send = now
            path = Path()
            path.header.frame_id = 'odom_frame'
            for q in range(a_i, len(approach)):
                ps = PoseStamped()
                ps.header.frame_id = 'odom_frame'
                ps.pose.position.x, ps.pose.position.y = approach[q][0], approach[q][1]
                ps.pose.orientation.z = math.sin(approach[q][2] / 2)
                ps.pose.orientation.w = math.cos(approach[q][2] / 2)
                path.poses.append(ps)
            for q in range(max(3, min(int(1.8 / STEP), (end if stop_at is None else min(end, stop_at)) + 9 - progress))):
                j = (idx + q) % n
                of = P.offset_at(progress + q, near)
                ps = PoseStamped()
                ps.header.frame_id = 'odom_frame'
                ps.pose.position.x = pts[j][0] + of * math.sin(pts[j][2])
                ps.pose.position.y = pts[j][1] - of * math.cos(pts[j][2])
                ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pts[j][2] / 2), math.cos(pts[j][2] / 2)
                path.poses.append(ps)
            g = FollowPath.Goal()
            g.path, g.controller_id, g.goal_checker_id = path, 'FollowPath', 'goal_checker'
            gh = client.send_goal_async(g)
    T = time.monotonic() - t0
    err.sort()
    gaps.sort()
    if app_err:
        print('dojazd: blad sr %.1f cm, max %.1f cm' % (100 * sum(app_err) / len(app_err), 100 * max(app_err)))
    dk = [abs(b - a) / DT for a, b in zip(ks, ks[1:])]
    if gaps:
        print('okrazenia %.2f  czas okr. %.1f s  blad sr %.1f cm  95%% %.1f  max %.1f cm | komendy %.1f Hz, przerwa 95%% %.0f ms max %.0f ms | zmiany skretu %.1f'
              % (progress / n, T / max(0.01, progress / n), 100 * sum(err) / len(err), 100 * err[int(0.95 * len(err))],
                 100 * err[-1], len(gaps) / sum(gaps), 1000 * gaps[int(0.95 * len(gaps))], 1000 * gaps[-1],
                 sum(dk) / len(dk)))
    else:
        print('brak komend z kontrolera')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
