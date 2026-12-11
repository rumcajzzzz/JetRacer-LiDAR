#!/usr/bin/env python3
import json
import math
import os
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from owal_fit import L, R, fit  # noqa: E402

D = os.path.expanduser('~/kalib')
BAZA = os.path.join(D, 'baza.json')
PKT = os.path.join(D, 'punkty.json')
OWAL = os.path.join(D, 'owal.json')
OBJ_R = 0.0325
N_SCANS = 10


def load(p, default):
    try:
        with open(p) as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def save(p, data):
    os.makedirs(D, exist_ok=True)
    with open(p, 'w') as f:
        json.dump(data, f, indent=1)


def grab(n):
    rclpy.init()
    node = rclpy.create_node('kalibracja')
    scans = []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    buf = Buffer()
    TransformListener(buf, node)
    t0 = time.monotonic()
    while len(scans) < n and time.monotonic() - t0 < 15:
        rclpy.spin_once(node, timeout_sec=0.05)
    tf = None
    t0 = time.monotonic()
    while tf is None and time.monotonic() - t0 < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            tf = buf.lookup_transform('map', 'laser', Time(), Duration(seconds=0.1))
        except Exception:
            tf = None
    node.destroy_node()
    rclpy.shutdown()
    if len(scans) < n:
        sys.exit('za mało skanów: %d' % len(scans))
    s0 = scans[0]
    rng = []
    for i in range(len(s0.ranges)):
        vals = sorted(s.ranges[i] for s in scans if i < len(s.ranges) and math.isfinite(s.ranges[i]) and s.ranges[i] > 0.05)
        rng.append(vals[len(vals) // 2] if len(vals) >= n // 2 else None)
    return s0.angle_min, s0.angle_increment, rng, tf


def to_map(tf, x, y):
    q = tf.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    t = tf.transform.translation
    return (t.x + x * math.cos(yaw) - y * math.sin(yaw),
            t.y + x * math.sin(yaw) + y * math.cos(yaw))


def cmd_baza():
    a0, da, rng, tf = grab(N_SCANS)
    save(BAZA, {'a0': a0, 'da': da, 'r': rng})
    save(PKT, [])
    ok = sum(1 for r in rng if r is not None)
    print('baza zapisana: %d promieni, punkty wyczyszczone' % ok)


def detect():
    baza = load(BAZA, None)
    if baza is None:
        sys.exit('najpierw: kalibracja.py baza')
    a0, da, rng, tf = grab(N_SCANS)
    if tf is None:
        sys.exit('brak TF map -> laser (czy SLAM działa?)')
    diff = []
    for i, r in enumerate(rng):
        b = baza['r'][i] if i < len(baza['r']) else None
        if r is not None and r < 2.5 and (b is None or r < b - 0.08):
            diff.append(i)
    groups, cur = [], []
    for i in diff:
        if cur and i - cur[-1] > 2:
            groups.append(cur)
            cur = []
        cur.append(i)
    if cur:
        groups.append(cur)
    if len(groups) > 1 and groups[0][0] <= 2 and groups[-1][-1] >= len(rng) - 3:
        groups[0] = groups.pop() + groups[0]
    out = []
    for g in groups:
        if len(g) < 2:
            continue
        xs, ys = [], []
        for i in g:
            a = a0 + i * da
            r = rng[i] + OBJ_R
            xs.append(r * math.cos(a))
            ys.append(r * math.sin(a))
        lx, ly = sum(xs) / len(xs), sum(ys) / len(ys)
        width = math.hypot(xs[0] - xs[-1], ys[0] - ys[-1])
        mx, my = to_map(tf, lx, ly)
        out.append((mx, my, math.hypot(lx, ly), len(g), width))
    return out


def cmd_wszystkie():
    found = detect()
    pts = []
    for i, (mx, my, d, n, w) in enumerate(found, 1):
        flag = '' if w < 0.12 else '  <- szeroki (%.0f cm), to nie butelka?' % (w * 100)
        print('obiekt %d: map (%.3f, %.3f), odl. %.2f m, %d promieni%s' % (i, mx, my, d, n, flag))
        if w < 0.12:
            pts.append([mx, my])
    save(PKT, pts)
    print('zapisano %d punktów (oczekiwane 8)' % len(pts))


def cmd_punkt():
    baza = load(BAZA, None)
    if baza is None:
        sys.exit('najpierw: kalibracja.py baza')
    a0, da, rng, tf = grab(N_SCANS)
    if tf is None:
        sys.exit('brak TF map -> laser (czy SLAM działa?)')
    diff = []
    for i, r in enumerate(rng):
        b = baza['r'][i] if i < len(baza['r']) else None
        if r is not None and r < 2.5 and (b is None or r < b - 0.08):
            diff.append(i)
    groups, cur = [], []
    for i in diff:
        if cur and i - cur[-1] > 2:
            groups.append(cur)
            cur = []
        cur.append(i)
    if cur:
        groups.append(cur)
    groups = [g for g in groups if len(g) >= 2]
    if not groups:
        sys.exit('nie widzę nowego obiektu (min. 15 cm wysokości, w zasięgu 2,5 m)')
    g = max(groups, key=len)
    xs, ys = [], []
    for i in g:
        a = a0 + i * da
        r = rng[i] + OBJ_R
        xs.append(r * math.cos(a))
        ys.append(r * math.sin(a))
    lx, ly = sum(xs) / len(xs), sum(ys) / len(ys)
    mx, my = to_map(tf, lx, ly)
    pts = load(PKT, [])
    pts.append([mx, my])
    save(PKT, pts)
    print('punkt %d: map (%.3f, %.3f), odl. od LiDAR %.2f m, %d promieni, grup %d'
          % (len(pts), mx, my, math.hypot(lx, ly), len(g), len(groups)))


def cmd_usun():
    pts = load(PKT, [])
    if pts:
        pts.pop()
    save(PKT, pts)
    print('zostało punktów: %d' % len(pts))


def cmd_dopasuj():
    pts = [tuple(p) for p in load(PKT, [])]
    if len(pts) < 4:
        sys.exit('za mało punktów: %d (min. 4, zalecane 6–8)' % len(pts))
    cx, cy, th, _, res = fit(pts)
    _, _, _, rfit, _ = fit(pts, (cx, cy, th), fit_r=True)
    for i, (p, e) in enumerate(zip(pts, res), 1):
        print('punkt %d (%.3f, %.3f): odchyłka %+.1f cm' % (i, p[0], p[1], e * 100))
    rms = math.sqrt(sum(e * e for e in res) / len(res))
    print('OWAL: CX=%.4f CY=%.4f kat=%.2f deg (R=%.3f, L=%.3f)' % (cx, cy, math.degrees(th), R, L))
    print('RMS %.1f cm, max %.1f cm; R dopasowany swobodnie = %.3f m' % (rms * 100, max(abs(e) for e in res) * 100, rfit))
    save(OWAL, {'CX': cx, 'CY': cy, 'ANGLE_DEG': math.degrees(th), 'R': R, 'L': L,
                'rms_cm': rms * 100, 'n': len(pts)})
    print('zapisano', OWAL)


if __name__ == '__main__':
    {'baza': cmd_baza, 'wszystkie': cmd_wszystkie, 'punkt': cmd_punkt, 'usun': cmd_usun, 'dopasuj': cmd_dopasuj}[sys.argv[1]]()
