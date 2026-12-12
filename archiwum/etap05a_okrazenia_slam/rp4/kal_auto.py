#!/usr/bin/env python3
import json
import math
import os
import shutil
import sys
import time

from owal_fit import nelder_mead, stadium_dist

D = os.path.expanduser('~/kalib')
PUNKTY = os.path.join(D, 'auto_punkty.json')
OWAL = os.path.join(D, 'owal.json')


def load(path, default):
    if os.path.exists(path):
        with open(path) as f:
            return json.load(f)
    return default


def save(path, data):
    with open(path, 'w') as f:
        json.dump(data, f, indent=1)


def read_pose(seconds=1.5):
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node('kal_auto')
    buf = Buffer()
    TransformListener(buf, node)
    xs, ys, ss, cs = [], [], [], []
    t0 = time.monotonic()
    while time.monotonic() - t0 < 4.0 + seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            t = buf.lookup_transform('map', 'base_link', Time(), Duration(seconds=0.1))
        except Exception:
            continue
        if not xs:
            t0 = time.monotonic() - 4.0
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        xs.append(t.transform.translation.x)
        ys.append(t.transform.translation.y)
        ss.append(math.sin(yaw))
        cs.append(math.cos(yaw))
    node.destroy_node()
    rclpy.try_shutdown()
    if not xs:
        return None
    n = len(xs)
    xm, ym = sum(xs) / n, sum(ys) / n
    spread = max(math.hypot(x - xm, y - ym) for x, y in zip(xs, ys))
    return xm, ym, math.degrees(math.atan2(sum(ss), sum(cs))), spread, n


def fit_free(pts, o):
    def f(p):
        cx, cy, th, r, l = p
        if r < 0.3 or l < 0.2:
            return 1e9
        return sum(stadium_dist(x, y, cx, cy, th, r, l) ** 2 for x, y in pts)
    best = None
    for dth in (0.0, 0.05, -0.05):
        x0 = [o['CX'], o['CY'], math.radians(o['ANGLE_DEG']) + dth, o['R'], o['L']]
        p, v = nelder_mead(f, x0, [0.05, 0.05, 0.05, 0.03, 0.05])
        if best is None or v < best[1]:
            best = (p, v)
    p, v = best
    th = (p[2] + math.pi / 2) % math.pi - math.pi / 2
    return p[0], p[1], th, p[3], p[4], math.sqrt(v / len(pts))


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else 'lista'
    pts = load(PUNKTY, [])
    o = load(OWAL, None)
    if cmd == 'dodaj':
        r = read_pose()
        if r is None:
            print('brak TF map -> base_link')
            return
        x, y, yaw, spread, n = r
        d = stadium_dist(x, y, o['CX'], o['CY'], math.radians(o['ANGLE_DEG']), o['R'], o['L'])
        pts.append({'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 1)})
        save(PUNKTY, pts)
        print('punkt %d: x=%.3f y=%.3f yaw=%.1f  (rozrzut %.1f cm, %d probek)  stary owal mowi %+.1f cm'
              % (len(pts), x, y, yaw, spread * 100, n, d * 100))
    elif cmd == 'usun':
        k = int(sys.argv[2]) - 1
        pts.pop(k)
        save(PUNKTY, pts)
        print('usuniety, zostalo %d' % len(pts))
    elif cmd == 'wyczysc':
        save(PUNKTY, [])
        print('wyczyszczone')
    elif cmd == 'dopasuj':
        xy = [(p['x'], p['y']) for p in pts]
        cx, cy, th, r, l, rms = fit_free(xy, o)
        print('nowy owal: CX=%.4f CY=%.4f kat=%.2f R=%.3f L=%.3f  RMS %.1f cm  (n=%d)'
              % (cx, cy, math.degrees(th), r, l, rms * 100, len(xy)))
        print('stary:     CX=%.4f CY=%.4f kat=%.2f R=%.3f L=%.3f'
              % (o['CX'], o['CY'], o['ANGLE_DEG'], o['R'], o['L']))
        for i, (x, y) in enumerate(xy):
            print('  p%d reszta %+.1f cm' % (i + 1, 100 * stadium_dist(x, y, cx, cy, th, r, l)))
        if len(sys.argv) > 2 and sys.argv[2] == 'zapisz':
            shutil.copy(OWAL, OWAL + time.strftime('.%Y%m%d_%H%M%S'))
            o.update({'CX': round(cx, 4), 'CY': round(cy, 4), 'ANGLE_DEG': round(math.degrees(th), 2),
                      'R': round(r, 4), 'L': round(l, 4), 'rms_cm': round(rms * 100, 2), 'n': len(xy),
                      'metoda': 'auto na linii'})
            save(OWAL, o)
            print('zapisano owal.json')
    else:
        for i, p in enumerate(pts):
            print('p%d x=%.3f y=%.3f yaw=%.1f' % (i + 1, p['x'], p['y'], p['yaw']))
        print('punktow: %d' % len(pts))


if __name__ == '__main__':
    main()
