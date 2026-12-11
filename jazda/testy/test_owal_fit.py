import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from owal_fit import R, L, fit, stadium_dist  # noqa: E402


def stadium_point(s, cx, cy, th):
    per = 2 * L + 2 * math.pi * R
    s = s % per
    if s < L:
        x, y = -L / 2 + s, -R
    elif s < L + math.pi * R:
        a = -math.pi / 2 + (s - L) / R
        x, y = L / 2 + R * math.cos(a), R * math.sin(a)
    elif s < 2 * L + math.pi * R:
        x, y = L / 2 - (s - L - math.pi * R), R
    else:
        a = math.pi / 2 + (s - 2 * L - math.pi * R) / R
        x, y = -L / 2 + R * math.cos(a), R * math.sin(a)
    c, sn = math.cos(th), math.sin(th)
    return cx + x * c - y * sn, cy + x * sn + y * c


def test_dist_na_owalu_zero():
    for s in [0.1, 1.2, 2.5, 3.9, 5.5]:
        x, y = stadium_point(s, 1.0, 0.6, 0.3)
        assert abs(stadium_dist(x, y, 1.0, 0.6, 0.3)) < 1e-9


def test_dopasowanie_8_punktow_z_szumem():
    random.seed(1)
    cx, cy, th = 1.11, 0.68, math.radians(-3)
    per = 2 * L + 2 * math.pi * R
    pts = []
    for i in range(8):
        x, y = stadium_point(per * i / 8 + 0.2, cx, cy, th)
        pts.append((x + random.gauss(0, 0.01), y + random.gauss(0, 0.01)))
    fx, fy, fth, fr, res = fit(pts)
    assert abs(fx - cx) < 0.02 and abs(fy - cy) < 0.02
    assert abs(fth - th) < math.radians(2)
    assert max(abs(r) for r in res) < 0.04


if __name__ == '__main__':
    test_dist_na_owalu_zero()
    test_dopasowanie_8_punktow_z_szumem()
    print('OK')
