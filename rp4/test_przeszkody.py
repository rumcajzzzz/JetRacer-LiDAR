import json
import math
import os
import random
import sys
import types
import unittest

import przeszkody as P

BAZA = os.environ.get('JETRACER_DANE', os.path.expanduser('~'))


def owal():
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'owal_jazda.py'), encoding='utf-8').read()
    ns = types.SimpleNamespace(math=math, STEP=0.02).__dict__
    exec(src[src.index('def stadium'):src.index('def wrap')], ns)
    o = json.load(open(os.path.join(BAZA, 'kalib', 'owal.json')))
    return ns['stadium'](o['CX'], o['CY'], math.radians(o['ANGLE_DEG']), o['R'], o['L'])


class Objazd(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pts = owal()
        cls.mapa = P.read_map(BAZA + '/mapy/pokoj_2026-12-11.yaml')
        cls.prof = P.room_profile(cls.mapa, cls.pts)

    def sprawdz(self, obs, progress, direction):
        n = len(self.pts)
        for q in range(progress, progress + 120):
            off = P.offset_at(q, obs)
            if off > 0:
                self.assertLessEqual(off + P.HALF + 0.03, self.prof[(direction * q) % n], (q, off, obs))

    def test_nie_wjezdza_w_sciane(self):
        random.seed(1)
        n = len(self.pts)
        for _ in range(20000):
            pr, d, obs = random.randrange(n), random.choice((1, -1)), []
            k, a = random.randrange(20, 90), random.uniform(-0.2, 0.2)
            b = min(0.2, a + random.uniform(0, 0.15))
            for s in range(0, 40, 4):
                z = random.uniform(-0.06, 0.06)
                idx = (d * (pr + s)) % n
                if k - s < P.LEAD:
                    break
                lo, hi = max(-0.2, min(0.2, a + z)), max(-0.2, min(0.2, b + z))
                P.update(obs, (k - s, k - s + 4, lo, hi), pr + s, 0.25,
                         lambda o, u, v: P.fits(self.prof, idx, d, o, u, v))
                self.sprawdz(obs, pr + s, d)

    def test_kabel_na_gornej_prostej(self):
        n, obs = len(self.pts), []
        pr = int(0.50 * n)
        P.update(obs, (30, 36, -0.12, 0.08), pr, 0.25, lambda o, u, v: P.fits(self.prof, pr, 1, o, u, v))
        self.assertLess(P.plan_offset(obs[0]), 0)

    def test_przeszkoda_z_boku_nie_zmienia_trasy(self):
        self.assertEqual(P.plan_offset((0, 4, 0.16, 0.2, -1, False, [(0.18, 0.16, 0.2)])), 0.0)

    def test_prawy_luk_objazd_zewnetrzny(self):
        n, obs = len(self.pts), []
        pr = int(0.05 * n)
        k = int(0.22 * n) - pr
        P.update(obs, (k, k + 8, -0.20, -0.10), pr, 0.25, lambda o, u, v: P.fits(self.prof, pr, 1, o, u, v))
        self.assertAlmostEqual(P.plan_offset(obs[0]), P.HALF + P.MARGIN - 0.10)

    def test_niska_przeszkoda_tylko_z_kamery(self):
        det, tags = P.merge([], [(30, 0.0, 1), (31, 0.02, 1), (32, 0.04, 1)])
        self.assertEqual(tags, {1})
        self.assertEqual(det, (30, 32, 0.0, 0.04))

    def test_kamera_nie_poszerza_przeszkody_z_lidaru(self):
        hl = [(30, -0.15, 0), (31, -0.14, 0), (32, -0.12, 0)]
        det, tags = P.merge(hl, [(33, -0.05, 1), (36, -0.03, 1), (34, -0.1, 1)])
        self.assertEqual(det, (30, 32, -0.15, -0.12))
        self.assertEqual(tags, {0, 1})

    def test_pojedynczy_szum_nie_poszerza(self):
        obs = []
        for i in range(12):
            lo = -0.18 if i == 5 else 0.05
            P.update(obs, (60 - i, 64 - i, lo, 0.12), i, 0.25)
        self.assertAlmostEqual(P.plan_offset(obs[0]), 0.05 - P.HALF - P.MARGIN)

    def test_widzi_dwie_przeszkody_naraz(self):
        hl = [(20, 0.12, 0), (21, 0.13, 0), (22, 0.14, 0), (70, -0.1, 0), (71, -0.08, 0), (72, -0.07, 0)]
        self.assertEqual([d[0] for d, _ in P.merge_all(hl, [])], [20, 70])

    def test_zewnatrz_gdy_jest_miejsce(self):
        self.assertEqual(P.side_of(-0.2, -0.1, lambda o: True), 1)
        self.assertEqual(P.side_of(-0.2, -0.1, lambda o: False), -1)


if __name__ == '__main__':
    sys.exit(unittest.main())
