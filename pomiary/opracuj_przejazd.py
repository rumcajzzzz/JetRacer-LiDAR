import bisect
import csv
import glob
import json
import math
import os
import re
import statistics as st
import sys
import time
import types

KAT = os.path.abspath(sys.argv[1]).replace(os.sep, '/')
KONF = KAT + '/konfiguracja/rp4'
WY = os.path.join(KAT, 'tabele')
sys.dont_write_bytecode = True
sys.path.insert(0, KONF)
import przeszkody as P

LIDAR = (0.17, -0.006, math.pi / 2)
OPOZN_POZY = 0.015
STEP = 0.02


def jeden(wzor):
    return sorted(glob.glob(os.path.join(KAT, wzor)))[-1]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def owal():
    src = open(os.path.join(KONF, 'owal_jazda.py'), encoding='utf-8').read()
    ns = types.SimpleNamespace(math=math, STEP=STEP).__dict__
    exec(src[src.index('def stadium'):src.index('def wrap')], ns)
    o = json.load(open(os.path.join(KONF, 'owal.json')))
    return ns['stadium'](o['CX'], o['CY'], math.radians(o['ANGLE_DEG']), o['R'], o['L'])


def zloz(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def wzgledem(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return c * dx + s * dy, -s * dx + c * dy, b[2] - a[2]


def zapis(nazwa, naglowki, wiersze):
    def f(x):
        if x is None:
            return ''
        if isinstance(x, float):
            return ('%.3f' % x).rstrip('0').rstrip('.').replace('.', ',') or '0'
        return str(x)
    with open(os.path.join(WY, nazwa), 'w', encoding='utf-8-sig', newline='') as h:
        w = csv.writer(h, delimiter=';', lineterminator='\r\n')
        w.writerow(naglowki)
        for r in wiersze:
            w.writerow([f(x) for x in r])
    print('%-28s %5d wierszy' % (nazwa, len(wiersze)))


def godz(t, ms=False):
    s = time.strftime('%H:%M:%S', time.localtime(t))
    return s + (',%03d' % int(t % 1 * 1000) if ms else '')


def sr(x):
    x = [v for v in x if v is not None]
    return st.mean(x) if x else None


os.makedirs(WY, exist_ok=True)
pts = owal()
n = len(pts)
mapa = P.read_map(KONF + '/pokoj_2026-12-11.yaml')
skany = [json.loads(x) for x in open(jeden('surowe/skany_*.json'))]
jazda = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(jeden('surowe/okrazenia_*.csv')))]
wykrycia = json.load(open(jeden('surowe/przeszkody_*.json')))
konsola = open(jeden('surowe/konsola_*.txt'), encoding='utf-8', errors='replace').read().splitlines()

tor = [(s[0] + s[1] + OPOZN_POZY,) + zloz(om, q) for lap, q, om, s, k in skany]
czasy = [a[0] for a in tor]


def odom(t):
    i = min(max(bisect.bisect(czasy, t), 1), len(tor) - 1)
    a, b = tor[i - 1], tor[i]
    u = max(0.0, min(1.0, (t - a[0]) / max(1e-6, b[0] - a[0])))
    return a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), a[3] + u * wrap(b[3] - a[3])


wg = {}
for r in jazda:
    wg.setdefault((round(r['x'], 4), round(r['y'], 4), round(r['yaw'], 4)), r['t'])
roz = []
for (lap, q, om, s, k), tt in zip(skany, czasy):
    a = wg.get((round(q[0], 4), round(q[1], 4), round(q[2], 4)))
    if a is not None:
        roz.append(tt - a)
T0 = st.median(roz)
print('czas: %d wspolnych pozycji, rozrzut %.0f ms, poczatek zapisu %s'
      % (len(roz), 1000 * st.pstdev(roz), godz(T0 + jazda[0]['t'], True)))


def najblizszy(q):
    return min(range(n), key=lambda i: (pts[i][0] - q[0]) ** 2 + (pts[i][1] - q[1]) ** 2)


def bok(x, y, j):
    return (x - pts[j][0]) * math.sin(pts[j][2]) - (y - pts[j][1]) * math.cos(pts[j][2])


ind = [najblizszy(e[1]) for e in skany]
prz = st.mode([(i - round(e[0] * n)) % n for i, e in zip(ind, skany) if e[0] > 0.05])

NAZ = {'l': 'lidar', 'k': 'kamera', 'lk': 'lidar+kamera'}
cykle = []
for (lap, q, om, s, k), t, j in zip(skany, czasy, ind):
    l = zloz(wzgledem(om, odom(s[0] + s[1] / 2)), LIDAR)
    zg = P.agreement(P.scan_points([r or math.inf for r in s[4]], s[2], s[3], 0.6, *l, 4.0), mapa)
    a, b = odom(t - 0.35), odom(t)
    cykle.append(dict(t=t, lap=lap, x=q[0], y=q[1], yaw=q[2], d=bok(q[0], q[1], j), idx=j, zg=zg, kam=k is not None,
                      v=math.hypot(b[0] - a[0], b[1] - a[1]) / 0.35, w=wrap(b[2] - a[2]) / 0.35, stoi=False))

przerwy = []
for a, b in zip(jazda, jazda[1:]):
    if b['t'] - a['t'] > 1.5:
        przerwy.append([godz(T0 + a['t']), godz(T0 + b['t']), int(a['okrazenie']) + 1, a['okrazenie'], a['x'], a['y'], b['t'] - a['t'], a['t'], b['t']])
for c in cykle:
    c['stoi'] = any(r[7] < c['t'] - T0 < r[8] for r in przerwy)
zapis('06_postoje.csv', ['od', 'do', 'nr_okrazenia', 'okrazenie', 'x_m', 'y_m', 'czas_s'], [r[:7] for r in przerwy])

po_okr = {}
for c in cykle:
    po_okr.setdefault(c['lap'], []).append(c)
wyk = []
for x, y, lap, src in wykrycia:
    cs = po_okr.get(lap)
    if not cs:
        continue
    c = cs[0]
    j = najblizszy((x, y))
    wyk.append(dict(t=c['t'], lap=lap, x=x, y=y, src=src, d=bok(x, y, j), dl=((j - round(lap * n) - prz) % n) * STEP, pewny=len(cs) == 1))
zapis('07_wykrycia.csv', ['godzina', 't_s', 'okrazenie', 'x_m', 'y_m', 'bok_cm', 'odleglosc_wzdluz_toru_m', 'czujnik', 'auto_stoi'],
      [[godz(w['t'], True) if w['pewny'] else '', w['t'] - T0 if w['pewny'] else None, w['lap'], w['x'], w['y'], 100 * w['d'],
        w['dl'], NAZ[w['src']], int(not w['pewny'])] for w in wyk])
per = {}
for w in wyk:
    per.setdefault(w['lap'], []).append(w)

decyzje = []
i, nr_o, prz_i, bez = 0, 1, -1, 0
wz = re.compile(r'PRZESZKODA ([\d.]+) m przed autem, bok ([+-][\d.]+)\.\.([+-][\d.]+) m \[(\S+)\] -> wstepnie (STOP|objazd) ?([+-][\d.]+)?')
for x in konsola:
    m = wz.search(x)
    if m:
        sb = 50 * (float(m[2]) + float(m[3]))
        tr = next((q for q in range(i, len(wyk)) if NAZ[wyk[q]['src']] == m[4] and abs(100 * wyk[q]['d'] - sb) < 1.2
                   and -0.04 < wyk[q]['dl'] - float(m[1]) < 0.30 and abs(min(int(wyk[q]['lap']), 9) + 1 - nr_o) <= 1), None)
        w = wyk[tr] if tr is not None else None
        if w:
            i = tr + 1
        else:
            bez += 1
        ob = float(m[6]) * 100 if m[6] else 0.0
        decyzje.append([godz(w['t'], True) if w else '', w['t'] - T0 if w else None, w and w['lap'], nr_o, 'nowa przeszkoda', m[4],
                        float(m[1]), 100 * float(m[2]), 100 * float(m[3]), 'STOP' if m[5] == 'STOP' else
                        'jazda prosto' if abs(ob) < 0.5 else 'objazd od zewnatrz' if ob > 0 else 'objazd od srodka',
                        ob if m[6] else None, w and w['x'], w and w['y'], ''])
    elif x.startswith('STOP: przeszkoda') or x.startswith('RUSZAM'):
        st_ = x.startswith('STOP')
        prz_i += st_
        r = przerwy[prz_i]
        decyzje.append([r[0] if st_ else r[1], r[7] if st_ else r[8], r[3], nr_o, 'STOP' if st_ else 'RUSZA', '', None, None, None, '', None,
                        r[4], r[5], x.split('(')[1].split(')')[0]])
    elif x.startswith('START ZAJETY'):
        decyzje.append(['', None, None, nr_o, 'przeszkoda na linii konca', '', None, None, None, 'STOP przed nia', None, None, None, ''])
    elif x.startswith('OKRAZENIE'):
        nr_o += 1
zapis('04_decyzje.csv',
      ['godzina', 't_s', 'okrazenie', 'nr_okrazenia', 'zdarzenie', 'czujnik', 'odleglosc_m', 'bok_od_cm', 'bok_do_cm', 'decyzja_wstepna',
       'planowany_objazd_cm', 'x_m', 'y_m', 'uwagi'], decyzje)
print('decyzje bez dopasowanej godziny: %d' % bez)

zapis('02_trajektoria_7hz.csv',
      ['godzina', 't_s', 'okrazenie', 'x_m', 'y_m', 'kat_st', 'odcinek', 'odchylka_od_toru_cm', 'predkosc_m_s',
       'predkosc_katowa_rad_s', 'zgodnosc_lidar_mapa_proc', 'auto_stoi', 'wykryte_przeszkody', 'odleglosc_do_najblizszej_m', 'skan_kamery'],
      [[godz(c['t'], True), c['t'] - T0, c['lap'], c['x'], c['y'], math.degrees(wrap(c['yaw'])), 'luk' if abs(
          wrap(pts[(c['idx'] + 3) % n][2] - pts[c['idx'] - 3][2])) > 0.05 else 'prosta', 100 * c['d'], c['v'], c['w'],
        None if c['zg'] is None else 100 * c['zg'], int(c['stoi']), None if c['stoi'] else len(per.get(c['lap'], [])),
        None if c['stoi'] else min([w['dl'] for w in per.get(c['lap'], [])], default=None), int(c['kam'])] for c in cykle])

slady = []
for lap, q, om, s, k in skany:
    t = s[0] + s[1] / 2
    Q = wzgledem(om, odom(t))
    c, si = math.cos(Q[2]), math.sin(Q[2])
    grupy, cur = [], []
    for i, r in enumerate(s[4]):
        if not 0.1 < r < 1.3:
            continue
        a = LIDAR[2] + s[2] + i * s[3]
        p = (LIDAR[0] + r * math.cos(a), LIDAR[1] + r * math.sin(a))
        if cur and math.hypot(p[0] - cur[-1][0], p[1] - cur[-1][1]) > 0.05:
            grupy.append(cur)
            cur = []
        cur.append(p)
    if cur:
        grupy.append(cur)
    for g in grupy:
        if len(g) < 3 or not 0.015 < math.hypot(g[0][0] - g[-1][0], g[0][1] - g[-1][1]) < 0.10:
            continue
        X, Y = sr([p[0] for p in g]), sr([p[1] for p in g])
        gx, gy = Q[0] + c * X - si * Y, Q[1] + si * X + c * Y
        if P.occupied(mapa, gx, gy, 3):
            continue
        j = najblizszy((gx, gy))
        d = bok(gx, gy, j)
        if abs(d) > 0.30:
            continue
        e = min(math.hypot(max(-0.06 - x, 0, x - 0.24), max(abs(y) - 0.10, 0)) for x, y in g)
        for sl in slady:
            if t - sl[-1][0] < 1.0 and math.hypot(sl[-1][3] - gx, sl[-1][4] - gy) < 0.10:
                sl.append((t, lap, X, gx, gy, d, e, Y))
                break
        else:
            slady.append([(t, lap, X, gx, gy, d, e, Y)])
miniete = []
for sl in slady:
    obok = [z for z in sl if -0.10 < z[2] < 0.30]
    if len(sl) < 8 or not obok or not any(z[2] > 0.45 for z in sl):
        continue
    m = min(obok, key=lambda z: z[6])
    if m[6] > 0.25:
        continue
    c = min(cykle, key=lambda c: abs(c['t'] - m[0]))
    miniete.append([godz(m[0], True), m[0] - T0, m[1], int(m[1]) + 1, m[3], m[4], 100 * m[5],
                    'zewnetrzna' if m[5] > 0 else 'wewnetrzna', 'od srodka' if m[7] < 0 else 'od zewnatrz', 100 * m[6],
                    100 * c['d'], c['v']])
miniete.sort(key=lambda r: r[1])
zapis('05_miniecia_przeszkod.csv',
      ['godzina', 't_s', 'okrazenie', 'nr_okrazenia', 'x_m', 'y_m', 'bok_przeszkody_cm', 'strona_toru', 'auto_minelo_ja',
       'odstep_cm', 'odchylka_auta_cm', 'predkosc_m_s'], miniete)

rx = {}
for x in open(os.path.join(KAT, 'system', 'jetson_cmd_receiver.log'), encoding='utf-8', errors='replace'):
    m = re.search(r'(\d\d):(\d\d):(\d\d)\.(\d+) .*v=(\S+) w=(\S+) -> steer=(\S+) thr=(\S+)', x)
    if m:
        g = time.localtime(T0)
        s = time.mktime((g.tm_year, g.tm_mon, g.tm_mday, int(m[1]), int(m[2]), int(m[3]), 0, 0, -1))
        rx[int(s)] = tuple(float(v) for v in m.groups()[4:])
panel = {r[0]: r for r in json.load(open(os.path.join(KAT, 'surowe', 'panel_historia.json'), encoding='utf-8'))['hist']}
sek = []
for s in range(int(czasy[0]) - 3, int(czasy[-1]) + 4):
    c = min(cykle, key=lambda c: abs(c['t'] - s - 0.5))
    c = c if abs(c['t'] - s - 0.5) < 0.6 else None
    h, r = panel.get(s), rx.get(s)
    sek.append([godz(s), s - T0, c and c['lap'], c and int(c['stoi'])] + (list(r) if r else [None] * 4)
               + [h and h[3], c and c['v'], h and h[1], h and h[4], h and h[5], h and h[6]])
zapis('03_sterowanie_i_zuzycie_1hz.csv',
      ['godzina', 't_s', 'okrazenie', 'auto_stoi', 'predkosc_wyslana_do_Jetsona_m_s', 'skret_wyslany_rad_s', 'skret_kol_-1_1', 'gaz_0_1',
       'predkosc_T265_m_s', 'predkosc_z_pozycji_m_s', 'bateria_V', 'wypelnienie_PWM_proc', 'CPU_Jetson_proc', 'CPU_RP4_proc'], sek)

konce = [None]
for a, b in zip(jazda, jazda[1:]):
    if int(b['okrazenie']) > int(a['okrazenie']):
        konce.append(b['t'])
wiersze = []
ile = int(math.ceil(jazda[-1]['okrazenie'] - 1e-6))
start = konce[1] - float(next(re.search(r'czas ([\d.]+)', x)[1] for x in konsola if x.startswith('OKRAZENIE 1:')))
for o in list(range(1, ile + 1)) + ['razem']:
    w = [r for r in jazda if r['t'] >= start and (o == 'razem' or min(int(r['okrazenie']), ile - 1) + 1 == o)]
    c = [c for c in cykle if not c['stoi'] and (o == 'razem' or min(int(c['lap']), ile - 1) + 1 == o)]
    m = [r for r in miniete if o in ('razem', r[3])]
    s = [r for r in sek if r[2] is not None and r[3] == 0 and (o == 'razem' or min(int(r[2]), ile - 1) + 1 == o)]
    po = [r for r in przerwy if o in ('razem', r[2])]
    if o == 'razem':
        od, do = start, jazda[-1]['t']
    else:
        od = start if o == 1 else konce[o - 1]
        do = konce[o] if o < len(konce) else jazda[-1]['t']
    dr = sum(math.hypot(b['x'] - a['x'], b['y'] - a['y']) for a, b in zip(c, c[1:]) if b['t'] - a['t'] < 1)
    post = sum(r[6] for r in po)
    od_ = [r[9] for r in m]
    ba = [r[10] for r in s if r[10]]
    wiersze.append([o, do - od, post, do - od - post, dr, dr / (do - od - post), sr([100 * r['cte'] for r in w]),
                    max(100 * r['cte'] for r in w), len(m),
                    st.median(od_) if od_ else None, min(od_) if od_ else None, sum(x < 2 for x in od_), len(po),
                    sr([r[7] for r in s if r[7]]), sr([abs(r[6]) for r in s if r[6] is not None]),
                    sr(ba[:3]), sr(ba[-3:]), sr([r[12] for r in s]), sr([r[13] for r in s]),
                    100 * sr([x['zg'] for x in c]), 100 * min(x['zg'] for x in c if x['zg'] is not None)])
zapis('01_okrazenia.csv',
      ['okrazenie', 'czas_s', 'postoje_s', 'czas_jazdy_s', 'droga_m', 'srednia_predkosc_m_s', 'odchylka_od_toru_srednia_cm',
       'odchylka_od_toru_max_cm', 'miniete_przeszkody', 'odstep_mediana_cm', 'odstep_min_cm', 'odstep_ponizej_2cm', 'liczba_postojow', 'gaz_sredni',
       'skret_sredni_modul', 'bateria_poczatek_V', 'bateria_koniec_V', 'CPU_Jetson_proc', 'CPU_RP4_proc',
       'zgodnosc_lidar_mapa_srednia_proc', 'zgodnosc_lidar_mapa_min_proc'], wiersze)

for x in konsola:
    if x.startswith('OKRAZENIE'):
        print(x)
for r in wiersze:
    print(' '.join('-' if x is None else ('%.1f' % x if isinstance(x, float) else str(x)) for x in r))
