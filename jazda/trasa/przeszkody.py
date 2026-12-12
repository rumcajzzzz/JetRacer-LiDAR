import math

import numpy as np

RAMP = 36
LEAD = 8
TAIL = 3
HALF = 0.10
MARGIN = 0.06
MAX_OFF = 0.35
STOP_D = 0.05
STOP_GAP = 20
RAMP_MIN = 20
K_MAX = 1 / 0.40
BIAS_IN = 0.02
WALL_GAP = 0.08
KEEP_GAP = 0.05
EARLY = 5
CONFIRM = 3
RECENT = 8
CAM_WIDEN = 50
STOP_CLEAR = 0.06
CLEAR_GAP = 25
CLEAR_SCANS = 3
FRONT = (0.20, 0.50, 0.12, 0.22)
AGREE_MIN = 0.55
AGREE_SCANS = 3
MISSES = 5
ROOM_MAX = 1.0


def read_map(yaml_path):
    meta = {}
    for line in open(yaml_path):
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    origin = [float(t) for t in meta['origin'].strip('[]').split(',')]
    img = meta['image']
    if not img.startswith('/'):
        img = yaml_path.rsplit('/', 1)[0] + '/' + img
    data = open(img, 'rb').read()
    parts, i = [], 0
    while len(parts) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    i += 1
    w, h = int(parts[1]), int(parts[2])
    return {'res': float(meta['resolution']), 'ox': origin[0], 'oy': origin[1], 'w': w, 'h': h,
            'px': data[i:i + w * h]}


def occupied(m, x, y, r=4):
    cx = int((x - m['ox']) / m['res'])
    cy = int((y - m['oy']) / m['res'])
    w, h, px = m['w'], m['h'], m['px']
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            i, j = cx + dx, cy + dy
            if 0 <= i < w and 0 <= j < h and px[(h - 1 - j) * w + i] < 100:
                return True
    return False


def scan_points(ranges, angle_min, angle_inc, range_min, lx, ly, lyaw, max_r):
    out = []
    for k, r in enumerate(ranges):
        if math.isfinite(r) and range_min < r < max_r:
            a = lyaw + angle_min + k * angle_inc
            out.append((lx + r * math.cos(a), ly + r * math.sin(a)))
    return out


def agreement(points, m):
    pts = points[::4]
    if len(pts) < 20:
        return None
    return sum(occupied(m, x, y, 2) for x, y in pts) / len(pts)


def wall_field(m, reach=0.15):
    g = (np.frombuffer(m['px'], dtype=np.uint8).reshape(m['h'], m['w'])[::-1] < 100)
    r = int(reach / m['res'])
    pad = np.pad(g, r)
    f = np.zeros(g.shape, dtype=np.float32)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            w = math.exp(-((dx * dx + dy * dy) * m['res'] ** 2) / (2 * 0.04 ** 2))
            f = np.maximum(f, w * pad[r + dy:r + dy + g.shape[0], r + dx:r + dx + g.shape[1]])
    return f


def align(points, pivot, m, field, max_yaw=math.radians(8.0), max_xy=0.12):
    if len(points) < 60:
        return points, (0.0, 0.0, 0.0)
    a = np.asarray(points, dtype=np.float64)
    b = a[::max(1, len(a) // 200)] - pivot
    h, w = field.shape

    def best(c0, ry, rxy, ny, nxy):
        top = (-1.0, c0)
        sh = np.linspace(-rxy, rxy, nxy)
        for t in c0[2] + np.linspace(-ry, ry, ny):
            c, s = math.cos(t), math.sin(t)
            x = pivot[0] + c * b[:, 0] - s * b[:, 1]
            y = pivot[1] + s * b[:, 0] + c * b[:, 1]
            for dx in c0[0] + sh:
                i = ((x + dx - m['ox']) / m['res']).astype(int)
                for dy in c0[1] + sh:
                    j = ((y + dy - m['oy']) / m['res']).astype(int)
                    ok = (i >= 0) & (i < w) & (j >= 0) & (j < h)
                    v = float(field[j[ok], i[ok]].sum()) - 0.02 * len(b) * (abs(t) / max_yaw + math.hypot(dx, dy) / max_xy)
                    if v > top[0]:
                        top = (v, (dx, dy, t))
        return top[1]

    d = best((0.0, 0.0, 0.0), max_yaw, max_xy, 9, 5)
    d = best(d, max_yaw / 8, max_xy / 4, 5, 3)
    c, s = math.cos(d[2]), math.sin(d[2])
    q = a - pivot
    out = np.stack([pivot[0] + d[0] + c * q[:, 0] - s * q[:, 1], pivot[1] + d[1] + s * q[:, 0] + c * q[:, 1]], axis=1)
    return [tuple(p) for p in out.tolist()], d


def move(points, pivot, d):
    c, s = math.cos(d[2]), math.sin(d[2])
    return [(pivot[0] + d[0] + c * (x - pivot[0]) - s * (y - pivot[1]),
             pivot[1] + d[1] + s * (x - pivot[0]) + c * (y - pivot[1])) for x, y in points]


def hits_of(points, oval, idx, direction, look, lane, m=None, tag=0, wall_points=None):
    n = len(oval)
    hits = []
    for (x, y), (wx, wy) in zip(points, wall_points or points):
        if m is not None and occupied(m, wx, wy):
            continue
        best = None
        for k in range(-15, look, 2):
            j = (idx + direction * k) % n
            dd = (oval[j][0] - x) ** 2 + (oval[j][1] - y) ** 2
            if best is None or dd < best[0]:
                best = (dd, k, j)
        dd, k, j = best
        if k < LEAD or k >= look - 2 or dd > (lane + 0.1) ** 2:
            continue
        yaw = oval[j][2]
        d = (x - oval[j][0]) * math.sin(yaw) - (y - oval[j][1]) * math.cos(yaw)
        if abs(d) <= lane:
            hits.append((k, d, tag))
    return hits


def cluster(hits):
    if len(hits) < 3:
        return None, set()
    hits = sorted(hits)
    cl = [hits[0]]
    for hh in hits[1:]:
        if hh[0] - cl[-1][0] <= 10:
            cl.append(hh)
        else:
            break
    if len(cl) < 3:
        return None, set()
    ks = [hh[0] for hh in cl]
    ds = [hh[1] for hh in cl]
    return (min(ks), max(ks), min(ds), max(ds)), set(hh[2] for hh in cl)


def clusters(hits):
    out, cur = [], []
    for hh in sorted(hits):
        if cur and hh[0] - cur[-1][0] > 10:
            out.append(cur)
            cur = []
        cur.append(hh)
    if cur:
        out.append(cur)
    return [((c[0][0], c[-1][0], min(h[1] for h in c), max(h[1] for h in c)), set(h[2] for h in c))
            for c in out if len(c) >= 3]


def merge_all(hl, hc):
    own, seen = [], []
    for k, d, t in hc:
        if any(-6 <= k - a <= 15 and abs(d - b) <= 0.12 for a, b, _ in hl):
            seen.append(k)
        else:
            own.append((k, d, t))
    out = []
    lidar = clusters(hl)
    own = [h for h in own if h[0] <= CAM_WIDEN or not any(d[0] - 15 <= h[0] <= d[1] + 15 for d, _ in lidar)]
    for det, tags in clusters(hl + own):
        if tags == {0} and any(det[0] - 6 <= k <= det[1] + 15 for k in seen):
            tags = {0, 1}
        out.append((det, tags))
    return out


def merge(hl, hc):
    own = []
    near = False
    for k, d, t in hc:
        if any(-6 <= k - a <= 15 and abs(d - b) <= 0.12 for a, b, _ in hl):
            near = True
        else:
            own.append((k, d, t))
    det, tags = cluster(hl + own)
    if det is not None and near and tags == {0}:
        tags = {0, 1}
    return det, tags


def detect(points, oval, idx, direction, look, lane, m=None):
    return cluster(hits_of(points, oval, idx, direction, look, lane, m))[0]


def room_profile(m, oval):
    out = []
    for x, y, yaw in oval:
        d = 0.0
        while d < ROOM_MAX:
            cx = int((x + d * math.sin(yaw) - m['ox']) / m['res'])
            cy = int((y - d * math.cos(yaw) - m['oy']) / m['res'])
            if not (0 <= cx < m['w'] and 0 <= cy < m['h']) or m['px'][(m['h'] - 1 - cy) * m['w'] + cx] < 250:
                break
            d += 0.01
        out.append(d)
    return out


def fits(profile, idx, direction, off, k0, k1, gap=WALL_GAP):
    n = len(profile)
    r = ramp_len(off)
    for k in range(int(k0) - LEAD - r, int(k1) + TAIL + r + 1):
        v = off * weight(k, k0, k1, r)
        if v > 0.01 and v + HALF + gap > profile[(idx + direction * k) % n]:
            return False
    return True


def side_of(dmin, dmax, free=None):
    off_out = max(0.0, dmax + HALF + MARGIN)
    off_in = dmin - HALF - MARGIN
    if off_out >= -off_in - BIAS_IN:
        return -1
    return 1 if free is not None and free(off_out) else -1


def plan_offset(ob):
    if ob[4] > 0:
        return max(0.0, min(MAX_OFF, ob[3] + HALF + MARGIN))
    return min(0.0, max(-MAX_OFF, ob[2] - HALF - MARGIN))


def ramp_len(off):
    n = math.pi * math.sqrt(abs(off) / (2 * K_MAX)) / 0.02
    return max(RAMP_MIN, min(RAMP, int(math.ceil(n))))


def weight(p, p0, p1, r=RAMP):
    a, b = p0 - LEAD, p1 + TAIL
    if p < a - r or p > b + r:
        return 0.0
    if p < a:
        return 0.5 - 0.5 * math.cos(math.pi * (p - (a - r)) / r)
    if p > b:
        return 0.5 - 0.5 * math.cos(math.pi * ((b + r) - p) / r)
    return 1.0


def offset_at(p, obstacles):
    pos = neg = 0.0
    for ob in obstacles:
        off = plan_offset(ob)
        v = off * weight(p, ob[0], ob[1], ramp_len(off))
        pos = max(pos, v)
        neg = min(neg, v)
    return pos + neg


def center(ob):
    c = sorted(e[0] for e in ob[6])
    return c[len(c) // 2]


def extent(cs):
    lo = sorted(e[1] for e in cs)
    hi = sorted(e[2] for e in cs)
    k = len(cs) // 4
    return lo[k], hi[len(cs) - 1 - k]


def update(obstacles, det, progress, lane, room=None):
    k0, k1, dmin, dmax = det
    p0, p1 = progress + k0, progress + k1
    c = (dmin + dmax) / 2
    for i, ob in enumerate(obstacles):
        q0, q1, e0, e1, sd, st, cs = ob
        if p0 <= q1 + 10 and p1 >= q0 - 10:
            m0 = min(p0, q0)
            cs.append((c, dmin, dmax))
            if progress < m0 - LEAD - RAMP:
                del cs[:-RECENT]
            e0, e1 = extent(cs)
            if (sd > 0 and progress >= m0 - LEAD - RAMP and room is not None
                    and not room(e1 + HALF + MARGIN, m0 - progress, max(p1, q1) - progress, KEEP_GAP)):
                m0, p1, q1, e1 = q0, q1, q1, ob[3]
            nob = (m0, max(p1, q1), e0, e1, sd, st, cs)
            if progress < m0 - LEAD - RAMP or (len(cs) <= EARLY and progress < m0 - STOP_GAP):
                gap = KEEP_GAP if sd > 0 else WALL_GAP
                side = side_of(nob[2], nob[3], room and (lambda off: room(off, nob[0] - progress, nob[1] - progress, gap)))
                nob = nob[:4] + (side, abs(center(nob)) <= STOP_D, cs)
            elif st and progress < m0 - CLEAR_GAP and abs(center(nob[:6] + (cs[-CLEAR_SCANS:],))) > STOP_CLEAR:
                del cs[:-CLEAR_SCANS]
                e0, e1 = extent(cs)
                nob = (m0, nob[1], e0, e1, side_of(e0, e1, room and (lambda off: room(off, m0 - progress, nob[1] - progress))), False, cs)
            obstacles[i] = nob
            return False
    obstacles.append((p0, p1, dmin, dmax, side_of(dmin, dmax, room and (lambda off: room(off, k0, k1))), abs(c) <= STOP_D, [(c, dmin, dmax)]))
    return True


def blocked(points, pose, direction=1):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    k = 0
    for x, y in points:
        dx, dy = x - pose[0], y - pose[1]
        if FRONT[0] < c * dx + s * dy < FRONT[1] and -FRONT[2] < direction * (c * dy - s * dx) < FRONT[3]:
            k += 1
    return k >= 3


def next_stop(obstacles, progress):
    best = None
    for ob in obstacles:
        if ob[5] and ob[0] - STOP_GAP > progress - 15 and (best is None or ob[0] < best[0]):
            best = ob
    return best


def forget(obstacles, seen):
    out, now = [], {}
    for ob in obstacles:
        m = len(ob[6])
        last, miss = seen.get(id(ob[6]), (0, 0))
        miss = 0 if m > last else miss + 1
        if m < CONFIRM and miss >= MISSES:
            continue
        now[id(ob[6])] = (m, miss)
        out.append(ob)
    seen.clear()
    seen.update(now)
    return out


def prune(obstacles, progress):
    return [ob for ob in obstacles if progress <= ob[1] + TAIL + RAMP]


def finish(obstacles, target, gap=STOP_GAP):
    stop, block = target, None
    for ob in obstacles:
        if ob[0] - 25 <= target <= ob[1] + TAIL + 12 and ob[0] - gap < stop:
            stop, block = ob[0] - gap, ob
    return stop, block
