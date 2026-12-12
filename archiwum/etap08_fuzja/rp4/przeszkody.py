import math

RAMP = 36
LEAD = 8
TAIL = 3
HALF = 0.10
MARGIN = 0.04
MAX_OFF = 0.35
STOP_D = 0.05
STOP_GAP = 20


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


def hits_of(points, oval, idx, direction, look, lane, m=None, tag=0):
    n = len(oval)
    hits = []
    for x, y in points:
        if m is not None and occupied(m, x, y):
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


def detect(points, oval, idx, direction, look, lane, m=None):
    return cluster(hits_of(points, oval, idx, direction, look, lane, m))[0]


def side_of(dmin):
    return 1 if dmin < -0.15 else -1


def plan_offset(ob):
    off = ob[3] + HALF + MARGIN if ob[4] > 0 else ob[2] - HALF - MARGIN
    return max(-MAX_OFF, min(MAX_OFF, off))


def weight(p, p0, p1):
    a, b = p0 - LEAD, p1 + TAIL
    if p < a - RAMP or p > b + RAMP:
        return 0.0
    if p < a:
        return 0.5 - 0.5 * math.cos(math.pi * (p - (a - RAMP)) / RAMP)
    if p > b:
        return 0.5 - 0.5 * math.cos(math.pi * ((b + RAMP) - p) / RAMP)
    return 1.0


def offset_at(p, obstacles):
    best = 0.0
    for ob in obstacles:
        v = plan_offset(ob) * weight(p, ob[0], ob[1])
        if abs(v) > abs(best):
            best = v
    return best


def center(ob):
    c = sorted(ob[6])
    return c[len(c) // 2]


def update(obstacles, det, progress, lane):
    k0, k1, dmin, dmax = det
    p0, p1 = progress + k0, progress + k1
    c = (dmin + dmax) / 2
    for i, ob in enumerate(obstacles):
        q0, q1, e0, e1, sd, st, cs = ob
        if p0 <= q1 + 10 and p1 >= q0 - 10:
            m0 = min(p0, q0)
            cs.append(c)
            nob = (m0, max(p1, q1), min(dmin, e0), max(dmax, e1), sd, st, cs)
            if progress < m0 - LEAD - RAMP:
                nob = nob[:5] + (abs(center(nob)) <= STOP_D, cs)
            obstacles[i] = nob
            return False
    obstacles.append((p0, p1, dmin, dmax, side_of(dmin), abs(c) <= STOP_D, [c]))
    return True


def next_stop(obstacles, progress):
    best = None
    for ob in obstacles:
        if ob[5] and ob[0] - STOP_GAP > progress - 15 and (best is None or ob[0] < best[0]):
            best = ob
    return best


def prune(obstacles, progress):
    return [ob for ob in obstacles if progress <= ob[1] + TAIL + RAMP]


def finish(obstacles, target, gap=STOP_GAP):
    stop, block = target, None
    for ob in obstacles:
        if ob[0] - 25 <= target <= ob[1] + TAIL + 12 and ob[0] - gap < stop:
            stop, block = ob[0] - gap, ob
    return stop, block
