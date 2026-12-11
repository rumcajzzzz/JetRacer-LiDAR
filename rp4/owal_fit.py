import math

R = 0.715
L = 0.98129


def stadium_dist(px, py, cx, cy, th, r=R, l=L):
    dx, dy = px - cx, py - cy
    c, s = math.cos(th), math.sin(th)
    x = dx * c + dy * s
    y = -dx * s + dy * c
    ax = abs(x)
    if ax <= l / 2:
        return abs(y) - r
    return math.hypot(ax - l / 2, y) - r


def cost(params, pts, r=R, l=L):
    cx, cy, th = params[:3]
    rr = params[3] if len(params) > 3 else r
    return sum(stadium_dist(x, y, cx, cy, th, rr, l) ** 2 for x, y in pts)


def nelder_mead(f, x0, step, iters=4000, tol=1e-12):
    n = len(x0)
    simplex = [list(x0)]
    for i in range(n):
        p = list(x0)
        p[i] += step[i]
        simplex.append(p)
    vals = [f(p) for p in simplex]
    for _ in range(iters):
        order = sorted(range(n + 1), key=lambda i: vals[i])
        simplex = [simplex[i] for i in order]
        vals = [vals[i] for i in order]
        if abs(vals[-1] - vals[0]) < tol:
            break
        cen = [sum(p[j] for p in simplex[:-1]) / n for j in range(n)]
        xr = [cen[j] + (cen[j] - simplex[-1][j]) for j in range(n)]
        fr = f(xr)
        if fr < vals[0]:
            xe = [cen[j] + 2 * (cen[j] - simplex[-1][j]) for j in range(n)]
            fe = f(xe)
            simplex[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            simplex[-1], vals[-1] = xr, fr
        else:
            xc = [cen[j] + 0.5 * (simplex[-1][j] - cen[j]) for j in range(n)]
            fc = f(xc)
            if fc < vals[-1]:
                simplex[-1], vals[-1] = xc, fc
            else:
                for i in range(1, n + 1):
                    simplex[i] = [simplex[0][j] + 0.5 * (simplex[i][j] - simplex[0][j]) for j in range(n)]
                    vals[i] = f(simplex[i])
    best = min(range(n + 1), key=lambda i: vals[i])
    return simplex[best], vals[best]


def fit(pts, guess=None, fit_r=False):
    if guess is None:
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        guess = (cx, cy, 0.0)
    best = None
    for dth in (0.0, math.pi / 4, math.pi / 2, -math.pi / 4):
        x0 = [guess[0], guess[1], guess[2] + dth] + ([R] if fit_r else [])
        st = [0.1, 0.1, 0.2] + ([0.05] if fit_r else [])
        p, v = nelder_mead(lambda q: cost(q, pts), x0, st)
        if best is None or v < best[1]:
            best = (p, v)
    p = best[0]
    th = (p[2] + math.pi / 2) % math.pi - math.pi / 2
    res = [stadium_dist(x, y, p[0], p[1], th, p[3] if fit_r else R) for x, y in pts]
    return p[0], p[1], th, (p[3] if fit_r else R), res
