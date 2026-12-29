#!/usr/bin/env python3
"""The Utah ravine: every rock, ledge, fin, roof and wall is a convex solid (exact collision by math, same solids are drawn on the page).

A course is a list of pieces {v (n x 3, m), kind, tone}; kind: ground, rock, ledge, wall, fin, roof (static), loose (free stones).
Terrain gives the planner an exact height map (highest walkable top under the roofs) and a ceiling map, both from the hull planes."""
import copy, numpy as np
from scipy.spatial import ConvexHull

RAVINE_HALF = 0.95                 # ravine floor half width (m); the walls start here


class Course:
    def __init__(s, seed=3):
        s.p = []; s.rng = np.random.default_rng(seed); s.sections = []; s.profile = []; s.squeeze = []; s.x_end = 0.0; s.holes = []

    def add(s, v, kind, tone=0.5, **kw):
        v = np.asarray(v, float); h = ConvexHull(v); s.p.append(dict(v=v[h.vertices], kind=kind, tone=float(tone), **kw)); return s.p[-1]

    def prism(s, poly, z0, z1, kind, tone=0.5, taper=0.0, jitter=0.0):
        if z1 - z0 < .002: return None                                              # a layer cut off at the top: too thin to be a rock (and to simulate)
        poly = np.asarray(poly, float); c = poly.mean(0); top = c + (poly - c) * (1 - taper)
        a = np.c_[poly, np.full(len(poly), z0)]; b = np.c_[top, np.full(len(poly), z1)]
        if jitter: b[:, 2] += s.rng.uniform(-jitter, jitter, len(b))
        return s.add(np.vstack([a, b]), kind, tone)

    # ---- ground: slickrock shelves; the riser between two levels is a row of blocks with an uneven front edge
    def ground(s, x0, x1, z, tone=0.5):
        s.profile.append((x0, x1, z)); s.x_end = max(s.x_end, x1)
        s.prism([(x0, -1.9), (x1, -1.9), (x1, 1.9), (x0, 1.9)], z - 0.5, z, "ground", tone)

    def ledge_edge(s, x, z_hi, z_lo, up, amp=0.035, tone=0.4):
        """uneven slab edge at x: blocks reach amp past the ledge line on the low side."""
        y = -1.3
        while y < 1.3:
            w = s.rng.uniform(0.14, 0.30); d = s.rng.uniform(0.2, 1.0) * amp; sg = -1 if up else 1
            s.prism([(x, y), (x, y + w), (x + sg * d, y + w - 0.012), (x + sg * d * s.rng.uniform(.6, 1), y + 0.012)], z_lo - 0.1, z_hi, "ledge", tone + s.rng.uniform(-.1, .1)); y += w

    # ---- a rock: squashed random hull resting on z
    def rock(s, x, y, z, size, h, kind="rock", tone=None, flat=0.55):
        r = s.rng; n = 14; u = r.normal(size=(n, 3)); u /= np.linalg.norm(u, axis=1)[:, None]
        v = u * [size / 2 * r.uniform(.8, 1.2), size / 2 * r.uniform(.7, 1.05), h]
        a = r.uniform(0, np.pi); v[:, :2] = v[:, :2] @ np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        v[:, 2] = np.clip(v[:, 2], -0.4 * h, h * r.uniform(1 - flat, 1.0)); v[:, 2] *= h / v[:, 2].max()
        return s.add(v + [x, y, z], kind, r.uniform(.25, .8) if tone is None else tone)

    def rubble(s, x0, x1, z, hmin, hmax, density=55, half=0.75):
        """embedded rubble: density = stones per m2; bigger stones first, no two centres closer than 0.7 of their sizes."""
        A = (x1 - x0) * 2 * half; n = int(A * density); pts = []
        for i in range(n * 6):
            if len(pts) >= n: break
            f = 1 - len(pts) / n; h = hmin + (hmax - hmin) * f ** 1.6 * s.rng.uniform(.75, 1.0) if len(pts) else hmax
            sz = np.clip(h * s.rng.uniform(1.9, 3.2), 0.05, 0.26); x = s.rng.uniform(x0 + sz / 2, x1 - sz / 2); y = s.rng.uniform(-half, half)
            if all(np.hypot(x - a, y - b) > 0.42 * (sz + c) for a, b, c in pts): pts.append((x, y, sz)); s.rock(x, y, z, sz, h)

    def loose(s, x0, x1, z, n, hmin=0.02, hmax=0.04, half=0.42):
        pts = []
        for _ in range(n * 40):
            if len(pts) >= n: break
            h = s.rng.uniform(hmin, hmax); sz = h * s.rng.uniform(1.5, 2.2); x = s.rng.uniform(x0, x1); y = s.rng.uniform(-half, half)
            if all(np.hypot(x - a, y - b) > 0.75 * (sz + c) for a, b, c in pts):
                pts.append((x, y, sz)); r = s.rng; u = r.normal(size=(12, 3)); u /= np.linalg.norm(u, axis=1)[:, None]
                v = u * [sz / 2, sz / 2 * r.uniform(.7, 1), h / 2]; H = ConvexHull(v); v = v[H.vertices]
                s.p.append(dict(v=v, kind="loose", tone=float(r.uniform(.3, .8)), pos=[float(x), float(y), float(z - v[:, 2].min() + 0.001)], vol=float(H.volume)))

    # ---- rock fin with a window (tight hole)
    def window(s, x0, x1, z, W, H, tone=0.35, top=None):
        w = W / 2; r = s.rng; T = top or 1.45; k = 5
        for sg in (1, -1):                                    # jambs: stacked blocks, the inner faces touch the W line at their proudest point
            zz = z - 0.05; i = 0
            while zz < z + T:
                h = r.uniform(.16, .30); a = 0.0 if i % 2 == 0 else r.uniform(0.01, 0.035); f = r.uniform(-.02, .02, 4)
                s.prism([(x0 + f[0], sg * (w + a)), (x1 + f[1], sg * (w + a + r.uniform(0, .015))), (x1 + f[2] + .05, sg * 1.9), (x0 + f[3] - .05, sg * 1.9)], zz, min(zz + h, z + T), "fin", tone + r.uniform(-.12, .12)); zz += h; i += 1
        s.prism([(x0 - .03, -w - .12), (x1 + .03, -w - .12), (x1 + .02, w + .12), (x0 - .02, w + .12)], z + H, z + T, "roof", tone)
        s.squeeze.append(dict(x0=x0, x1=x1, W=W, H=H, z=z))

    # ---- long low overhang (crawl-through)
    def tunnel(s, x0, x1, z, W, H, tone=0.45, thick=0.32):
        r = s.rng; w = W / 2; x = x0; i = 0
        while x < x1 - 1e-6:
            L = min(r.uniform(.18, .30), x1 - x); L = x1 - x if x1 - x - L < .1 else L; a = 0.0 if i % 2 == 0 else r.uniform(.004, .022)
            s.prism([(x, -1.9), (x + L, -1.9), (x + L, 1.9), (x, 1.9)], z + H + a, z + H + thick + r.uniform(0, .08), "roof", tone + r.uniform(-.1, .1))
            for sg in (1, -1):
                b = 0.0 if i % 2 else r.uniform(.0, .03)
                s.prism([(x, sg * (w + b)), (x + L, sg * (w + b)), (x + L, sg * 1.9), (x, sg * 1.9)], z - .05, z + H + a, "fin", tone + r.uniform(-.12, .1))
            x += L; i += 1
        s.squeeze.append(dict(x0=x0, x1=x1, W=W, H=H, z=z))

    # ---- slickrock with potholes: cells with an n-gon hole, each cut into convex wedges
    def potholes(s, x0, x1, z, depth, holes, tone=0.55, half=1.9):
        """holes: list of (x, y, r).  Ground from x0 to x1 is built around them."""
        s.profile.append((x0, x1, z)); s.x_end = max(s.x_end, x1); s.holes += [(a, b, c, depth, z) for a, b, c in holes]
        s.prism([(x0, -half), (x1, -half), (x1, half), (x0, half)], z - 0.5 - depth, z - depth, "ground", tone - .15)
        xs = sorted(holes); cols = []; edges = [x0] + [(a[0] + b[0]) / 2 for a, b in zip(xs[:-1], xs[1:]) if abs(a[0] - b[0]) > 1e-3] + [x1]
        groups = {}
        for h in holes:
            i = int(np.searchsorted(edges, h[0]) - 1); groups.setdefault(i, []).append(h)
        for i in range(len(edges) - 1):
            a, b = edges[i], edges[i + 1]; hs = sorted(groups.get(i, []), key=lambda h: h[1]); ys = [-half] + [(p[1] + q[1]) / 2 for p, q in zip(hs[:-1], hs[1:])] + [half]
            for j, (hx, hy, hr) in enumerate(hs):
                lo, hi = ys[j], ys[j + 1]; n = 10; an = np.linspace(0, 2 * np.pi, n + 1)[:-1] + s.rng.uniform(0, .5); rr = hr * s.rng.uniform(.88, 1.0, n)
                ring = np.c_[hx + rr * np.cos(an), hy + rr * np.sin(an)]
                def out(p):
                    d = p - [hx, hy]; t = min((b - hx) / d[0] if d[0] > 1e-9 else 1e9, (a - hx) / d[0] if d[0] < -1e-9 else 1e9, (hi - hy) / d[1] if d[1] > 1e-9 else 1e9, (lo - hy) / d[1] if d[1] < -1e-9 else 1e9); return np.array([hx, hy]) + d * t
                O = [out(p) for p in ring]; C = [np.array(c) for c in ((b, hi), (a, hi), (a, lo), (b, lo))]
                for m in range(n):
                    p, q = ring[m], ring[(m + 1) % n]; P, Q = O[m], O[(m + 1) % n]; poly = [p, P]
                    A0 = np.arctan2(*(P - [hx, hy])[::-1]); A1 = np.arctan2(*(Q - [hx, hy])[::-1])
                    for c in C:
                        ac = np.arctan2(*(c - [hx, hy])[::-1])
                        if 1e-9 < (ac - A0) % (2 * np.pi) < (A1 - A0) % (2 * np.pi) - 1e-9: poly.append(c)
                    poly += [Q, q]; s.prism(poly, z - depth - .02, z, "ground", tone)

    # ---- canyon walls: stacked sandstone beds, leaning back; outside the walking lane
    def walls(s, x0, x1, half=RAVINE_HALF, top=2.0, basin=0.9):
        r = s.rng
        for sg in (1, -1):
            x = x0
            while x < x1:
                L = r.uniform(.45, .85); z = -0.35; k = 0; o = r.uniform(0, .10); e = 0.0
                for end in (x0 + .9, x1 - .9):                                  # the ravine opens into a basin at both ends
                    e = max(e, basin * np.clip(1 - abs(x + L / 2 - (x0 if end < (x0 + x1) / 2 else x1)) / 1.3, 0, 1) ** 1.5)
                Tt = top * r.uniform(.75, 1.1)
                while z < Tt:
                    h = r.uniform(.12, .34); w = half + e + o + 0.06 * k + r.uniform(0, .07)
                    s.prism([(x - .02, sg * w), (x + L + .02, sg * (w + r.uniform(-.03, .03))), (x + L + .02, sg * (w + .9)), (x - .02, sg * (w + .9))], z, z + h + .005, "wall", 0.5 + 0.45 * np.sin(z * 9.0) + r.uniform(-.08, .08)); z += h; k += 1
                x += L

    # ---------------------------------------------------------------- MuJoCo
    def xml(s, friction=0.7, rho_rock=2300.0):
        A, W, L = [], [], []; f = lambda v: " ".join("%.4f" % a for a in np.ravel(v))
        for i, p in enumerate(s.p):
            A.append('<mesh name="t%d" vertex="%s"/>' % (i, f(p["v"])))
            if p["kind"] == "loose":
                L.append('<body name="loose%d" pos="%s"><freejoint/><geom name="tg%d" class="stone" type="mesh" mesh="t%d" density="%g"/></body>' % (i, f(p["pos"]), i, i, rho_rock))
            else: W.append('<geom name="tg%d" class="terrain" type="mesh" mesh="t%d"/>' % (i, i))
        return "\n".join(A), "\n".join(W), "\n".join(L)


class Terrain:
    def __init__(s, course, res=0.01, x0=-1.2, half=0.80):
        s.c = course; s.res = res; s.x0 = x0; s.y0 = -half; s.nx = int((course.x_end + 0.2 - x0) / res) + 1; s.ny = int(2 * half / res) + 1
        X, Y = np.meshgrid(x0 + np.arange(s.nx) * res, s.y0 + np.arange(s.ny) * res, indexing="ij")
        s.H = np.full(X.shape, -5.0); s.R = np.full(X.shape, 9.0)
        s.L = np.zeros(X.shape)                                              # loose stones: 1 where a hoof would step on one
        for p in course.p:
            if p["kind"] == "loose":
                r = float(np.hypot(p["v"][:, 0], p["v"][:, 1]).max()); s.L = np.maximum(s.L, np.clip((r + .034 - np.hypot(X - p["pos"][0], Y - p["pos"][1])) / .012, 0, 1)); continue
            v = p["v"]; i0, i1 = [int(np.clip(np.floor((a - x0) / res), 0, s.nx)) for a in (v[:, 0].min(), v[:, 0].max() + res)]; j0, j1 = [int(np.clip(np.floor((a - s.y0) / res), 0, s.ny)) for a in (v[:, 1].min(), v[:, 1].max() + res)]
            if i1 <= i0 or j1 <= j0: continue
            x, y = X[i0:i1, j0:j1], Y[i0:i1, j0:j1]; eq = ConvexHull(v).equations; top = np.full(x.shape, 1e9); bot = np.full(x.shape, -1e9); ok = np.ones(x.shape, bool)
            for a, b, c, d in np.unique(eq.round(9), axis=0):
                if c > 1e-6: top = np.minimum(top, -(d + a * x + b * y) / c)
                elif c < -1e-6: bot = np.maximum(bot, -(d + a * x + b * y) / c)
                else: ok &= a * x + b * y + d <= 1e-9
            ok &= top >= bot
            if p["kind"] == "roof": s.R[i0:i1, j0:j1] = np.where(ok, np.minimum(s.R[i0:i1, j0:j1], bot), s.R[i0:i1, j0:j1])
            else: s.H[i0:i1, j0:j1] = np.where(ok, np.maximum(s.H[i0:i1, j0:j1], top), s.H[i0:i1, j0:j1])

    def filtered(s, k):
        """the map as the planner uses it: single wrong cells removed by a k x k median, edges kept."""
        if k < 2: return s
        if getattr(s, "_f", (0, None))[0] != k:
            from scipy import ndimage as N
            t = copy.copy(s); t.H = N.median_filter(s.H, (k, k), mode="nearest"); t._f = (k, t); s._f = (k, t)
        return s._f[1]

    def touched(s, pts, r=.04):
        """the same map with what the hooves ran into added: ground at least this high within r of each point."""
        t = copy.copy(s); t.H = s.H.copy(); X = s.x0 + np.arange(s.nx) * s.res; Y = s.y0 + np.arange(s.ny) * s.res
        for x, y, z in pts: near = (X[:, None] - x) ** 2 + (Y[None] - y) ** 2 < r * r; t.H[near] = np.maximum(t.H[near], z)
        t._f = (getattr(s, "_f", (0, 0))[0], t); return t
    def misread(s, err, rng):
        """the map as a camera would give it: height wrong by err (one sigma, in patches about 5 cm across) and the whole map shifted sideways by about err."""
        from scipy import ndimage as N
        n = N.gaussian_filter(rng.standard_normal(s.H.shape), 2.0); n *= err / n.std(); sh = rng.normal(0, err, 2) / s.res
        s.H = N.shift(s.H, sh, order=1, mode="nearest") + n; s.R = N.shift(s.R, sh, order=0, mode="nearest"); s.L = N.shift(s.L, sh, order=1, mode="nearest"); return s

    def ij(s, x, y): return np.clip(np.round((np.asarray(x) - s.x0) / s.res).astype(int), 0, s.nx - 1), np.clip(np.round((np.asarray(y) - s.y0) / s.res).astype(int), 0, s.ny - 1)
    def h(s, x, y): i, j = s.ij(x, y); return s.H[i, j]
    def roof(s, x0, x1, y=0.26):
        i0, j0 = s.ij(x0, -y); i1, j1 = s.ij(x1, y); return float(s.R[i0:i1 + 1, j0:j1 + 1].min())
    def patch(s, x, y, rx=0.03, ry=0.03):
        i, j = s.ij(x, y); a, b = int(round(rx / s.res)), int(round(ry / s.res)); return s.H[max(i - a, 0):i + a + 1, max(j - b, 0):j + b + 1]


def ravine(seed=3, **k):
    """the full course, about 8 m."""
    P = dict(rubble=0.065, step1=0.08, step2=0.10, win_W=0.60, win_H=0.84, tun_W=0.64, tun_H=0.725, drop1=0.08, drop2=0.12, loose=26); P.update(k)
    c = Course(seed); z1 = P["step1"]; z2 = z1 + P["step2"]; z3 = z2 - P["drop1"]; z4 = z3 - P["drop2"]
    c.ground(-1.6, 2.45, 0.0, .62); c.rubble(0.75, 2.25, 0.0, 0.012, P["rubble"])
    c.ledge_edge(2.45, z1, 0.0, True); c.ground(2.45, 3.0, z1, .5); c.ledge_edge(3.0, z2, z1, True)
    c.ground(3.0, 5.55, z2, .45)
    c.window(3.60, 3.85, z2, P["win_W"], P["win_H"])
    c.tunnel(4.45, 5.30, z2, P["tun_W"], P["tun_H"])
    c.ledge_edge(5.55, z2, z3, False); 
    c.potholes(5.55, 6.95, z3, 0.16, [(5.95, .17, .075), (6.05, -.20, .085), (6.30, .02, .10), (6.42, .30, .07), (6.55, -.22, .08), (6.72, .14, .075)])
    c.ledge_edge(6.95, z3, z4, False); c.ground(6.95, 9.6, z4, .6)
    c.rubble(7.15, 8.35, z4, 0.010, P["rubble"] * .7, density=30); c.loose(7.2, 8.3, z4 + .03, P["loose"])
    c.walls(-1.6, 9.6)
    c.sections = [("Basin start", -.5, .7), ("Rubble field", .7, 2.35), ("Ledges up", 2.35, 3.2), ("Tight hole", 3.2, 4.15), ("Crawl-through", 4.15, 5.45), ("First drop and potholes", 5.45, 6.85), ("Big drop", 6.85, 7.2), ("Loose rubble and basin", 7.2, 9.0)]
    return c


def test(kind, v, seed=3, **k):
    """one obstacle on flat ground, for the limit tests: v = rubble height, step up, step down, hole width, roof height."""
    c = Course(seed)
    if kind == "rubble": c.ground(-1.6, 3.6, 0.0); c.rubble(.55, 2.2, 0, .012, v)
    if kind == "up": c.ground(-1.6, .95, 0.0); c.ledge_edge(.95, v, 0, True); c.ground(.95, 3.6, v)
    if kind == "down": c.ground(-1.6, .95, 0.0); c.ledge_edge(.95, 0, -v, False); c.ground(.95, 3.6, -v)
    if kind == "hole": c.ground(-1.6, 3.6, 0.0); c.window(.95, 1.2, 0, v, k.get("H", .90))
    if kind == "roof": c.ground(-1.6, 3.8, 0.0); c.tunnel(.95, 1.8, 0, k.get("W", .72), v)
    if kind == "pots": c.potholes(-1.6, 3.6, 0.0, .16, [(.80, .17, v), (.95, -.20, v), (1.2, .02, v), (1.32, .30, v), (1.45, -.22, v), (1.62, .14, v)])
    if kind == "loose": c.ground(-1.6, 3.6, 0.0); c.loose(.6, 1.9, 0, 34, v * .6, v)
    c.sections = [(kind, -1, 4)]; return c


if __name__ == "__main__":
    import time; t = time.time(); c = ravine(); T = Terrain(c); print(len(c.p), "pieces", {k: sum(p["kind"] == k for p in c.p) for k in set(p["kind"] for p in c.p)}, "%.2f s" % (time.time() - t))
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    f, a = plt.subplots(2, 1, figsize=(16, 7)); e = (T.x0, T.x0 + T.nx * .01, T.y0, T.y0 + T.ny * .01)
    a[0].imshow(T.H.T, origin="lower", extent=e, vmin=-.2, vmax=.35, cmap="copper"); a[1].imshow(T.R.T, origin="lower", extent=e, vmin=.7, vmax=1.2); plt.savefig("/tmp/course.png", dpi=70)
