"""Stand-in for the missing `sk3d` sketch library (the original lived only in the old /home/claude/octodrone workspace).

Only the geometry side is rebuilt: every primitive is recorded as flat polygons in `Scene.polys` (metres) with its
colour in `Scene.cols`, which is all the chassis / receiver code (chassis_v3, chassis_v4, equo_v2, sketch_body) and the
render_scene2 exporter read back.  Drawing calls (figure, panel_text, save, text, line, ground, done) are no-ops.
Signatures follow how the project code calls them:
  poly(pts, fc, alpha, ec, shade)          cyl(p0, p1, r, fc, n, r1=None, caps=True, alpha)
  tube(pts, r, fc, n, balls=True)          sphere(c, r, fc, n)            box(centre, (dx, dy, dz) full size, fc)
  dome(c, r, h, fc, alpha, n)  (+z cap)    disc(c, r, normal, fc, alpha)  ring((x, y), r_in, r_out, z0, z1, fc)
"""
import collections
import numpy as np

COL = collections.defaultdict(lambda: "#888888", {
    "horse": "#4f6f93", "frame": "#6f7c8a", "bar": "#9aa3ad", "act": "#2c2f34", "pack": "#3d6b3d", "spring": "#b5523b",
    "tpu": "#e0782a", "octo": "#d8d4cc", "octo2": "#bfb8aa", "latch": "#c9661f", "belt": "#1d1d1d", "hi": "#d33"})


def rot(axis, deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return {"x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
            "y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


def _frame(d):
    d = np.asarray(d, float); d = d / np.linalg.norm(d)
    a = np.array([1.0, 0, 0]) if abs(d[0]) < 0.9 else np.array([0, 1.0, 0])
    u = np.cross(d, a); u /= np.linalg.norm(u); v = np.cross(d, u)
    return u, v


class Scene:
    def __init__(s, *a, **k):
        s.polys, s.cols = [], []

    # ---------------------------------------------------------------- the one real primitive
    def poly(s, pts, fc="#888888", alpha=1.0, ec=None, shade=True):
        s.polys.append(np.asarray(pts, float)); s.cols.append((fc, alpha))

    # ---------------------------------------------------------------- solids as polygons
    def cyl(s, p0, p1, r, fc="#888888", n=16, r1=None, caps=True, alpha=1.0, **k):
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        if np.linalg.norm(p1 - p0) < 1e-12: return
        r1 = r if r1 is None else r1
        u, v = _frame(p1 - p0); th = np.linspace(0, 2 * np.pi, n + 1)
        A = [p0 + r * (np.cos(t) * u + np.sin(t) * v) for t in th]
        B = [p1 + r1 * (np.cos(t) * u + np.sin(t) * v) for t in th]
        for i in range(n): s.poly([A[i], A[i + 1], B[i + 1], B[i]], fc, alpha)
        if caps:
            s.poly(A[:-1][::-1], fc, alpha); s.poly(B[:-1], fc, alpha)

    def tube(s, pts, r, fc="#888888", n=8, balls=True, alpha=1.0, **k):
        pts = [np.asarray(p, float) for p in pts]
        for a, b in zip(pts[:-1], pts[1:]): s.cyl(a, b, r, fc, n=n, caps=not balls, alpha=alpha)
        if balls:
            for p in pts: s.sphere(p, r, fc, n=max(n, 6), alpha=alpha)

    def sphere(s, c, r, fc="#888888", n=10, alpha=1.0, **k):
        c = np.asarray(c, float); m = max(n // 2, 3)
        th = np.linspace(0, np.pi, m + 1); ph = np.linspace(0, 2 * np.pi, n + 1)
        P = lambda i, j: c + r * np.array([np.sin(th[i]) * np.cos(ph[j]), np.sin(th[i]) * np.sin(ph[j]), np.cos(th[i])])
        for i in range(m):
            for j in range(n): s.poly([P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)], fc, alpha)

    def box(s, c, size, fc="#888888", alpha=1.0, **k):
        c = np.asarray(c, float); h = np.asarray(size, float) / 2
        V = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * h + c
        for f in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)):
            s.poly(V[list(f)], fc, alpha)

    def dome(s, c, r, h, fc="#888888", alpha=1.0, n=12, **k):
        c = np.asarray(c, float); m = max(n // 2, 3)
        th = np.linspace(0, np.pi / 2, m + 1); ph = np.linspace(0, 2 * np.pi, n + 1)
        P = lambda i, j: c + np.array([r * np.sin(th[i]) * np.cos(ph[j]), r * np.sin(th[i]) * np.sin(ph[j]), h * np.cos(th[i])])
        for i in range(m):
            for j in range(n): s.poly([P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)], fc, alpha)

    def disc(s, c, r, nrm=(0, 0, 1), fc="#888888", alpha=1.0, n=24, **k):
        c = np.asarray(c, float); u, v = _frame(nrm)
        s.poly([c + r * (np.cos(t) * u + np.sin(t) * v) for t in np.linspace(0, 2 * np.pi, n, endpoint=False)], fc, alpha)

    def ring(s, xy, r0, r1, z0, z1, fc="#888888", alpha=1.0, n=32, **k):
        x, y = xy; th = np.linspace(0, 2 * np.pi, n + 1)
        P = lambda r, t, z: np.array([x + r * np.cos(t), y + r * np.sin(t), z])
        for i in range(n):
            a, b = th[i], th[i + 1]
            s.poly([P(r1, a, z0), P(r1, b, z0), P(r1, b, z1), P(r1, a, z1)], fc, alpha)
            s.poly([P(r0, a, z0), P(r0, a, z1), P(r0, b, z1), P(r0, b, z0)], fc, alpha)
            s.poly([P(r0, a, z1), P(r1, a, z1), P(r1, b, z1), P(r0, b, z1)], fc, alpha)
            s.poly([P(r0, a, z0), P(r0, b, z0), P(r1, b, z0), P(r1, a, z0)], fc, alpha)

    # ---------------------------------------------------------------- drawing only: no geometry
    def line(s, *a, **k): pass
    def text(s, *a, **k): pass
    def ground(s, *a, **k): pass
    def done(s, *a, **k): pass
    def octopus(s, *a, **k):
        """the old Cephalo-1 sketch octopus is not rebuilt (equo_v2 draws it on its import-time sheet only); the
        clearance study uses the Cephalo-2 CAD instead"""
        pass


def figure(w=16, h=9, title=None, *a, **k):
    """a real (Agg) matplotlib figure: sketch_body.py draws its sheet on it while importing"""
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(w, h))
    if title: fig.suptitle(title)
    return fig
def panel_text(fig, x=0, y=0, lines=(), *a, **k):
    if fig is not None: fig.text(x, y, "\n".join(lines) if not isinstance(lines, str) else lines)
def save(fig, *a, **k):
    """sheets are not written (the study only needs the geometry)"""
    import matplotlib.pyplot as plt
    if fig is not None: plt.close(fig)
