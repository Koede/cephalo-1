"""Small headless renderer for the Scabbard rotor / dock videos (numba z-buffer rasteriser).

The project's render.py / geom.py were not restored in the session that wrote the dock feature, so this module stands
in for them with the same look: key + fill light, planar ground shadow, checker floor, fog, 2x supersampling.
Extras used here: screen-door transparency (alpha 0.5 in a 2x2 pattern, resolved by the supersampling) for the
mantle cut-away and the spinning prop discs.
"""
import numpy as np
from numba import njit
from PIL import Image, ImageDraw, ImageFont

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONTB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


def font(size, bold=False):
    return ImageFont.truetype(FONTB if bold else FONT, size)


def man_tris(man, scale=1e-3):
    me = man.to_mesh()
    v = np.asarray(me.vert_properties)[:, :3] * scale
    return v[np.asarray(me.tri_verts)].astype(np.float64)


def xf(tris, R=None, p=None):
    out = tris if R is None else tris @ R.T
    return out if p is None else out + p


def tube(P, r, n=10):
    """Tube through points P (k, 3) with radius r (scalar or per point)."""
    P = np.asarray(P, float); r = np.broadcast_to(r, (len(P),))
    tris = []
    prev = None
    for i in range(len(P)):
        d = P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]; d /= np.linalg.norm(d) + 1e-12
        a = np.cross(d, [0, 0, 1.0]); a = np.cross(d, [1.0, 0, 0]) if np.linalg.norm(a) < 0.2 else a
        if prev is not None:
            a = prev - d * (prev @ d)
        a /= np.linalg.norm(a); prev = a; b = np.cross(d, a)
        th = np.linspace(0, 2 * np.pi, n, endpoint=False)
        ringp = P[i] + r[i] * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b))
        if i > 0:
            for j in range(n):
                k = (j + 1) % n
                tris.append([last[j], last[k], ringp[k]]); tris.append([last[j], ringp[k], ringp[j]])
        last = ringp
    return np.array(tris)


def box(c, R, half):
    v = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float) * half
    v = v @ R.T + c
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return v[np.array(f)]


def disc(c, n, r, seg=28, r0=0.0):
    n = n / np.linalg.norm(n)
    a = np.cross(n, [1.0, 0, 0]); a = np.cross(n, [0, 1.0, 0]) if np.linalg.norm(a) < 0.2 else a
    a /= np.linalg.norm(a); b = np.cross(n, a)
    th = np.linspace(0, 2 * np.pi, seg + 1)
    o = c + r * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b))
    if r0 <= 0:
        return np.array([[c, o[j], o[j + 1]] for j in range(seg)])
    i = c + r0 * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b))
    return np.array([t for j in range(seg) for t in ([i[j], o[j], o[j + 1]], [i[j], o[j + 1], i[j + 1]])])


class Camera:
    def __init__(self, eye, target, fov=38.0, W=1920, H=1080, ss=2):
        self.eye = np.asarray(eye, float); self.W, self.H, self.ss = W * ss, H * ss, ss
        f = np.asarray(target, float) - self.eye; f /= np.linalg.norm(f)
        r = np.cross(f, [0, 0, 1.0]); r /= np.linalg.norm(r); u = np.cross(r, f)
        self.R = np.stack([r, u, f])                      # world -> camera (x right, y up, z forward)
        self.foc = 0.5 * self.H / np.tan(np.radians(fov) / 2)

    def project(self, P):
        q = (P - self.eye) @ self.R.T
        z = np.maximum(q[..., 2], 1e-6)
        return np.stack([self.W / 2 + self.foc * q[..., 0] / z, self.H / 2 - self.foc * q[..., 1] / z, q[..., 2]], -1)


@njit(cache=True)
def _raster(S, col, alpha, img, zb, mode):
    """mode 0 = shaded triangles (col per tri, alpha 1 or 0.5 stipple); mode 1 = shadow (darken ground where z test passes)."""
    H, W = zb.shape
    for i in range(S.shape[0]):
        x0, y0, z0 = S[i, 0, 0], S[i, 0, 1], S[i, 0, 2]
        x1, y1, z1 = S[i, 1, 0], S[i, 1, 1], S[i, 1, 2]
        x2, y2, z2 = S[i, 2, 0], S[i, 2, 1], S[i, 2, 2]
        if z0 < 0.02 or z1 < 0.02 or z2 < 0.02:
            continue
        xa = int(max(np.floor(min(x0, x1, x2)), 0)); xb = int(min(np.ceil(max(x0, x1, x2)), W - 1))
        ya = int(max(np.floor(min(y0, y1, y2)), 0)); yb = int(min(np.ceil(max(y0, y1, y2)), H - 1))
        if xa > xb or ya > yb:
            continue
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-9:
            continue
        iz0, iz1, iz2 = 1.0 / z0, 1.0 / z1, 1.0 / z2
        st = alpha[i] < 0.99
        for y in range(ya, yb + 1):
            py = y + 0.5
            for x in range(xa, xb + 1):
                px = x + 0.5
                w0 = ((y1 - y2) * (px - x2) + (x2 - x1) * (py - y2)) / den
                w1 = ((y2 - y0) * (px - x2) + (x0 - x2) * (py - y2)) / den
                w2 = 1.0 - w0 - w1
                if w0 < 0 or w1 < 0 or w2 < 0:
                    continue
                z = 1.0 / (w0 * iz0 + w1 * iz1 + w2 * iz2)
                if mode == 1:
                    if z < zb[y, x] + 0.004 and img[y, x, 3] < 0.5:
                        img[y, x, 0] *= 0.62; img[y, x, 1] *= 0.62; img[y, x, 2] *= 0.66; img[y, x, 3] = 1.0
                    continue
                if st:
                    if alpha[i] < 0.3:
                        if (x % 2 != 0) or (y % 2 != 0):
                            continue
                    elif (x + y) % 2 == 0:
                        continue
                if z < zb[y, x]:
                    zb[y, x] = z
                    img[y, x, 0] = col[i, 0]; img[y, x, 1] = col[i, 1]; img[y, x, 2] = col[i, 2]; img[y, x, 3] = 2.0


@njit(cache=True)
def _ground(img, zb, eye, R, foc, gz, tile, c0, c1, sky):
    H, W = zb.shape
    for y in range(H):
        cy = -(y + 0.5 - H / 2) / foc
        for x in range(W):
            cx = (x + 0.5 - W / 2) / foc
            dx = cx * R[0, 0] + cy * R[1, 0] + R[2, 0]; dy = cx * R[0, 1] + cy * R[1, 1] + R[2, 1]; dz = cx * R[0, 2] + cy * R[1, 2] + R[2, 2]
            hit = False
            if abs(dz) > 1e-9:
                tt = (gz - eye[2]) / dz
                if tt > 0:
                    hit = True
            if hit:
                px = eye[0] + dx * tt; py = eye[1] + dy * tt
                k = (int(np.floor(px / tile)) + int(np.floor(py / tile))) % 2
                fog = min(max((tt - 3.0) / 14.0, 0.0), 1.0)
                for c in range(3):
                    g = c0[c] if k == 1 else c1[c]
                    img[y, x, c] = g * (1 - fog) + sky[c] * fog
                zb[y, x] = tt
            else:
                for c in range(3):
                    img[y, x, c] = sky[c]


@njit(cache=True)
def _down(img, s, out):
    H, W = out.shape[0], out.shape[1]
    for y in range(H):
        for x in range(W):
            for c in range(3):
                a = 0.0
                for j in range(s):
                    for i in range(s):
                        a += img[y * s + j, x * s + i, c]
                v = a / (s * s)
                out[y, x, c] = np.uint8(min(max(v, 0.0), 1.0) * 255)


class Scene:
    """Collect coloured triangle batches, then render."""
    def __init__(self):
        self.T, self.C, self.A = [], [], []

    def add(self, tris, color, alpha=1.0):
        if len(tris) == 0:
            return
        self.T.append(np.asarray(tris, float)); self.C.append(np.tile(np.asarray(color, float), (len(tris), 1))); self.A.append(np.full(len(tris), alpha))

    def render(self, cam, light=(-0.45, -0.35, 0.82), ground_z=0.0, sky=(0.93, 0.95, 0.97), ground=((0.80, 0.82, 0.84), (0.72, 0.745, 0.77)), tile=0.25, shadow=True):
        T = np.concatenate(self.T); Cc = np.concatenate(self.C); A = np.concatenate(self.A)
        L = np.asarray(light, float); L /= np.linalg.norm(L)
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); nn = np.linalg.norm(n, axis=1); n /= (nn[:, None] + 1e-15)
        view = cam.eye - T.mean(1); view /= np.linalg.norm(view, axis=1)[:, None]
        n = np.where(((n * view).sum(1) < 0)[:, None], -n, n)
        dif = np.clip(n @ L, 0, 1); fill = np.clip(n @ np.array([0.5, 0.6, 0.3]), 0, 1); rim = (1 - np.clip((n * view).sum(1), 0, 1)) ** 3
        sh = 0.34 + 0.62 * dif + 0.16 * fill + 0.10 * rim
        col = np.clip(Cc * sh[:, None], 0, 1)
        H, W = cam.H, cam.W
        img = np.zeros((H, W, 4)); zb = np.full((H, W), 1e9)
        _ground(img, zb, cam.eye, cam.R, cam.foc, ground_z, tile, np.array(ground[0], float), np.array(ground[1], float), np.array(sky, float))
        if shadow:
            k = (T[..., 2] - ground_z) / L[2]
            Tp = T - k[..., None] * L; Tp[..., 2] = ground_z
            keep = A > 0.3
            _raster(cam.project(Tp[keep]), col[keep], A[keep], img, zb, 1)
        _raster(cam.project(T), col, A, img, zb, 0)
        out = np.zeros((H // cam.ss, W // cam.ss, 3), np.uint8)
        _down(img, cam.ss, out)
        return Image.fromarray(out)


def bar(draw, x, y, w, h, frac, color, label, value, f, limit=None):
    draw.rectangle([x, y, x + w, y + h], fill=(225, 228, 232))
    draw.rectangle([x, y, x + int(w * np.clip(frac, 0, 1)), y + h], fill=color)
    if limit is not None:
        lx = x + int(w * limit); draw.line([lx, y - 3, lx, y + h + 3], fill=(40, 40, 40), width=2)
    draw.text((x, y - f.size - 4), label, fill=(30, 34, 40), font=f)
    tw = draw.textlength(value, font=f)
    draw.text((x + w - tw, y - f.size - 4), value, fill=(30, 34, 40), font=f)
