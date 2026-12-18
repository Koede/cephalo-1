"""Parametric anatomical right-hand model (smooth lofted skin, jointed fingers and thumb).

Frame (mm): x along the index finger from the index MCP flexion axis (+ toward the fingertip),
y toward the thumb (radial), z up from the index finger centreline (dorsal).  Right hand, palm down.
Flexion angles are in degrees, positive = toward the palm (rotates +x toward -z), same as handexo_cad.rot_y.

The skin is built from superellipse rings lofted along each digit's bending centreline, so the surface is
smooth and watertight.  All dimensions come from HP (a dict).  `load_params(json)` fills HP from the
real-hand dataset (ANSUR II etc.); the defaults below are the 50th percentile adult male as used in the study.

    from hand_model import Hand
    h = Hand()                       # default parameters
    m = h.manifold(index=(0, 0, 0))  # manifold3d solid, whole hand, index flexed (MCP, PIP, DIP)
    h.joints(index=(30, 0, 0))       # dict of joint centres
"""
import json, os
import numpy as np
import trimesh
import manifold3d as mf
from scipy.interpolate import PchipInterpolator

M = mf.Manifold

# ----------------------------------------------------------------------------------------------- defaults
# Every row: x along the digit from its MCP (or CMC) joint centre, half breadth (y), dorsal height, palmar depth.
# (dorsal height and palmar depth are measured from the joint-centre line, z up and down)
HP = dict(
    # Male 50th percentile (hand length 193, hand breadth 88), from hand_data.json (R1).  Lengths are skin-surface joint
    # to joint: MCP->PIP 39.6, PIP->DIP 22.8, DIP->tip 21.4 (17.0 bone + 4.4 pulp) so the fingertip is at x = 83.8.
    index=dict(
        seg=(39.6, 22.8, 21.4),
        # x along the finger from the MCP axis, half breadth (y), dorsal z, palmar z (z measured from the finger centreline)
        prof=[(-12.0, 10.8, 10.0, 15.0),
              (0.0, 10.8, 9.5, 17.0),            # MCP: breadth 21.5, dorsal skin 9.5 above the axis, palm skin 17 below
              (19.0, 8.0, 8.3, 9.0),             # mid proximal phalanx: breadth 16.0
              (39.6, 9.75, 8.0, 8.0),            # PIP: breadth 19.5, depth 16.0
              (51.0, 8.0, 6.8, 6.7),             # mid middle phalanx: breadth 16.0, depth 13.5
              (62.4, 8.4, 6.2, 6.3),             # DIP: breadth 16.8, depth 12.5
              (73.0, 7.6, 5.0, 6.2),             # distal pad
              (83.8, 3.0, 2.2, 3.4)]),           # tip (dome closes here)
    scale=dict(middle=1.10, ring=1.00, little=0.78),    # finger lengths relative to the index
    mcp=dict(                                     # MCP centre of each finger: (x, y, z) and abduction angle (deg)
        index=(0.0, 0.0, 0.0, 0.0), middle=(3.0, -22.7, 0.0, -5.0),
        ring=(-2.0, -43.0, -1.0, -7.0), little=(-14.0, -61.0, -2.0, -10.0)),
    palm=dict(                                    # hand body: forearm to knuckle line.  table below in body()
        x_wrist=-106.0, x_fore=-166.0, y_ulnar=-77.0, y_radial=11.0,
        wrist_hw=30.0, fore_hw=33.0),
    thumb=dict(cmc=(-70.0, 2.0, -14.0), seg=(46.0, 31.0, 25.0), dirs=((24.0, -12.0), (24.0, -12.0)),
               prof=[(-22, 12.0, 11.0, 12.0), (0, 13.0, 12.0, 11.0), (46, 11.0, 10.0, 9.0), (77, 9.8, 8.5, 8.0), (102, 3.5, 3.0, 4.0)]),
    body_tab=[   # x, half breadth, dorsal z, palmar z (from the index MCP axis), centre y
        (-250.0, 37.0, 21.5, 30.0, -31.0),
        (-206.0, 35.0, 19.5, 28.5, -31.0),
        (-166.0, 33.0, 17.0, 27.0, -31.0),
        (-131.0, 31.5, 15.5, 25.0, -31.0),
        (-106.0, 30.0, 14.5, 23.0, -31.0),            # wrist crease
        (-84.0, 36.0, 13.6, 19.5, -32.0),
        (-52.0, 40.0, 12.5, 17.5, -33.0),
        (-26.0, 43.0, 11.3, 17.0, -33.0),
        (-6.0, 44.0, 10.4, 16.8, -33.0),
        (6.0, 41.5, 8.6, 14.0, -33.0)],
)

N_RING = 40          # points per ring
EXPO = 2.6           # superellipse exponent (2 = ellipse)
BODY_E = 3.6         # hand body exponent: flatter across the back of the hand


def _se(t, e):
    c, s = np.cos(t), np.sin(t)
    return np.sign(c) * np.abs(c) ** (2.0 / e), np.sign(s) * np.abs(s) ** (2.0 / e)


def ring(c, u, v, hw, zd, zp, e=EXPO, m=N_RING):
    """superellipse ring; u = breadth axis, v = up axis; asymmetric up/down half heights zd, zp"""
    t = np.linspace(0, 2 * np.pi, m, endpoint=False)
    a, b = _se(t, e)
    hv = np.where(b >= 0, zd, zp)
    return c[None] + (hw * a)[:, None] * u[None] + (hv * b)[:, None] * v[None]


def loft(rings):
    """rings: list of (m,3) arrays with the same m.  Returns a closed trimesh (caps fanned from ring centroids)."""
    R = np.asarray(rings)
    n, m, _ = R.shape
    V = [R.reshape(-1, 3)]
    c0, c1 = R[0].mean(0), R[-1].mean(0)
    V = np.vstack([V[0], c0, c1])
    i0, i1 = n * m, n * m + 1
    F = []
    for k in range(n - 1):
        for j in range(m):
            a, b = k * m + j, k * m + (j + 1) % m
            c, d = (k + 1) * m + j, (k + 1) * m + (j + 1) % m
            F += [(a, b, d), (a, d, c)]
    for j in range(m):
        F.append((i0, (j + 1) % m, j))
        F.append((i1, (n - 1) * m + j, (n - 1) * m + (j + 1) % m))
    tm = trimesh.Trimesh(V, np.array(F), process=False)
    if tm.volume < 0:
        tm.invert()
    return tm


def to_manifold(tm):
    mesh = mf.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32))
    return M(mesh)


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


class Hand:
    def __init__(self, hp=None):
        self.hp = hp if hp is not None else HP

    # ------------------------------------------------------------------------------- digits
    def _digit_profile(self, name):
        """returns (seg lengths, interpolators of hw, zd, zp over x) for a finger"""
        hp = self.hp
        if name == "index":
            seg = np.array(hp["index"]["seg"], float)
            prof = np.array(hp["index"]["prof"], float)
            f = 1.0
        else:
            f = hp["scale"][name]
            seg = np.array(hp["index"]["seg"], float) * f
            prof = np.array(hp["index"]["prof"], float).copy()
            prof[:, 0] *= f
            prof[:, 1:] *= (0.92 if name == "little" else 1.0) * (1.0 if name != "ring" else 0.97)
        x = prof[:, 0]
        return seg, [PchipInterpolator(x, prof[:, i]) for i in (1, 2, 3)], x[0], x[-1]

    def _rings_for_digit(self, base, abd, name, flex, prof=None, seg=None, ds=2.0, up=None, side=None):
        """Smooth bending tube.  base: MCP centre; abd: abduction (deg about z); flex: (th1, th2, th3) deg."""
        if prof is None:
            seg, (fhw, fzd, fzp), xa, xb = self._digit_profile(name)
        else:
            (fhw, fzd, fzp), xa, xb = prof
        th = np.radians(flex)
        sj = np.cumsum(seg)[:2]                       # joint positions along the digit (x of PIP, DIP)
        w = 5.0                                       # blend half-width around each joint (mm)
        ab = np.radians(abd)
        e_x = np.array([np.cos(ab), np.sin(ab), 0.0])      # abduction rotates +x toward +y (radial)
        e_y = np.array([-np.sin(ab), np.cos(ab), 0.0])
        e_z = np.array([0.0, 0.0, 1.0]) if up is None else up
        s_pts = np.arange(xa, xb + 1e-6, ds)
        if s_pts[-1] < xb:
            s_pts = np.append(s_pts, xb)
        # cumulative flex angle phi(s): MCP at s=0, PIP at sj[0], DIP at sj[1]
        def phi(s):
            p = th[0] * smoothstep((s - 0.0) / (2 * w) + 0.5)
            p = p + th[1] * smoothstep((s - sj[0]) / (2 * w) + 0.5) + th[2] * smoothstep((s - sj[1]) / (2 * w) + 0.5)
            return p
        # integrate centreline in the (e_x, e_z) plane; the profile x below 0 is straight (inside the palm)
        ss = np.arange(min(xa, 0.0), xb + 1e-6, 0.25)
        ph = phi(ss)
        dx = np.cos(ph) * 0.25
        dz = -np.sin(ph) * 0.25
        px = np.cumsum(dx) - dx[0]
        pz = np.cumsum(dz) - dz[0]
        i0 = np.searchsorted(ss, 0.0)
        px, pz = px - px[i0], pz - pz[i0]
        rings = []
        for s in s_pts:
            k = int(np.clip(np.searchsorted(ss, s), 0, len(ss) - 1))
            a = ph[k]
            t_vec = np.cos(a) * e_x - np.sin(a) * e_z           # tangent
            n_vec = np.sin(a) * e_x + np.cos(a) * e_z           # "up" normal
            c = base + px[k] * e_x + pz[k] * e_z
            hw, zd, zp = float(fhw(s)), float(fzd(s)), float(fzp(s))
            # fingertip dome: shrink over the last 7 mm
            d_end = xb - s
            if d_end < 7.0:
                q = np.sqrt(max(0.0, 1.0 - (1.0 - d_end / 7.0) ** 2))
                hw, zd, zp = hw * q + 0.15, zd * q + 0.15, zp * q + 0.15
            rings.append(ring(c, e_y, n_vec, hw, zd, zp))
        return rings

    def finger(self, name, flex=(0, 0, 0)):
        x, y, z, ab = self.hp["mcp"][name]
        rings = self._rings_for_digit(np.array([x, y, z], float), ab, name, flex)
        return loft(rings)

    def thumb(self, flex=(0, 0, 0)):
        t = self.hp["thumb"]
        cmc = np.array(t["cmc"], float)
        seg = np.array(t["seg"], float)
        prof = np.array(t["prof"], float)
        fn = [PchipInterpolator(prof[:, 0], prof[:, i]) for i in (1, 2, 3)]
        # thumb axis: yaw (toward radial) and pitch (toward palm) of the metacarpal; later segments add the flex
        yaw, pitch = t["dirs"][0]
        yaw, pitch = np.radians(yaw), np.radians(pitch)
        d = np.array([np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw), np.sin(pitch)])
        d = d / np.linalg.norm(d)
        up = np.array([0.0, 0.0, 1.0])
        up = up - up.dot(d) * d
        up = up / np.linalg.norm(up)
        side = np.cross(up, d)       # points to the thumb's radial... keep right-handed: side = up x d
        base = cmc
        # build the bending tube in the plane (d, up); flex of the thumb joints bends toward -up (palm)
        th = np.radians(np.asarray(flex, float))
        sj = np.cumsum(seg)[:2]
        w = 5.0
        def phi(s):
            return th[0] * smoothstep(s / (2 * w) + 0.5) * 0 + th[1] * smoothstep((s - sj[0]) / (2 * w) + 0.5) \
                + th[2] * smoothstep((s - sj[1]) / (2 * w) + 0.5) + th[0] * smoothstep((s - 0.0) / (2 * w) + 0.5)
        xa, xb = prof[0, 0], prof[-1, 0]
        ss = np.arange(xa, xb + 1e-6, 0.25)
        ph = phi(ss)
        px = np.cumsum(np.cos(ph) * 0.25)
        pz = np.cumsum(-np.sin(ph) * 0.25)
        i0 = np.searchsorted(ss, 0.0)
        px, pz = px - px[i0], pz - pz[i0]
        rings = []
        for s in np.append(np.arange(xa, xb, 2.0), xb):
            k = int(np.clip(np.searchsorted(ss, s), 0, len(ss) - 1))
            a = ph[k]
            tv = np.cos(a) * d - np.sin(a) * up
            nv = np.sin(a) * d + np.cos(a) * up
            c = base + px[k] * d + (pz[k]) * up
            hw, zd, zp = float(fn[0](s)), float(fn[1](s)), float(fn[2](s))
            dend = xb - s
            if dend < 6.0:
                q = np.sqrt(max(0.0, 1.0 - (1.0 - dend / 6.0) ** 2))
                hw, zd, zp = hw * q + 0.15, zd * q + 0.15, zp * q + 0.15
            rings.append(ring(c, side, nv, hw, zd, zp))
        return loft(rings)

    # ------------------------------------------------------------------------------- body
    def body(self):
        tab = np.array(self.hp["body_tab"], float)
        xs_f = np.concatenate([np.arange(tab[0, 0], tab[-1, 0], 3.0), [tab[-1, 0]]])
        itp = [PchipInterpolator(tab[:, 0], tab[:, i]) for i in range(1, 5)]
        rings = []
        for x in xs_f:
            hw, zd, zp, yc = [float(f(x)) for f in itp]
            rings.append(ring(np.array([x, yc, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0]), hw, zd, zp, e=BODY_E))
        return loft(rings)

    def body_section(self, x):
        tab = np.array(self.hp["body_tab"], float)
        return [float(PchipInterpolator(tab[:, 0], tab[:, i])(x)) for i in range(1, 5)]      # hw, zd, zp, yc

    def dorsal_z(self, x, y, e=None):
        e = BODY_E if e is None else e
        """z of the dorsal skin of the hand body at (x, y); NaN outside the outline"""
        hw, zd, zp, yc = self.body_section(x)
        u = abs(y - yc) / hw
        if u >= 1.0:
            return float("nan")
        return zd * (1.0 - u ** e) ** (1.0 / e)

    # ------------------------------------------------------------------------------- assembly
    def parts(self, index=(0, 0, 0), middle=(0, 0, 0), ring=(0, 0, 0), little=(0, 0, 0), thumb=(0, 0, 0)):
        d = dict(body=self.body(), thumb=self.thumb(thumb),
                 index=self.finger("index", index), middle=self.finger("middle", middle),
                 ring=self.finger("ring", ring), little=self.finger("little", little))
        return d

    def manifold(self, **kw):
        ps = self.parts(**kw)
        out = None
        for v in ps.values():
            m = to_manifold(v)
            out = m if out is None else out + m
        return out

    def mesh(self, **kw):
        m = self.manifold(**kw)
        mm = m.to_mesh()
        return trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts), process=False)

    def joints(self, index=(0, 0, 0)):
        seg = np.array(self.hp["index"]["seg"], float)
        th = np.radians(np.cumsum(index))
        J0 = np.zeros(3)
        d = lambda a: np.array([np.cos(a), 0.0, -np.sin(a)])
        J1 = J0 + seg[0] * d(th[0])
        J2 = J1 + seg[1] * d(th[1])
        tip = J2 + seg[2] * d(th[2])
        return dict(MCP=J0, PIP=J1, DIP=J2, tip=tip)


def load_params(path):
    """merge a JSON file of overrides (same layout as HP) into a copy of HP"""
    import copy
    hp = copy.deepcopy(HP)
    with open(path) as f:
        o = json.load(f)
    for k, v in o.items():
        if isinstance(v, dict) and isinstance(hp.get(k), dict):
            hp[k].update(v)
        else:
            hp[k] = v
    return hp


def scaled_params(hand_length=193.0, hand_breadth=88.0, shrink=0.6):
    """HP scaled to a measured hand: lengths (x, segment lengths) by HL/193, widths and depths (y, z, half sizes) by
    1 + shrink*(HB/88 - 1)  (width regression slope below 1, hand_data.md).  Defaults give the male 50th percentile."""
    import copy
    fl = hand_length / 193.0
    fw = 1.0 + shrink * (hand_breadth / 88.0 - 1.0)
    hp = copy.deepcopy(HP)
    hp["index"]["seg"] = tuple(v * fl for v in hp["index"]["seg"])
    hp["index"]["prof"] = [(x * fl, hw * fw, zd * fw, zp * fw) for (x, hw, zd, zp) in hp["index"]["prof"]]
    hp["mcp"] = {k: (v[0] * fl, v[1] * fw, v[2] * fw, v[3]) for k, v in hp["mcp"].items()}
    p = hp["palm"]
    for k in ("x_wrist", "x_fore"):
        p[k] *= fl
    for k in ("y_ulnar", "y_radial", "wrist_hw", "fore_hw"):
        p[k] *= fw
    hp["body_tab"] = [(x * fl, hw * fw, zd * fw, zp * fw, yc * fw) for (x, hw, zd, zp, yc) in hp["body_tab"]]
    t = hp["thumb"]
    t["cmc"] = (t["cmc"][0] * fl, t["cmc"][1] * fw, t["cmc"][2] * fw)
    t["seg"] = tuple(v * fl for v in t["seg"])
    t["prof"] = [(x * fl, hw * fw, zd * fw, zp * fw) for (x, hw, zd, zp) in t["prof"]]
    return hp


if __name__ == "__main__":
    h = Hand()
    m = h.manifold()
    print("hand volume cm3", m.volume() / 1000.0, "genus", m.genus())
    tm = h.mesh()
    print("bounds", tm.bounds.round(1).tolist())
    for nm, part in h.parts().items():
        print(nm, "watertight", part.is_watertight, "vol cm3", round(part.volume / 1000, 1))
