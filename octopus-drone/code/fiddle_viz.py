"""Renders of the fiddlehead hand: CAD segments on the arm tip (tip bay, last link, stopped claw-prop), a full shovel,
stowed fiddlehead, and frames from the MuJoCo wrap runs (fiddlehead.run_case(record=True))."""
import numpy as np
import mujoco
import fiddle_cad as FC
import fiddlehead as F
import shovel_bench as B
from geom import Scene, frustum, box, merge, sphere
from render import Camera, render

SEG = (0.86, 0.42, 0.50)          # tentacle (pink PETG)
SKIN = (0.70, 0.25, 0.35)
ARM = (0.62, 0.64, 0.68)
DARK = (0.16, 0.16, 0.18)
WOOD = (0.70, 0.52, 0.30)
STEEL = (0.55, 0.57, 0.60)


def mf_prims(m, T, col):
    me = m.to_mesh()
    V = np.asarray(me.vert_properties)[:, :3].astype(float)
    V = (V @ T[:3, :3].T + T[:3, 3]) * 1e-3
    F_ = np.asarray(me.tri_verts).astype(np.int64)
    return V, F_, np.tile(np.asarray(col, float), (len(F_), 1))


def tentacle(sc, Tbase, q_deg):
    """Tbase: tentacle base frame in the world, mm (x along the straight tentacle, z backbone side)."""
    sols = FC.solids()
    Ts = FC.chain_T(q_deg)
    segs = FC.segments()
    for i, (m, T) in enumerate(zip(sols, Ts)):
        TT = Tbase @ T
        sc.add(mf_prims(m, TT, SEG if i % 2 == 0 else (0.80, 0.38, 0.46)))
    # Dyneema cable along the inner corners and shock cord along the back (polylines)
    cab, sho = [], []
    for s, T in zip(segs, Ts):
        TT = Tbase @ T
        for x in (s["e"] if s is not segs[0] else 0.0, s["l"] - s["e"]):
            cab.append((TT @ np.r_[x, 0, -(s["h"] - 1.0), 1])[:3])
        if s["h"] > 5:
            sho.append((TT @ np.r_[s["l"] * 0.5, 0, 3.0, 1])[:3])
    cab = np.array(cab) * 1e-3
    sc.add(merge([frustum(cab[i], cab[i + 1], 0.0005, 0.0005, (0.95, 0.95, 0.92), n=6) for i in range(len(cab) - 1)]))
    if len(sho) > 1:
        sho = np.array(sho) * 1e-3
        sc.add(merge([frustum(sho[i], sho[i + 1], 0.001, 0.001, DARK, n=6) for i in range(len(sho) - 1)]))


def arm_tip(sc, Tbase, claw=True):
    """Tip bay + last link above the tentacle root, claw-prop (stopped, fingers folded) facing -x."""
    o = (Tbase @ np.r_[0, 0, 0, 1])[:3] * 1e-3
    X = Tbase[:3, 0]; Z = Tbase[:3, 2]
    c = o + Z * 0.016
    sc.add(frustum(c - X * 0.030, c + X * 0.020, 0.016, 0.016, ARM, n=28))                  # tip bay (ESC, node, IMU)
    sc.add(box(c + X * 0.008 + Z * 0.004, np.stack([X, np.cross(Z, X), Z], 1), [0.030, 0.026, 0.012], DARK))   # STS3215 winch
    sc.add(frustum(c + X * 0.020, c + X * 0.130, 0.014, 0.013, ARM, n=24))                 # j7 link (schematic)
    sc.add(sphere(c + X * 0.135, 0.016, ARM, n=20, m=12))                                    # j7 knuckle
    sc.add(frustum(c + X * 0.135, c + X * 0.180, 0.014, 0.014, ARM, n=24))
    if claw:     # the Snap-Digit claw-prop (stopped, fingers folded into a fist) in front of the tip bay
        import snapviz as SV
        import snapdigit as SD
        if SD.PARTS is None:
            SD.build_parts()
        Rpod = np.stack([Z, np.cross(-X, Z), -X], 1)          # pod z (thrust/fold side) = -X
        hub = c - X * 0.058
        sv = SV.scene(spin=0, a1=85, a2=80, u=1.0, origin=hub, Rpod=Rpod, show_servo=False)
        sc.prims += sv.prims


def shovel(sc, pos, quat, kind="round32"):
    """Full shovel drawn around the simulated handle section (handle axis = object x; here world y)."""
    R = np.zeros(9); mujoco.mju_quat2Mat(R, quat); R = R.reshape(3, 3)
    ax = R[:, 0]; up = R[:, 2]
    h = B.HANDLES[kind]
    r = h.get("r", 0.016)
    a = pos - ax * 0.30; b = pos + ax * 0.45
    ts = np.linspace(0, 1, 31)
    sc.add(merge([frustum(a + (b - a) * ts[i], a + (b - a) * ts[i + 1], r, r, WOOD if i % 2 else (0.66, 0.48, 0.27), n=28)
                  for i in range(len(ts) - 1)]))
    # D-grip at the top end (a), steel blade at the far end (b)
    dg = a - ax * 0.10
    sc.add(merge([frustum(a, dg + up * 0.05, 0.010, 0.010, WOOD, n=12), frustum(a, dg - up * 0.05, 0.010, 0.010, WOOD, n=12),
                  frustum(dg + up * 0.05, dg - up * 0.05, 0.014, 0.014, (0.15, 0.15, 0.16), n=16)]))
    bc = b + ax * 0.13
    sc.add(frustum(b, b + ax * 0.04, r * 1.2, 0.028, STEEL, n=20))
    side = np.cross(ax, up)
    Rb = np.stack([ax, side, up], 1)
    sc.add(box(bc, Rb, [0.20, 0.22, 0.004], STEEL))


def frame_from_sim(st, m, D, handle, base_pos, cam, W=1280, H=720, full_shovel=True):
    jq = [m.joint(f"tj{i}").qposadr[0] for i in range(1, D["N"])]
    q = [float(np.degrees(st["q"][a])) for a in jq]
    Tb = np.eye(4); Tb[:3, 3] = np.asarray(base_pos) * 1e3
    sc = Scene()
    tentacle(sc, Tb, q)
    arm_tip(sc, Tb)
    p = np.array(st["obj"]); p[2] = max(p[2], B.HANDLES[handle].get("r", 0.016))
    if full_shovel:
        shovel(sc, p, st["objq"], handle)
    return render(sc.prims, Camera(*cam), W, H, ss=2, fog=(4, 12))
