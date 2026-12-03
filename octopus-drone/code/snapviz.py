"""Snap-Digit renders: assembly meshes (incl. non-printed hardware: tape, tendons, motor, servo) + still/video frames."""
import sys
import numpy as np
import snapdigit as S
from geom import Scene, frustum, merge, sphere, box, frame_z
from render import Camera, render

COL = dict(hub=(0.62, 0.64, 0.68), palm_cap=(0.20, 0.55, 0.85), skirt=(0.95, 0.60, 0.15), ring=(0.35, 0.35, 0.38),
           bell=(0.16, 0.16, 0.18), stator_base=(0.25, 0.25, 0.28), bearing=(0.75, 0.75, 0.78), rod=(0.70, 0.70, 0.72),
           prox=(0.93, 0.93, 0.90), dist=(0.93, 0.93, 0.90), pin=(0.7, 0.7, 0.72))
TAPE = (0.95, 0.82, 0.20)
TENDON = (0.85, 0.15, 0.15)


def mf_mesh(m, col, T=None):
    me = m.to_mesh()
    V = np.asarray(me.vert_properties)[:, :3].astype(float)
    F = np.asarray(me.tri_verts).astype(np.int64)
    if T is not None:
        V = V @ T[:3, :3].T + T[:3, 3]
    V = V * 1e-3
    return V, F, np.tile(np.asarray(col, float), (len(F), 1))


def strip_mesh(pts, normals, width, col, thick=0.25e-3):
    """Flat ribbon along pts (m) with given normals."""
    t = np.gradient(pts, axis=0); t /= np.linalg.norm(t, axis=1, keepdims=True)
    b = np.cross(normals, t); b /= np.linalg.norm(b, axis=1, keepdims=True)
    parts = []
    for i in range(len(pts) - 1):
        c = 0.5 * (pts[i] + pts[i + 1])
        L = np.linalg.norm(pts[i + 1] - pts[i])
        R = np.stack([t[i], b[i], normals[i]], 1)
        parts.append(box(c, R, [L * 1.05, width, thick], col))
    return merge(parts)


def tape_world(Tb, a2):
    """Tape strip of one blade, blade transform Tb (pod frame, mm) -> mesh in metres."""
    P = S.tape_points(a2, 34)
    n = np.zeros_like(P)
    for i, p in enumerate(P):
        r = p[0]
        if p[0] >= S.R_K1 + (-0.5) and a2 > 3:
            M = S.knuckle_T(a2)
            n[i] = M[:3, :3] @ S.N_K
        else:
            n[i] = np.array([0, -np.sin(S.pitch(r)), np.cos(S.pitch(r))])
    # arc normals: rotate progressively
    th = np.radians(a2); arc = S.TAPE_R * th; s0 = max(0, 0.5 * (S.LF - arc))
    ss = np.linspace(S.TAPE_BOND[0] - S.R_K0, S.TAPE_BOND[1] - S.R_K0, len(P))
    for i, s in enumerate(ss):
        if s0 < s <= s0 + arc:
            a = (s - s0) / S.TAPE_R
            n[i] = S.rotm(np.cross(S.T_K, S.N_K), a) @ S.N_K
        elif s > s0 + arc:
            n[i] = S.knuckle_T(a2)[:3, :3] @ S.N_K
    Pw = (P + n * 0.2) @ Tb[:3, :3].T + Tb[:3, 3]
    nw = n @ Tb[:3, :3].T
    w = np.where((ss > -0.5) & (ss < S.LF + 0.5), S.TAPE_WAIST, S.TAPE_W)
    out = []
    for i in range(len(Pw) - 1):
        out.append(strip_mesh(Pw[i:i + 2] * 1e-3, nw[i:i + 2], w[i] * 1e-3, TAPE))
    return merge(out)


def tendon_path(spin, k, a1, a2, u):
    """Tendon polyline (mm, pod frame): skirt lug -> hub hole -> turn pin -> post pulley -> fairlead -> distal anchor."""
    Rz = S.rotm([0, 0, 1], np.radians(spin + 120 * k))
    zs = S.slider_z(u)
    p = [np.array([S.HOLE[0], S.HOLE[1], zs + 0.6]), np.array([S.HOLE[0], S.HOLE[1], S.HUB_Z[1] + 1.4]),
         np.array([S.HOLE[0] - 1.6, S.HOLE[1], S.HUB_Z[1] + 2.0]), np.array([S.POST_R, 0, S.POST_Z + 0.9])]
    Tb = S.tf(Rz) @ S.root_T(a1)
    fl = S.fence_pt(S.R_K0 - 4.0, S.FL_H)
    an = (S.knuckle_T(a2) @ np.r_[S.fence_pt(S.ANCHOR_R, S.AN_H), 1])[:3]
    q = [(Tb @ np.r_[fl, 1])[:3], (Tb @ np.r_[an, 1])[:3]]
    return np.array([Rz @ x for x in p] + q)


def tendon_len(a1, a2, u=0.0):
    P = tendon_path(0, 0, a1, a2, u)
    return np.linalg.norm(np.diff(P, axis=0), axis=1).sum()


def scene(spin=0.0, a1=S.PRECONE, a2=S.PRECONE, u=0.0, obj=None, origin=(0, 0, 0.3), Rpod=None, blur=False,
          show_servo=True, a1s=None, a2s=None):
    """Pod scene. origin: hub centre in the world (m); Rpod: pod axis orientation (default +z up => fingers fold up)."""
    Rpod = np.eye(3) if Rpod is None else Rpod
    T = np.eye(4); T[:3, :3] = Rpod; T[:3, 3] = np.asarray(origin) * 1e3
    A1 = a1s if a1s is not None else [a1] * 3
    A2 = a2s if a2s is not None else [a2] * 3
    asm = S.assemble(spin, A1, A2, u)
    sc = Scene()
    for name, m in asm.items():
        if blur and (name.startswith("prox") or name.startswith("dist")):
            continue
        base = name.rstrip("0123456789")
        col = COL["rod"] if base == "rod" else COL.get(base, (0.8, 0.8, 0.8))
        V, F, C = mf_mesh(m, col, T)
        sc.add((V * 1.0, F, C))
    for k in range(3):
        Tb = S.tf(S.rotm([0, 0, 1], np.radians(spin + 120 * k))) @ S.root_T(A1[k])
        if not blur:
            V, F, C = tape_world(T @ Tb, A2[k])
            sc.add((V, F, C))
        P = tendon_path(spin, k, A1[k], A2[k], u) @ T[:3, :3].T + T[:3, 3]
        pts = P * 1e-3
        segs = [frustum(pts[i], pts[i + 1], 0.0003, 0.0003, TENDON, n=6) for i in range(len(pts) - 1)]
        sc.add(merge(segs))
    if blur:      # prop disc
        c = (T @ np.r_[0, 0, 1.0, 1])[:3] * 1e-3
        sc.add(frustum(c, c + Rpod[:, 2] * 0.0012, S.R_TIP * 1e-3, S.R_TIP * 1e-3, (0.80, 0.82, 0.86), n=60))
    if show_servo:
        c = (T @ np.r_[0, 0, -52.0, 1])[:3] * 1e-3
        sc.add(box(c, Rpod, [S.SERVO["L"] * 1e-3, S.SERVO["W"] * 1e-3, S.SERVO["H"] * 1e-3], (0.10, 0.12, 0.14)))
        # tip-bay stub of the arm
        c2 = (T @ np.r_[0, 0, -78.0, 1])[:3] * 1e-3
        sc.add(frustum(c2 - Rpod[:, 2] * 0.03, c2 + Rpod[:, 2] * 0.012, 0.016, 0.016, (0.55, 0.58, 0.62), n=24))
    if obj is not None:
        kind, pos, size = obj
        if kind == "ball":
            sc.add(sphere(np.asarray(pos), size, (0.20, 0.70, 0.35), n=28, m=16, col2=(0.15, 0.55, 0.28), checker=6))
        elif kind == "cyl":
            p0 = np.asarray(pos) - np.array([0, 0, size[1] / 2]); p1 = p0 + np.array([0, 0, size[1]])
            sc.add(frustum(p0, p1, size[0], size[0], (0.85, 0.35, 0.25), n=28))
    return sc


def still(path, cam_eye, cam_tgt, W=1280, H=720, fov=30, **kw):
    from PIL import Image
    sc = scene(**kw)
    img = render(sc.prims, Camera(cam_eye, cam_tgt, fov), W, H, ss=2, fog=(5, 12))
    Image.fromarray(img).save(path)
    return img


if __name__ == "__main__":
    S.build_parts()
    a1 = float(sys.argv[1]) if len(sys.argv) > 1 else S.PRECONE
    a2 = float(sys.argv[2]) if len(sys.argv) > 2 else S.PRECONE
    still(f"still_{a1:.0f}_{a2:.0f}.png", (0.16, -0.22, 0.42), (0, 0, 0.30), a1=a1, a2=a2, u=0.0, W=960, H=540)
    print("ok")
