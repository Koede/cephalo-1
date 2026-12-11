"""Skeptic check2 k2: independent manifold3d rebuild of the chosen leg (chain variant, GEO_CH) from the dimension list in the task/build; own code (hull-based servo box and stadiums, own IK, own sphere facet counts).
Checks: closed-ball collision volumes (own claw, neighbour claws, dome, outside R150), max radius of leg parts, S1 pocket volume cut from the dome plate, 0.5 mm-clearance collision, standing + 2 mid poses (raw, no relief)."""
import os, sys, math, json, time
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import numpy as np, manifold3d as mf
T0 = time.time()
R, WALL = 150.0, 2.0
L1, L2, TH1, PH2 = 90.0, 50.0, 15.0, 80.0
P0 = np.array([128.0, 0.0]); A_C, Z_PIN = 20.0, -11.5
SV = dict(L=45.2, W=24.7, H=35.0, off=11.0)           # [repo] 45.2 x 24.7 x 35; horn axis 11 from one end [assumed by build]
LYc = dict(body=(-42.5, -7.5), link1=(-7.0, -2.0), horn=(-2.0, 1.0), link2=(1.0, 4.0), st2=(4.0, 7.2), st1=(7.2, 10.4), lug=(10.4, 14.4))
def unit(d): return np.array([math.cos(math.radians(d)), math.sin(math.radians(d))])
def cyl(c, t0, t1, r, seg=48):
    # axis along t (world y of local frame): build along z then map z->y
    m = mf.Manifold.cylinder(t1 - t0, r, r, seg)                    # z in [0, h]
    pts = np.array(m.to_mesh().vert_properties)[:, :3]
    # map (x,y,z) -> (u=x+cu, t=z+t0, z=-y+cz)  proper rotation about u axis by -90deg
    return m.rotate([-90, 0, 0]).translate([c[0], t0, c[1]])
def hull_pts(pts): return mf.Manifold.hull_points(np.array(pts, float)) if hasattr(mf.Manifold, "hull_points") else mf.Manifold.batch_hull([mf.Manifold.cube([.01]*3).translate(p) for p in pts])
def stadium(p, q, w, t0, t1):
    return mf.Manifold.batch_hull([cyl(p, t0, t1, w / 2), cyl(q, t0, t1, w / 2)])
def servo(H, d, t0, t1, mg=0.0):
    d = np.asarray(d, float); d /= np.linalg.norm(d); n = np.array([-d[1], d[0]])
    pts = []
    for a in (-SV["off"] - mg, SV["L"] - SV["off"] + mg):
        for b in (-SV["W"] / 2 - mg, SV["W"] / 2 + mg):
            for t in (t0 - mg, t1 + mg):
                uz = np.asarray(H) + a * d + b * n; pts.append([uz[0], t, uz[1]])
    return mf.Manifold.batch_hull([mf.Manifold.cube([.001]*3).translate(p) for p in pts])
def box(x0, x1, y0, y1, z0, z1): return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])
def vol(m): return 0.0 if (m is None or m.is_empty()) else float(m.volume())
def rotz(m, a): return m.rotate([0, 0, a])
def ik(P0, A):
    d = A - P0; D = np.linalg.norm(d); a = (L1**2 - L2**2 + D**2) / (2 * D); h = math.sqrt(L1**2 - a**2); ex = d / D
    return P0 + a * ex + h * np.array([-ex[1], ex[0]])
def pose(t):
    A0 = np.array([A_C, Z_PIN]); E_s = P0 + L1 * unit(-TH1); A_s = E_s + L2 * unit(-PH2)
    c0, cs = A0 - P0, A_s - P0; h0 = math.degrees(math.atan2(c0[1], c0[0])) % 360; hs = math.degrees(math.atan2(cs[1], cs[0])) % 360
    r0, rs = np.linalg.norm(c0), np.linalg.norm(cs)
    A = P0 + (r0 + t * (rs - r0)) * unit(h0 + t * (hs - h0)); E = ik(P0, A)
    return E, A, A - A0
def build(nseg):
    sph = lambda r: mf.Manifold.sphere(r, nseg)
    outer = sph(R) ^ box(0, R, 0, R, -R, 0)
    inner = sph(R - WALL) ^ box(WALL, R, WALL, R, -R, 0.5)
    claw = outer - inner + (outer ^ box(-1, R, -1, R, -R, -R + 8))
    claw = claw - (mf.Manifold.cylinder(4, 14, 14, 48).translate([0, 0, -R - .5]) ^ box(0, 20, 0, 20, -R - 1, -R + 6))
    claw = claw + (rotz(box(A_C - 9, A_C + 9, -16, 16, Z_PIN - 9, Z_PIN + 5), 45) ^ outer)
    claw = claw - rotz(box(A_C - 9.01, A_C + 9.01, 0.9, 7.3, Z_PIN - 20, Z_PIN + 20), 45)
    claw = claw - rotz(cyl((A_C, Z_PIN), -30, 30, 2.1), 45)
    dome = (sph(R) - sph(R - WALL)) ^ box(-R, R, -R, R, 0, R)
    dome = dome + (sph(R - 1) ^ box(-R, R, -R, R, 0, 2))
    return claw, dome
def parts(E, A, mg=0.0):
    d1 = (E - P0) / L1; rr = 10.6
    p = {}
    p["S1_servo"] = (servo(P0, (-1, 0), *LYc["body"], mg), "dome")
    p["S1_horn"] = (cyl(P0, *LYc["horn"], 10 + mg), "leg")
    p["link1"] = (stadium(P0, E, 14 + 2 * mg, LYc["link1"][0] - mg, LYc["link1"][1] + mg), "leg")
    p["S2_servo"] = (servo(E, -d1, *LYc["body"], mg), "leg")
    p["S2_horn"] = (cyl(E, *LYc["horn"], 10 + mg), "leg")
    p["link2"] = (stadium(E, A, 12 + 2 * mg, LYc["link2"][0] - mg, LYc["link2"][1] + mg), "leg")
    pd = 6.35 / math.sin(math.pi / 9); rp = pd / 2
    def band(c0, c1, lay):
        tm = (lay[0] + lay[1]) / 2; w = 3.2 + 2 * mg
        o = mf.Manifold.batch_hull([cyl(c, tm - w / 2, tm + w / 2, rp + 1.65 + mg) for c in (c0, c1)])
        i = mf.Manifold.batch_hull([cyl(c, tm - w / 2 - 1, tm + w / 2 + 1, rp - 1.65) for c in (c0, c1)])
        return o - i
    p["chain1"] = (band(P0, E, LYc["st1"]), "leg"); p["chain2"] = (band(E, A, LYc["st2"]), "leg")
    p["E1"] = (cyl(E, *LYc["st1"], rr + mg), "leg"); p["E2"] = (cyl(E, *LYc["st2"], rr + mg), "leg")
    p["S_sprocket"] = (cyl(P0, *LYc["st1"], rr + mg), "dome"); p["lug_S"] = (cyl(P0, LYc["st1"][1], LYc["st1"][1] + 4, 5 + mg), "dome")
    p["W"] = (cyl(A, *LYc["st2"], rr + mg), "claw"); p["wrist_pin"] = (cyl(A, LYc["link2"][0] - 4, LYc["lug"][1], 2 + mg), "claw")
    p["elbow_stud"] = (cyl(E, LYc["horn"][1], LYc["st1"][1] + 4, 2 + mg), "leg")
    return p
def wmaxr(m):
    v = np.array(m.to_mesh().vert_properties)[:, :3]; return float(np.max(np.linalg.norm(v, axis=1)))
W45 = lambda m, k=0: rotz(m, 45 + 90 * k)
res = {}
for nseg in (96, 192):
    claw0, dome0 = build(nseg)
    sph = mf.Manifold.sphere(R, nseg)
    E, A, T = pose(0.0)
    pocket = servo(P0, (-1, 0), *LYc["body"], 1.0)
    dome = dome0
    for k in range(4): dome = dome - W45(pocket, k)
    res[f"dome_S1_pocket_volume_removed_x4_mm3_n{nseg}"] = vol(dome0) - vol(dome)
    pr = parts(E, A); rows = {}
    claws = [rotz(claw0, 90 * k) for k in range(4)]
    for n, (m, g) in pr.items():
        w = W45(m, 0)
        rows[n] = dict(vol=vol(m), own=vol(w ^ claws[0]), neigh=sum(vol(w ^ claws[k]) for k in (1, 2, 3)), dome=0.0 if g == "dome" else vol(w ^ dome), outside=vol(w - sph), maxr=wmaxr(w))
    res[f"closed_n{nseg}"] = rows
    res[f"closed_n{nseg}_totals"] = {k: sum(r[k] for r in rows.values()) for k in ("own", "neigh", "dome", "outside")}
    res[f"closed_n{nseg}_max_radius_any_part"] = max(r["maxr"] for r in rows.values())
    print(f"[{time.time()-T0:.0f}s] n={nseg} closed totals", res[f"closed_n{nseg}_totals"], "maxr", res[f"closed_n{nseg}_max_radius_any_part"], flush=True)
    if nseg == 96:
        # other legs
        oth = None
        allp = {k: None for k in range(4)}
        for k in (1, 2, 3):
            allp[k] = mf.Manifold.batch_boolean([W45(m, k) for n, (m, g) in pr.items()], mf.OpType.Add)
        mine = mf.Manifold.batch_boolean([W45(m, 0) for n, (m, g) in pr.items()], mf.OpType.Add)
        res["closed_other_legs_mm3"] = sum(vol(mine ^ allp[k]) for k in (1, 2, 3))
        # 0.5 mm clearance variant (every moving/leg part grown by 0.5 mm)
        prm = parts(E, A, 0.5); rowm = {}
        for n, (m, g) in prm.items():
            w = W45(m, 0); rowm[n] = dict(own=vol(w ^ claws[0]), neigh=sum(vol(w ^ claws[k]) for k in (1, 2, 3)), dome=0.0 if g == "dome" else vol(w ^ dome), outside=vol(w - sph))
        res["closed_with_0p5mm_clearance_totals"] = {k: sum(r[k] for r in rowm.values()) for k in ("own", "neigh", "dome", "outside")}
        res["closed_with_0p5mm_clearance_outside_by_part"] = {n: r["outside"] for n, r in rowm.items() if r["outside"] > 0.01}
        print(f"[{time.time()-T0:.0f}s] clearance 0.5", res["closed_with_0p5mm_clearance_totals"], res["closed_with_0p5mm_clearance_outside_by_part"], flush=True)
        # poses raw (no relief)
        for t in (0.3, 0.6, 1.0):
            E, A, T = pose(t); pr = parts(E, A)
            def place(m, g, k):
                if g == "claw": m = m  # claw-group parts ride with the claw: already at absolute positions (pose gives A absolute)
                return W45(m, k)
            claw_t = [rotz(claw0.translate([T[0] * math.cos(math.radians(45)), T[0] * math.sin(math.radians(45)), T[1]]), 90 * k) for k in range(4)]
            mine = mf.Manifold.batch_boolean([W45(m, 0) for n, (m, g) in pr.items()], mf.OpType.Add)
            mov = mf.Manifold.batch_boolean([W45(m, 0) for n, (m, g) in pr.items() if g != "dome"], mf.OpType.Add)
            oth = [mf.Manifold.batch_boolean([W45(m, k) for n, (m, g) in pr.items()], mf.OpType.Add) for k in (1, 2, 3)]
            res[f"pose_t{t}_raw"] = dict(own=vol(mine ^ claw_t[0]), neigh=sum(vol(mine ^ claw_t[k]) for k in (1, 2, 3)), dome=vol(mov ^ dome), other_legs=sum(vol(mine ^ o) for o in oth), E=E.tolist(), A=A.tolist(), out_down=T.tolist())
            print(f"[{time.time()-T0:.0f}s] t={t}", res[f"pose_t{t}_raw"], flush=True)
json.dump(res, open("/home/user/cephalo-1/cephalo0/claws/check2/k2_results.json", "w"), indent=1)
print("done", round(time.time() - T0), "s")
