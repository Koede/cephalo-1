"""leg_cad2 v0: shared library for the four open parts (chain length, tensioners, wrist torque joint, shoulder servo).
Imports leg_cad/s1_lib.py READ-ONLY (sys.path) and writes only inside leg_cad2/.
Frame: mm, +z up, local leg frame (u radial, t tangential = pin axes, z up), world = local rotated 45 deg about z.
Tags: [CAD] manifold3d solids, [calc] arithmetic, [repo] repo files, [web] public listings, [assumed] planning values."""
import os, sys, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad")
from s1_lib import *            # R, WALL, NSEG, SERVO, DP, GEO, GEO_CH, LY_CH, RHO, kin, claw_world, dome_world, claw_pos, cyl_t, stadium, bore, box, union, inter, vol, rotz, to_world, sphere ...
import s1_lib as _s1

ROOT2 = "/home/user/cephalo-1/cephalo0/claws/leg_cad2"
RES2, FIG2, STL2 = ROOT2 + "/results", ROOT2 + "/figures", ROOT2 + "/stl"
for _d in (RES2, FIG2, STL2): os.makedirs(_d, exist_ok=True)

def save2(name, obj):
    with open(f"{RES2}/{name}.json", "w") as f: json.dump(obj, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))

# ---------------------------------------------------------------- chain data
P_CH, ZT = 6.35, 9                                   # ANSI 25 pitch [repo/web], 9-tooth sprockets [earlier CAD]
RP = P_CH / (2 * math.sin(math.pi / ZT))             # pitch radius 9.285 mm [calc]
R_OD = 10.6                                          # sprocket tip radius used by the earlier CAD (OD 21.2) [earlier CAD]
ROLLER_D, INNER_W, PLATE_T, PLATE_H = 3.30, 3.18, 0.76, 5.84   # [web] mcmaster 0.130 in roller; motion 0.125 in inside width; zoro/motion 0.030 in plate thickness, 0.23 in plate height
def c0(N, z=ZT): return P_CH * (N - z) / 2.0         # zero-slack centre distance of equal z-tooth sprockets, N links [calc]

# ---------------------------------------------------------------- geometry sets
DP_OLD = dict(L1=90.0, L2=50.0, th1=15.0, ph2=80.0)
N1, N2 = 38, 26                                      # chosen link counts (P1)
L1_NEW, L2_NEW = 92.0, 53.9                          # chain-taut position of the slotted joints: C0 - 0.075 / - 0.075 mm (C0 = 92.075 / 53.975)
DP_NEW = dict(L1=L1_NEW, L2=L2_NEW, th1=15.0, ph2=80.0)
GEO_NEW = dict(GEO_CH)                               # shoulder pin u=128, a_c=20, z_pin -11.5 (unchanged, servo box unchanged)

def stance_block(geo, dp, label=""):
    """same arithmetic as leg_cad/s2_mechanisms.py stance_block (copied verbatim so the old numbers reproduce) + travels from a 401-step sweep"""
    kk0, kk1 = kin(0.0, geo, dp), kin(1.0, geo, dp)
    rho = float(kk1["A_s"][0] - geo["a_c"]); H = float((R + geo["z_pin"]) - kk1["A_s"][1])
    m_claw = 0.200; m_leg = 0.295; Mtot = 4.0
    z_cg = ((Mtot - 4 * m_leg) * 45.0 + 4 * (m_claw * (-(-kk1["A_s"][1]) - 51.0 - geo["z_pin"] * -1 + 0) + 0.04 * (kk1["E_s"][1] + kk1["A_s"][1]) / 2 + 0.055 * kk1["E_s"][1])) / Mtot
    hcg = H + z_cg
    ts = np.linspace(0, 1, 401); K = [kin(t, geo, dp) for t in ts]
    h1 = np.array([k["h1"] for k in K]); h2 = np.array([k["h2"] for k in K]); q = h2 - h1
    dmin = min(float(np.linalg.norm(k["A"] - k["P0"])) for k in K); dmax = max(float(np.linalg.norm(k["A"] - k["P0"])) for k in K)
    return dict(label=label, dp=dp, geo=geo, foot_radius_mm=rho, dome_base_height_mm=H, tip_angle_4kg_deg=float(math.degrees(math.atan2(rho / math.sqrt(2), hcg))), cg_height_4kg_mm=float(hcg),
                overall_width_mm=float(2 * (rho + R)), shoulder_travel_deg=float(h1[-1] - h1[0]), elbow_travel_deg=float(abs(q[-1] - q[0])), link2_abs_travel_deg=float(h2[-1] - h2[0]),
                closed_elbow_uz=[float(x) for x in kk0["E"]], closed_elbow_depth_below_dome_base_mm=float(-kk0["E"][1]), stance_elbow_uz=[float(x) for x in kk1["E_s"]], stance_attach_uz=[float(x) for x in kk1["A_s"]],
                reach_min_max_mm=[dmin, dmax], monotonic=bool(np.all(np.diff(h1) > 0) and np.all(np.diff(h2) > 0)), h1_range=[float(h1[0]), float(h1[-1])], h2_range=[float(h2[0]), float(h2[-1])])

# ---------------------------------------------------------------- parts
def ibox(x0, x1, t0, t1, z0, z1, mg=0.0): return box(x0 - mg, x1 + mg, t0 - mg, t1 + mg, z0 - mg, z1 + mg)

def servo_box2(Hc, d, t0, t1, dims, mg=0.0):
    L, W, hoff = dims
    b = box(-hoff - mg, L - hoff + mg, t0 - mg, t1 + mg, -W / 2 - mg, W / 2 + mg)
    ang = math.degrees(math.atan2(d[1], d[0]))
    return b.rotate([0, -ang, 0]).translate([Hc[0], 0, Hc[1]])

def chain_band(c0_, c1_, t0, t1, tb, mg=0.0):
    tm = 0.5 * (t0 + t1); bw = (t1 - t0)
    o = mf.Manifold.batch_hull([cyl_t(c, tm - bw / 2 - mg, tm + bw / 2 + mg, RP + tb / 2 + mg) for c in (c0_, c1_)])
    i = mf.Manifold.batch_hull([cyl_t(c, tm - bw / 2 - 1, tm + bw / 2 + 1, RP - tb / 2 - mg) for c in (c0_, c1_)])
    return o - i

def strand_frame(c0_, c1_):
    e = (np.asarray(c1_) - np.asarray(c0_)); C = float(np.linalg.norm(e)); e = e / C; n = np.array([-e[1], e[0]]); return e, n, C

def bulge(c0_, c1_, t0, t1, delta, rad, sides=(1, -1), mg=0.0):
    """chain strands pushed outward by delta at mid span (tight triangle hull of three plate-height discs)"""
    e, n, C = strand_frame(c0_, c1_); M = 0.5 * (np.asarray(c0_) + np.asarray(c1_)); out = []
    for s in sides:
        pts = [np.asarray(c0_) + s * RP * n, M + s * (RP + delta) * n, np.asarray(c1_) + s * RP * n]
        out.append(mf.Manifold.batch_hull([cyl_t(p, t0 - mg, t1 + mg, rad + mg) for p in pts]))
    return union(out)

def shoe(c0_, c1_, t0, t1, delta, mg=0.0, pad_t=2.0, edge=None):
    """double-acting inner slipper: guide block + two plungers with PETG pads pressing the inner plate edges of both strands outward by delta each;
    built in the strand frame (x along the span, z = strand normal) then moved to the leg frame"""
    e, n, C = strand_frame(c0_, c1_); M = 0.5 * (np.asarray(c0_) + np.asarray(c1_)); ang = math.degrees(math.atan2(e[1], e[0]))
    edge = (RP - PLATE_H / 2) if edge is None else edge
    parts = [ibox(-4, 4, t0, t1, -3.5, 3.5, mg)]
    tm = 0.5 * (t0 + t1)
    for s in (1, -1):
        y_out = edge + delta; y_in = y_out - pad_t
        zlo, zhi = (min(s * 3.0, s * y_in), max(s * 3.0, s * y_in))
        parts.append(ibox(-1.5, 1.5, tm - 1.5, tm + 1.5, zlo, zhi, mg))                    # plunger
        zlo, zhi = (min(s * y_in, s * y_out), max(s * y_in, s * y_out))
        parts.append(ibox(-3.0, 3.0, t0, t1, zlo, zhi, mg))                                # pad
    m = union(parts)
    return m.rotate([0, -ang, 0]).translate([M[0], 0, M[1]])

def build_parts(k, dp, geo, ly=LY_CH, tb=ROLLER_D, tens=None, mg=0.0, s1dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"]), s2dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"]), lock=None):
    """chosen leg (two-stage chain, new lengths), dict name -> (solid in LOCAL leg frame, group).  tb = radial thickness of the chain band (ROLLER_D old model, PLATE_H plate envelope).
    tens = None or dict(d1=delta1, d2=delta2) -> adds the shoes (and the bulged strands)."""
    P0, E, A = k["P0"], k["E"], k["A"]
    d1 = (E - P0) / np.linalg.norm(E - P0)
    s1_t, s2_t = ly["stage1"], ly["stage2"]
    p = {}
    p["S1_servo"] = (servo_box2(P0, (-1.0, 0.0), *ly["body"], s1dims, mg), "dome")
    p["S1_horn"] = (cyl_t(P0, ly["horn"][0] - mg, ly["horn"][1] + mg, SERVO["horn_d"] / 2 + mg), "leg")
    p["link1"] = (stadium(P0, E, 14.0 + 2 * mg, ly["link1"][0] - mg, ly["link1"][1] + mg), "leg")
    p["S2_servo"] = (servo_box2(E, -d1, *ly["body"], s2dims, mg), "leg")
    p["S2_horn"] = (cyl_t(E, ly["horn"][0] - mg, ly["horn"][1] + mg, SERVO["horn_d"] / 2 + mg), "leg")
    l2 = stadium(E, A, 12.0 + 2 * mg, ly["link2"][0] - mg, ly["link2"][1] + mg)
    p["link2"] = (bore(bore(l2, A), E) if mg == 0 else l2, "leg")
    p["belt1"] = (chain_band(P0, E, *s1_t, tb, mg), "leg"); p["belt2"] = (chain_band(E, A, *s2_t, tb, mg), "leg")
    p["pulley_E1"] = (cyl_t(E, s1_t[0] - mg, s1_t[1] + mg, R_OD + mg) if mg else bore(cyl_t(E, *s1_t, R_OD), E), "leg")
    p["pulley_E2"] = (cyl_t(E, s2_t[0] - mg, s2_t[1] + mg, R_OD + mg) if mg else bore(cyl_t(E, *s2_t, R_OD), E), "leg")
    p["pulley_W"] = (cyl_t(A, s2_t[0] - mg, s2_t[1] + mg, R_OD + mg), "claw")
    p["pulley_S"] = (cyl_t(P0, s1_t[0] - mg, s1_t[1] + mg, R_OD + mg), "dome"); p["lug_S"] = (cyl_t(P0, s1_t[1] - mg, s1_t[1] + 4 + mg, 5.0 + mg), "dome")
    p["wrist_pin"] = (cyl_t(A, ly["link2"][0] - 4 - mg, ly["lug"][1] + mg, 2.0 + mg), "claw")
    p["elbow_stud"] = (cyl_t(E, ly["horn"][1] - mg, s1_t[1] + 4 + mg, 2.0 + mg), "leg")
    if tens:
        t1_ = (s1_t[0], s1_t[1]); t2_ = (s2_t[0], s2_t[1])
        post = cyl_t(0.5 * (P0 + E), ly["link1"][1] - mg, s1_t[0] + mg, 2.5 + mg)
        p["tens1"] = (union([shoe(P0, E, *t1_, tens["d1"], mg), post]), "leg")
        p["tens2"] = (shoe(E, A, *t2_, tens["d2"], mg), "leg")
        p["bulge1"] = (bulge(P0, E, *t1_, tens["d1"], tb / 2 if tb < 4 else PLATE_H / 2, mg=mg), "leg")
        p["bulge2"] = (bulge(E, A, *t2_, tens["d2"], tb / 2 if tb < 4 else PLATE_H / 2, mg=mg), "leg")
    if lock is not None:                                   # lock tab on link 1: radius 22 mm, angle `lock` to the link-1 heading, 5 mm in t (link-1 layer), hole drawn in v8
        h = math.radians(k["h1"] + lock); c = P0 + 22.0 * np.array([math.cos(h), math.sin(h)])
        p["lock_tab"] = (union([stadium(P0, c, 8.0 + 2 * mg, ly["link1"][0] - mg, ly["link1"][1] + mg), cyl_t(c, ly["link1"][0] - mg, ly["link1"][1] + mg, 5.0 + mg)]), "leg")
    return p

# ---------------------------------------------------------------- closed ball and pose machinery
class Env:
    """one configuration: new/old lengths, geometry, chain band, tensioner, margin. Holds claw shell, dome and S1 pockets."""
    def __init__(self, dp, geo, tb=ROLLER_D, tens=None, mg=0.0, s1dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"]), s2dims=None, ly=LY_CH, label="", lock=None):
        self.dp, self.geo, self.tb, self.tens, self.mg, self.ly, self.label, self.lock = dp, geo, tb, tens, mg, ly, label, lock
        self.s1dims = s1dims; self.s2dims = s2dims or (SERVO["L"], SERVO["W"], SERVO["horn_off"])
        self.claw0 = claw_world("bc", geo); self.k0 = kin(0.0, geo, dp)
        d = dome_world()
        for leg in range(4): d = d - to_world(servo_box2(self.k0["P0"], (-1.0, 0.0), *ly["body"], s1dims, 1.0), leg)
        self.dome = d; self.ball = sphere(R, NSEG)
    def sol(self, t, tens="env"):
        k = kin(t, self.geo, self.dp); return k, build_parts(k, self.dp, self.geo, self.ly, self.tb, self.tens if tens == "env" else tens, self.mg, self.s1dims, self.s2dims, self.lock)
def wunion(sol, groups, leg=0): return union([to_world(m, leg) for n, (m, g) in sol.items() if g in groups])

def collide(env, t, relief=None, tens="env"):
    """raw (relief=None) or after-relief collision volumes, mm3, at pose t.  relief = (RD, RO, RN) solids or None"""
    k, sol = env.sol(t, tens); T = (k["du"], k["dz"])
    dm = env.dome if relief is None else env.dome - relief[0]
    c0_ = env.claw0 if relief is None else env.claw0 - relief[1]
    cN = env.claw0 if relief is None else env.claw0 - (relief[1] + relief[2])
    mov = wunion(sol, ("leg", "claw")); allp = wunion(sol, ("leg", "claw", "dome"))
    out = dict(t=t, h1=k["h1"], h2=k["h2"], claw_out_mm=k["du"], claw_down_mm=-k["dz"])
    out["vs_dome"] = inter(mov, dm); out["vs_own_claw"] = inter(allp, claw_pos(c0_, *T, 0))
    out["vs_other_claws"] = sum(inter(allp, claw_pos(cN, *T, kk)) for kk in (1, 2, 3))
    out["vs_other_legs"] = sum(inter(allp, wunion(sol, ("leg", "claw", "dome"), leg)) for leg in (1, 2, 3))
    if t == 0.0: out["outside_R150"] = vol(allp - env.ball)
    # per-part own-claw / dome breakdown (raw only)
    if relief is None:
        pp = {}
        for n, (m, g) in sol.items():
            w = to_world(m, 0); a = inter(w, claw_pos(env.claw0, *T, 0)); b = 0.0 if g == "dome" else inter(w, env.dome)
            if a > 0.05 or b > 0.05: pp[n] = dict(own_claw=a, dome=b)
        out["by_part"] = pp
    return out

def build_relief(env, n=41):
    rd, ro, rn = [], [], []
    for t in np.linspace(0, 1, n):
        k, sol = env.sol(t); T = (k["du"], k["dz"])
        mov = wunion(sol, ("leg", "claw")); allp = wunion(sol, ("leg", "claw", "dome"))
        d = mov ^ env.dome
        if not d.is_empty(): rd.append(d)
        for kk in range(4):
            x = allp ^ claw_pos(env.claw0, *T, kk)
            if x.is_empty(): continue
            back = rotz(x.translate([-T[0] * math.cos(math.radians(45 + 90 * kk)), -T[0] * math.sin(math.radians(45 + 90 * kk)), -T[1]]), -90.0 * kk)
            (ro if kk == 0 else rn).append(back)
    return union(rd), union(ro), union(rn)

def box_dims(m):
    if m is None or m.is_empty(): return None
    bb = rotz(m, -45.0).bounding_box(); return dict(size_mm=[float(bb[3] - bb[0]), float(bb[4] - bb[1]), float(bb[5] - bb[2])], u=[float(bb[0]), float(bb[3])], t=[float(bb[1]), float(bb[4])], z=[float(bb[2]), float(bb[5])])

NAMED = [(0.0, "closed"), (0.08, "claw released"), (0.22, "swinging down"), (0.45, "elbow opening"), (0.65, "dropped, near floor"), (0.85, "almost standing"), (1.0, "standing")]
HELD = (0.015, 0.035, 0.12, 0.17, 0.28, 0.33, 0.55, 0.60, 0.75, 0.92, 0.97, 0.995)      # 12 poses not in the 41-pose relief set, none equal to a named pose

if __name__ == "__main__":
    import time; t0 = time.time()
    a = stance_block(GEO_CH, DP_OLD, "old"); b = stance_block(GEO_NEW, DP_NEW, "new")
    for x in (a, b): print(x["label"], {q: round(x[q], 2) for q in ("foot_radius_mm", "dome_base_height_mm", "tip_angle_4kg_deg", "shoulder_travel_deg", "elbow_travel_deg")})
    env = Env(DP_NEW, GEO_NEW, tb=PLATE_H, tens=dict(d1=2.6, d2=2.0), label="x")
    r = collide(env, 0.0); print({q: round(v, 1) if isinstance(v, float) else v for q, v in r.items() if q != "by_part"}, round(time.time() - t0, 1), "s")
