"""check3 k2: independent CAD rebuild of the leg_cad2 final configuration (own kinematics, own part solids; claw/dome shells imported read-only from leg_cad/s1_lib, which pre-dates this build).
Raw collision volumes (no relief), closed + 7 named + 9 held-out poses, plus the variants the builder did not run (real chain width over plates, belt2 vs post, stage-1 vs stage-2 chain overlap).  usage: python3 k2_cad.py <variant>"""
import sys, os, math, json, time
sys.dont_write_bytecode = True; os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad")
import numpy as np, manifold3d as mf
import s1_lib as S
from s1_lib import claw_world, dome_world, claw_pos, sphere, R, NSEG, box, vol, union, rotz, to_world

p_, zt = 6.35, 9; RP = p_ / (2 * math.sin(math.pi / zt)); R_OD = 10.6; PLATE_H = 5.84; ROLLER = 3.3
LY = dict(body=(-42.5, -7.5), link1=(-7.0, -2.0), horn=(-2.0, 1.0), link2=(1.0, 4.0), stage2=(4.0, 7.2), stage1=(7.2, 10.4), lug=(10.4, 14.4))
SV = dict(L=45.2, W=24.7, ho=11.0)
GEO = dict(P0=(128.0, 0.0), a_c=20.0, z_pin=-11.5); DP = dict(L1=92.0, L2=53.9, th1=15.0, ph2=80.0)

def cyl(c, t0, t1, r, seg=36): return mf.Manifold.cylinder(t1 - t0, r, r, seg).rotate([-90, 0, 0]).translate([c[0], t0, c[1]])
def stad(a, b, w, t0, t1): return mf.Manifold.batch_hull([cyl(a, t0, t1, w / 2), cyl(b, t0, t1, w / 2)])
def sbox(H, d, mg=0.0):
    t0, t1 = LY["body"]; b = box(-SV["ho"] - mg, SV["L"] - SV["ho"] + mg, t0 - mg, t1 + mg, -SV["W"] / 2 - mg, SV["W"] / 2 + mg)
    ang = math.degrees(math.atan2(d[1], d[0])); return b.rotate([0, -ang, 0]).translate([H[0], 0, H[1]])

def kin(t):
    P0 = np.array(GEO["P0"]); A0 = np.array([GEO["a_c"], GEO["z_pin"]]); L1, L2 = DP["L1"], DP["L2"]
    E_s = P0 + L1 * np.array([math.cos(math.radians(15)), -math.sin(math.radians(15))]); A_s = E_s + L2 * np.array([math.cos(math.radians(80)), -math.sin(math.radians(80))])
    c0, cs = A0 - P0, A_s - P0
    h0, hs = math.degrees(math.atan2(c0[1], c0[0])) % 360, math.degrees(math.atan2(cs[1], cs[0])) % 360
    r0, rs = np.linalg.norm(c0), np.linalg.norm(cs); h = h0 + t * (hs - h0); r = r0 + t * (rs - r0)
    A = P0 + r * np.array([math.cos(math.radians(h)), math.sin(math.radians(h))])
    d = A - P0; D = np.linalg.norm(d); a = (L1 ** 2 - L2 ** 2 + D ** 2) / (2 * D); hh = math.sqrt(L1 ** 2 - a ** 2); ex = d / D; n = np.array([-ex[1], ex[0]]); E = P0 + a * ex + hh * n
    return dict(P0=P0, E=E, A=A, du=float(A[0] - A0[0]), dz=float(A[1] - A0[1]))

def band(c0, c1, t0, t1, tb, wmul=None):
    """chain envelope: racetrack ring of radial thickness tb around the pitch line; wmul = full width override (centred on the layer)"""
    tm = 0.5 * (t0 + t1); w = (t1 - t0) if wmul is None else wmul
    o = mf.Manifold.batch_hull([cyl(c, tm - w / 2, tm + w / 2, RP + tb / 2) for c in (c0, c1)])
    i = mf.Manifold.batch_hull([cyl(c, tm - w / 2 - 1, tm + w / 2 + 1, RP - tb / 2) for c in (c0, c1)])
    return o - i

def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
S_NEW = 0.45
D1, D2 = defl(92.0, S_NEW / 2), defl(53.9, S_NEW / 2)         # own re-derivation of the 3.22 / 2.47 mm pad strokes (per strand, slack/2 each)

def shoe(c0, c1, t0, t1, delta):
    e = np.asarray(c1) - np.asarray(c0); C = np.linalg.norm(e); e = e / C; M = 0.5 * (np.asarray(c0) + np.asarray(c1)); ang = math.degrees(math.atan2(e[1], e[0]))
    edge = RP - PLATE_H / 2; tm = 0.5 * (t0 + t1); parts = [box(-4, 4, t0, t1, -3.5, 3.5)]
    for s in (1, -1):
        yo = edge + delta; yi = yo - 2.0
        parts.append(box(-1.5, 1.5, tm - 1.5, tm + 1.5, min(s * 3.0, s * yi), max(s * 3.0, s * yi)))
        parts.append(box(-3.0, 3.0, t0, t1, min(s * yi, s * yo), max(s * yi, s * yo)))
    return union(parts).rotate([0, -ang, 0]).translate([M[0], 0, M[1]])

def bulge(c0, c1, t0, t1, delta, rad):
    e = np.asarray(c1) - np.asarray(c0); C = np.linalg.norm(e); e = e / C; n = np.array([-e[1], e[0]]); M = 0.5 * (np.asarray(c0) + np.asarray(c1)); out = []
    for s in (1, -1):
        pts = [np.asarray(c0) + s * RP * n, M + s * (RP + delta) * n, np.asarray(c1) + s * RP * n]
        out.append(mf.Manifold.batch_hull([cyl(q, t0, t1, rad) for q in pts]))
    return union(out)

def parts(k, tens=True, cw=None, post=True):
    """cw = real chain width over outer plates (mm) or None (use the 3.2 mm layer).  Returns name -> (solid, group)"""
    P0, E, A = k["P0"], k["E"], k["A"]; d1 = (E - P0) / np.linalg.norm(E - P0); s1, s2 = LY["stage1"], LY["stage2"]; P = {}
    P["S1_servo"] = (sbox(P0, (-1.0, 0.0)), "dome"); P["S1_horn"] = (cyl(P0, *LY["horn"], 10.0), "leg"); P["link1"] = (stad(P0, E, 14.0, *LY["link1"]), "leg")
    P["S2_servo"] = (sbox(E, -d1), "leg"); P["S2_horn"] = (cyl(E, *LY["horn"], 10.0), "leg")
    P["link2"] = (stad(E, A, 12.0, *LY["link2"]) - cyl(A, -60, 60, 2.1) - cyl(E, -60, 60, 2.1), "leg")
    P["belt1"] = (band(P0, E, *s1, PLATE_H, cw), "leg"); P["belt2"] = (band(E, A, *s2, PLATE_H, cw), "leg")
    P["E1"] = (cyl(E, *s1, R_OD) - cyl(E, -60, 60, 2.1), "leg"); P["E2"] = (cyl(E, *s2, R_OD) - cyl(E, -60, 60, 2.1), "leg"); P["W"] = (cyl(A, *s2, R_OD), "claw")
    P["S"] = (cyl(P0, *s1, R_OD), "dome"); P["lugS"] = (cyl(P0, s1[1], s1[1] + 4, 5.0), "dome")
    P["wrist_pin"] = (cyl(A, LY["link2"][0] - 4, LY["lug"][1], 2.0), "claw"); P["stud"] = (cyl(E, LY["horn"][1], s1[1] + 4, 2.0), "leg")
    if tens:
        mid = 0.5 * (P0 + E)
        P["tens1"] = (union([shoe(P0, E, *s1, D1)] + ([cyl(mid, LY["link1"][1], s1[0], 2.5)] if post else [])), "leg"); P["tens2"] = (shoe(E, A, *s2, D2), "leg")
        P["bulge1"] = (bulge(P0, E, *s1, D1, PLATE_H / 2), "leg"); P["bulge2"] = (bulge(E, A, *s2, D2, PLATE_H / 2), "leg")
    return P

class Env:
    def __init__(self):
        self.claw0 = claw_world("bc", GEO); k0 = kin(0.0); d = dome_world()
        for leg in range(4): d = d - to_world(sbox(k0["P0"], (-1.0, 0.0), 1.0), leg)
        self.dome = d; self.ball = sphere(R, NSEG)
def wu(P, groups, leg=0): return union([to_world(m, leg) for n, (m, g) in P.items() if g in groups])
def collide(env, t, **kw):
    k = kin(t); P = parts(k, **kw); T = (k["du"], k["dz"]); mov = wu(P, ("leg", "claw")); allp = wu(P, ("leg", "claw", "dome"))
    out = dict(t=t, vs_dome=vol(mov ^ env.dome), vs_own_claw=vol(allp ^ claw_pos(env.claw0, *T, 0)), vs_other_claws=sum(vol(allp ^ claw_pos(env.claw0, *T, kk)) for kk in (1, 2, 3)),
               vs_other_legs=sum(vol(allp ^ wu(P, ("leg", "claw", "dome"), leg)) for leg in (1, 2, 3)))
    if t == 0.0: out["outside_R150"] = vol(allp - env.ball)
    return out, P

if __name__ == "__main__":
    var = sys.argv[1] if len(sys.argv) > 1 else "final"; t0 = time.time(); env = Env(); res = dict(variant=var)
    NAMED = [0.0, 0.08, 0.22, 0.45, 0.65, 0.85, 1.0]; HELD9 = [0.01, 0.05, 0.15, 0.30, 0.52, 0.72, 0.90, 0.96, 0.99]      # my own 9 held-out poses (not the builder's 12)
    kw = dict(final=dict(), no_tens=dict(tens=False), real_chain_6p2=dict(cw=6.2), real_chain_7p4=dict(cw=7.4), real_chain_4p7=dict(cw=4.7))[var]
    res["named"] = []; res["held"] = []; res["deflections_mm"] = (D1, D2)
    for t in NAMED: r, P = collide(env, t, **kw); res["named"].append({q: round(v, 1) for q, v in r.items()}); print(var, "named", res["named"][-1], f"{time.time()-t0:.0f}s", flush=True)
    for t in HELD9: r, P = collide(env, t, **kw); res["held"].append({q: round(v, 1) for q, v in r.items()})
    print(var, "held max", {q: max(h[q] for h in res["held"]) for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")}, flush=True)
    # internal leg-part overlaps at three poses (own build): chain1 vs chain2, chains vs link2, belt2 vs post, W vs claw wall
    if var in ("final", "real_chain_6p2", "real_chain_7p4", "real_chain_4p7"):
        inter = {}
        for t in (0.0, 0.5, 1.0):
            k = kin(t); P = parts(k, **kw); W = {n: m for n, (m, g) in P.items()}; row = {}
            for a, b in (("belt1", "belt2"), ("belt1", "E2"), ("belt2", "E1"), ("belt2", "link2"), ("belt1", "link2"), ("belt2", "tens1"), ("belt1", "tens2"), ("E1", "E2"), ("belt2", "stud"), ("belt1", "S2_horn"), ("belt2", "S2_horn"), ("W", "link2"), ("belt2", "link1")):
                v = vol(W[a] ^ W[b]); row[f"{a} x {b}"] = round(v, 1)
            Ac = claw_pos(env.claw0, k["du"], k["dz"], 0); Wl = to_world(parts(k, **kw)["W"][0], 0); b2 = to_world(W["belt2"], 0)
            row["belt2 x own_claw(world)"] = round(vol(b2 ^ claw_pos(env.claw0, k["du"], k["dz"], 0)), 1); row["W x own_claw"] = round(vol(Wl ^ claw_pos(env.claw0, k["du"], k["dz"], 0)), 1)
            inter[str(t)] = {a: b for a, b in row.items() if b > 0.05}
        res["internal_overlaps_mm3"] = inter; print(var, "internal", json.dumps(inter), flush=True)
    res["seconds"] = round(time.time() - t0, 1)
    json.dump(res, open(f"/home/user/cephalo-1/cephalo0/claws/check3/k2_{var}.json", "w"), indent=1)
