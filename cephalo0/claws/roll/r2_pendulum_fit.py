"""roll r2: can a central pendulum module hang from the dome into the lower hemisphere of the CLOSED ball and swing?  Legs only vs lune walls separately.  [CAD manifold3d]
Pendulum = cylinder radius rp hanging from a horizontal axle (along y) at z = zp; swing about the axle by +-th.  Run: python3 r2_pendulum_fit.py"""
import sys, os, json
os.environ.setdefault("ZV", "10"); os.environ.setdefault("N1", "40"); os.environ.setdefault("N2", "28")
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad5")
from z0_lib import *
RES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results"); os.makedirs(RES, exist_ok=True)
geo = dict(GEO_NEW, a_c=30.0); ly = layers(8.61, 9.0)
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
TENS = dict(s1=(defl(L1_NEW, 0.45 / 2),) * 2, s2=(defl(L2_NEW, 0.45 / 2),) * 2)
ENV = Env3(DP_NEW, geo, ly, tens=TENS, lock=dict(which=("shoulder", "elbow")), label="roll")
k, sol = ENV.sol(0.0)
legs = union([to_world(m, kk) for kk in range(4) for n, (m, g) in sol.items() if n not in ("S1_servo",)])
claws = union([claw_pos(ENV.claw0, 0, 0, kk) for kk in range(4)])
walls_only = claws ^ (sphere(R - WALL - 0.5, NSEG))                       # lune walls + attach blocks + tip block, without the 2 mm skin
def pend(rp, zp, L, th, axis_deg=0.0):
    c = mf.Manifold.cylinder(L, rp, rp, 48).translate([0, 0, -L])         # hangs from z=0 down to -L
    c = c.rotate([0, th, 0]).translate([0, 0, zp])                         # swing about the y axis through (0,0,zp)
    return rotz(c, axis_deg)
out = dict(zp=None, rows=[])
for axis_deg in (0.0, 45.0):                                              # swing plane: 0 = the seam plane (x-z), 45 = the leg plane
    for rp in (10.0, 15.0, 20.0, 30.0):
        for L, zp in ((110.0, 8.0),):
            r = dict(axis_deg=axis_deg, rp=rp, L=L, zp=zp, th={})
            for th in (0, 15, 30, 45):
                vs = []
                for s in ((-1, 1) if th else (1,)):
                    p = pend(rp, zp, L, s * th, axis_deg)
                    vs.append((vol(p ^ legs), vol(p ^ walls_only), vol(p ^ ENV.dome)))
                r["th"][th] = dict(legs=max(v[0] for v in vs), walls=max(v[1] for v in vs), dome_plate=max(v[2] for v in vs))
            out["rows"].append(r); print(axis_deg, rp, {t: (round(v["legs"], 1), round(v["walls"]), round(v["dome_plate"])) for t, v in r["th"].items()}, flush=True)
# static: how close do the LEG parts come to the axis, by height (legs only, not walls)
def free_r(z0, z1):
    lo, hi = 0.0, 60.0
    for _ in range(14):
        mid = 0.5 * (lo + hi); cyl = mf.Manifold.cylinder(z1 - z0, mid, mid, 48).translate([0, 0, z0])
        if vol(cyl ^ legs) < 0.2: lo = mid
        else: hi = mid
    return lo
out["legs_axis_clear_r"] = {f"{a}..{b}": free_r(a, b) for a, b in ((-130, -2), (-100, -2), (-60, -2), (-30, -2), (-130, -60))}
# the lune walls: how far from the axis do they start (nothing to cut = 0); thickness of each wall 2 mm; four walls meet on the axis
out["wall_vol_mm3_all_four"] = vol(walls_only); out["legs_vol_mm3"] = vol(legs)
json.dump(out, open(f"{RES}/r2_pendulum_fit.json", "w"), indent=1, default=float)
print(out["legs_axis_clear_r"], round(out["wall_vol_mm3_all_four"]), round(out["legs_vol_mm3"]))
