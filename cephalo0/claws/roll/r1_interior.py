"""roll r1: how much free room is inside the CLOSED Cephalo-3 ball (round-3 leg_cad5 solids at t = 0)? [CAD manifold3d]
Run: ZV=10 N1=40 N2=28 python3 r1_interior.py   -> results/r1_interior.json"""
import sys, os, json
os.environ.setdefault("ZV", "10"); os.environ.setdefault("N1", "40"); os.environ.setdefault("N2", "28")
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad5")
from z0_lib import *
RES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results"); os.makedirs(RES, exist_ok=True)
geo = dict(GEO_NEW, a_c=30.0); ly = layers(8.61, 9.0)
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
TENS = dict(s1=(defl(L1_NEW, 0.45 / 2),) * 2, s2=(defl(L2_NEW, 0.45 / 2),) * 2)
ENV = Env3(DP_NEW, geo, ly, tens=TENS, lock=dict(which=("shoulder", "elbow")), label="interior")
k, sol = ENV.sol(0.0)
legs = union([to_world(m, kk) for kk in range(4) for n, (m, g) in sol.items()])           # every leg part, 4 legs
claws = union([claw_pos(ENV.claw0, 0, 0, kk) for kk in range(4)])                           # the four lunes, closed
rd, ro, rn = build_relief(ENV)
dome = ENV.dome - union([rotz(rd, 90.0 * kk) for kk in range(4)])
shell_all = dome + claws
cav = sphere(R - WALL, NSEG)                                                                # inner cavity
free_total = cav - shell_all - legs
out = dict(R=R, WALL=WALL, cavity_mm3=vol(cav), legs_mm3=vol(legs ^ cav), shell_in_cavity_mm3=vol(shell_all ^ cav), free_mm3=vol(free_total))
dome_cav = cav ^ box(-R, R, -R, R, 2.0, R); lune_cav = cav ^ box(-R, R, -R, R, -R, 0.5)
out["dome_cavity_mm3"] = vol(dome_cav); out["dome_cavity_free_mm3"] = vol(dome_cav - dome - legs - claws)
out["lune_region_mm3"] = vol(lune_cav); out["lune_region_free_mm3"] = vol(lune_cav - claws - legs)
# free area per height
rows = []
for z in np.arange(-145.0, 146.0, 10.0):
    sl = shell_all.slice(float(z)) if False else None
zs = list(np.arange(-140.0, 146.0, 10.0)); prof = []
occ_all = union([dome, claws, legs])
for z in zs:
    r_in = math.sqrt(max(0.0, (R - WALL) ** 2 - z ** 2)); cav_area = math.pi * r_in ** 2
    cs = occ_all.slice(float(z)); occ = cs.area() if not cs.is_empty() else 0.0
    # occupied inside the cavity only: intersect with the disc
    disc = mf.CrossSection.circle(r_in, 96) if r_in > 1 else None
    occ_in = (cs ^ disc).area() if (disc is not None and not cs.is_empty()) else 0.0
    prof.append(dict(z=float(z), cavity_area=cav_area, occupied_area=occ_in, free_area=cav_area - occ_in))
out["profile"] = prof
# largest empty vertical cylinder on the axis, and empty cylinders in other places
def free_cyl(r, z0, z1, cx=0.0, cy=0.0):
    c = cyl_t((0, 0), -1, 1, r)                                                              # dummy to keep import use
    cyl = mf.Manifold.cylinder(z1 - z0, r, r, 48).translate([cx, cy, z0])
    return vol(cyl ^ occ_all) < 0.5
def max_r(z0, z1, cx=0.0, cy=0.0, rmax=140.0):
    lo, hi = 0.0, rmax
    for _ in range(14):
        mid = 0.5 * (lo + hi)
        if free_cyl(mid, z0, z1, cx, cy): lo = mid
        else: hi = mid
    return lo
out["axis_cyl_radius"] = {f"z{a}..{b}": max_r(a, b) for a, b in ((4, 100), (4, 60), (4, 40), (-60, -2), (-100, -2), (-140, -2), (-140, 100))}
# the dome cavity as a ball: largest free sphere centred on the axis above the plate
def free_sph(r, zc):
    s = mf.Manifold.sphere(r, 48).translate([0, 0, zc]); return vol(s ^ occ_all) < 0.5 and vol(s - cav) < 0.5
best = (0.0, 0.0)
for zc in np.arange(0, 120, 5.0):
    lo, hi = 0.0, 140.0
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        if free_sph(mid, zc): lo = mid
        else: hi = mid
    if lo > best[0]: best = (lo, float(zc))
out["best_axis_sphere"] = dict(r=best[0], zc=best[1])
json.dump(out, open(f"{RES}/r1_interior.json", "w"), indent=1, default=float)
print({k_: (round(v, 1) if isinstance(v, float) else v) for k_, v in out.items() if k_ not in ("profile",)})
print("profile z, free fraction:", [(p["z"], round(p["free_area"] / max(p["cavity_area"], 1e-9), 2)) for p in prof][::2])
