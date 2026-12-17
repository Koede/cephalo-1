"""roll r6: pendulum drive with its axle INSIDE THE DOME: horizontal axle at height zA on the ball axis, bob rotating through a full 360 deg about it relative to the shell.
Swept envelope = cylinder (axis horizontal at azimuth az, radius rho = L + b, thickness w, centred on (0,0,zA)).  Overlap with every modelled solid of the CLOSED ball (dome with relief, legs, S1 servos, locks, lunes).  [CAD]"""
import sys, os, json
os.environ.setdefault("ZV", "10"); os.environ.setdefault("N1", "40"); os.environ.setdefault("N2", "28")
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad5")
from z0_lib import *
HERE = os.path.dirname(os.path.abspath(__file__))
geo = dict(GEO_NEW, a_c=30.0); ly = layers(8.61, 9.0)
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
TENS = dict(s1=(defl(L1_NEW, 0.45 / 2),) * 2, s2=(defl(L2_NEW, 0.45 / 2),) * 2)
ENV = Env3(DP_NEW, geo, ly, tens=TENS, lock=dict(which=("shoulder", "elbow")), label="dome-sweep")
k, sol = ENV.sol(0.0)
legs = union([to_world(m, kk) for kk in range(4) for n, (m, g) in sol.items()])
claws = union([claw_pos(ENV.claw0, 0, 0, kk) for kk in range(4)])
rd, ro, rn = build_relief(ENV); dome = ENV.dome - union([rotz(rd, 90.0 * kk) for kk in range(4)])
occ = union([dome, legs, claws]); cav = sphere(R - WALL, NSEG)
def sweep(zA, rho, w, az):
    c = mf.Manifold.cylinder(w, rho, rho, 96).translate([0, 0, -w / 2]).rotate([90, 0, 0])      # axis along y
    return rotz(c.translate([0, 0, zA]), az)
rows = []
for zA in (65.0, 70.0, 75.0, 80.0):
    for rho in (60.0, 65.0, 70.0):
        for w in (40.0, 80.0, 120.0):
            for az in (0.0, 45.0, 90.0):
                s = sweep(zA, rho, w, az)
                rows.append(dict(zA=zA, rho=rho, w=w, az=az, overlap_parts_mm3=vol(s ^ occ), outside_cavity_mm3=vol(s - cav)))
ok = [r for r in rows if r["overlap_parts_mm3"] < 0.5 and r["outside_cavity_mm3"] < 0.5]
print("clear cases:", len(ok), "of", len(rows))
for r in ok[:12]: print({k_: round(v, 2) for k_, v in r.items()})
# the largest clear envelope per axle azimuth / height at w = 80
best = {}
for az in (0.0, 45.0, 90.0):
    for zA in (60.0, 65.0, 70.0, 75.0, 80.0, 90.0):
        lo, hi = 0.0, min(zA - 2.0, 140.0 - zA)
        for _ in range(12):
            mid = 0.5 * (lo + hi); s = sweep(zA, mid, 80.0, az)
            if vol(s ^ occ) < 0.5 and vol(s - cav) < 0.5: lo = mid
            else: hi = mid
        best[f"az{az:.0f}_zA{zA:.0f}"] = lo
print("largest full-sweep radius, w=80:", {k_: round(v, 1) for k_, v in best.items()})
json.dump(dict(rows=rows, best_radius_w80=best), open(f"{HERE}/results/r6_dome_sweep.json", "w"), indent=1, default=float)
