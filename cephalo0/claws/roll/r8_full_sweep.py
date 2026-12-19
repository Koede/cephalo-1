"""roll r8: a pendulum drive turns FULL CIRCLE about its axle relative to the shell, and the axle must sit near the ball centre (an off-centre pivot orbits the centre and the bob can no longer hold a fixed forward offset).
So the swept envelope is a disc: cylinder, horizontal axis through the ball centre (z = zc), radius rho, thickness w, at azimuth az.  Largest rho that clears (a) legs only, (b) legs + lune walls, (c) everything modelled.  [CAD, closed pose]"""
import sys, os, json
os.environ.setdefault("ZV", "10"); os.environ.setdefault("N1", "40"); os.environ.setdefault("N2", "28")
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad5")
from z0_lib import *
HERE = os.path.dirname(os.path.abspath(__file__))
geo = dict(GEO_NEW, a_c=30.0); ly = layers(8.61, 9.0)
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
TENS = dict(s1=(defl(L1_NEW, 0.45 / 2),) * 2, s2=(defl(L2_NEW, 0.45 / 2),) * 2)
ENV = Env3(DP_NEW, geo, ly, tens=TENS, lock=dict(which=("shoulder", "elbow")), label="full-sweep")
k, sol = ENV.sol(0.0)
legs = union([to_world(m, kk) for kk in range(4) for n, (m, g) in sol.items()])
claws = union([claw_pos(ENV.claw0, 0, 0, kk) for kk in range(4)])
walls = claws ^ sphere(R - WALL - 0.5, NSEG)                                   # lune walls + attach and tip blocks, no skin
rd, ro, rn = build_relief(ENV); dome = ENV.dome - union([rotz(rd, 90.0 * kk) for kk in range(4)])
plate = dome ^ box(-R, R, -R, R, -0.5, 2.5)
sets = dict(legs=legs, legs_walls=legs + walls, everything=union([legs, claws, dome]))
def disc(rho, w, az, zc=0.0):
    c = mf.Manifold.cylinder(w, rho, rho, 96).translate([0, 0, -w / 2]).rotate([90, 0, 0]); return rotz(c.translate([0, 0, zc]), az)
def max_rho(S, w, az, zc=0.0):
    lo, hi = 0.0, 100.0
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        if vol(disc(mid, w, az, zc) ^ S) < 0.5: lo = mid
        else: hi = mid
    return lo
out = {}
for w in (20.0, 40.0):
    for name, S in sets.items():
        out[f"{name}_w{w:.0f}"] = {f"az{a:.0f}": round(max_rho(S, w, float(a)), 1) for a in (0, 15, 30, 45, 60, 75, 90)}
        print(name, "w", w, out[f"{name}_w{w:.0f}"], flush=True)
json.dump(out, open(f"{HERE}/results/r8_full_sweep.json", "w"), indent=1)
