import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
from y0_lib import *
import time; t0 = time.time()
geo = dict(GEO_NEW, a_c=FINAL["a_c"]); ly = layers(FINAL["WC"], FINAL["tc"])
env = Env3(DP_NEW, geo, ly, tens=dict(s1=(3.22, 3.22), s2=(2.47, 2.47)), lock=dict(which=("shoulder", "elbow")), label="smoke")
print("claw vol", round(vol(env.claw0)), "keyway", env.claw_info, round(time.time() - t0, 1), flush=True)
for t in (0.0, 0.5, 1.0):
    k, sol = env.sol(t); print(t, {q: round(vol(m), 1) for q, (m, g) in sol.items() if q.startswith(("cage", "lock", "sprocket_W", "wrist", "elbow"))})
    print("  internal", internal_overlaps({n: v for n, v in sol.items()}, None) and {a: b for a, b in internal_overlaps(sol, None).items() if tuple(a.split(" x ")) not in DESIGNED and tuple(reversed(a.split(" x "))) not in DESIGNED})
    r = collide(env, t); print("  ", {q: (round(v, 1) if isinstance(v, float) else v) for q, v in r.items() if q != "by_part"}, round(time.time() - t0), flush=True)
