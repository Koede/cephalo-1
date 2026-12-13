import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad3")
from x0_lib import *
import time, itertools
t0 = time.time(); rows = []
for WC in (WC_PLATES, WC_OVER_PINS):
    for a_c in (20.0, 24.0, 28.0):
        for tc in (0.0, 3.0, 6.0, 9.0, 12.0):
            geo = dict(GEO_NEW, a_c=a_c); ly = layers(WC, tc)
            env = Env3(DP_NEW, geo, ly, tens=dict(s1=(3.2, 3.2), s2=(2.5, 2.5)))
            rr = {}
            for t in (0.0, 0.5, 1.0):
                r = collide(env, t); rr[t] = {q: round(r[q]) for q in ("vs_dome", "vs_own_claw", "vs_other_claws")}
            st = stance_block(geo, DP_NEW)
            row = dict(WC=WC, a_c=a_c, tc=tc, closed=rr[0.0], mid=rr[0.5], stand=rr[1.0], foot_r=round(st["foot_radius_mm"], 1), tip=round(st["tip_angle_4kg_deg"], 1))
            rows.append(row); print(json.dumps(row), f"{time.time()-t0:.0f}s", flush=True)
save3("x2_sweep", rows)
