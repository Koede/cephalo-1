import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad3")
from x0_lib import *
import time
t0 = time.time(); rows = []
WCs = [float(x) for x in sys.argv[1].split(",")]
for WC in WCs:
    for a_c in (24.0, 26.0, 28.0, 30.0):
        for tc in (6.0, 7.0, 8.0, 9.0, 10.0, 11.0):
            geo = dict(GEO_NEW, a_c=a_c); ly = layers(WC, tc)
            env = Env3(DP_NEW, geo, ly, tens=dict(s1=(3.2, 3.2), s2=(2.5, 2.5)))
            worst = 0.0; per = []
            for t, lab in NAMED:
                r = collide(env, t); v = r["vs_own_claw"] + r["vs_other_claws"] + r["vs_other_legs"]; per.append(round(v)); worst = max(worst, v)
            st = stance_block(geo, DP_NEW)
            row = dict(WC=WC, a_c=a_c, tc=tc, worst_claw_mm3=round(worst), per_pose=per, foot_r=round(st["foot_radius_mm"], 1), tip=round(st["tip_angle_4kg_deg"], 2))
            rows.append(row); print(json.dumps(row), f"{time.time()-t0:.0f}s", flush=True)
save3("x2b_sweep_" + sys.argv[1].replace(",", "_"), rows)
