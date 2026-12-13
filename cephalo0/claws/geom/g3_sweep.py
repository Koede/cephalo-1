"""G3 step 1: sweep theta1, L1, L2, phi2 for the claw tetrapod leg: stance, fold bulge in the closed ball, reach along the pop-out path, tip angle, stand-up torque."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/geom")
from leg_model import *
import itertools

H_MAX = 40.0       # mm: deepest elbow bulge accepted in the closed ball (pocket depth into the dome interior or the lune) [assumed]
DROP_MIN = 10.0    # mm: claw top below the dome base plane [assumed]
BEND_MIN = 40.0    # deg: elbow bend wanted ("arch over then down", sketch 50 to 80 deg) [assumed filter]
M_REF = 4.0        # kg reference mass for the tip angle ranking [assumed]; the real mass is another agent's number


def pop_path(L1, L2, st, n=41):
    """polar pop-out path (folded chain rotated about the shoulder, chord length D0 -> reach).  Returns ok, dip_max (deepest the elbow goes below the claw top plane, mm), t_clear, torque rows."""
    ch = st["A"] - P0; hs = math.degrees(math.atan2(ch[1], ch[0])) % 360
    dip = []; pts = []
    for t in np.linspace(0, 1, n):
        A = polar_path(t, st["reach"], hs); E = ik2(P0, A, L1, L2, up=True)
        if E is None: return False, None, None, None
        pts.append((t, A, E)); dip.append(A[1] - E[1])
    dip = np.array(dip); tcl = next((p[0] for p, d in zip(pts, dip) if d <= 0 and all(dd <= 0 for dd in dip[[x[0] for x in pts].index(p[0]):])), 1.0)
    return True, float(dip.max()), float(tcl), pts


def standup_torques(pts, F):
    """vertical foot force F at the pole while the claw follows the pop-out path.  Virtual work with the claw held upright by the bars: tau1 = F (A_u - P0_u), tau2 = F (A_u - E_u) [N m]."""
    return np.array([(t, A[0], A[1], F * (A[0] - P0[0]) / 1000, F * (A[0] - E[0]) / 1000) for t, A, E in pts])


rows = []
for th1, ph2, L1, L2 in itertools.product(range(-10, 66, 5), (70, 80, 90), range(40, 201, 10), range(40, 221, 10)):
    if ph2 - th1 < 15: continue
    st = stance(th1, ph2, L1, L2)
    E0, h = fold(L1, L2)
    if E0 is None: continue
    ok, dip_max, t_clear, pts = pop_path(L1, L2, st)
    if not ok: continue
    hcg, md = cg_height(M_REF, st["H"], st["drop"], st["E"][1])
    tip = tip_angle_deg(st["rho_f"], hcg)
    F = M_REF * G / 4
    tau1_stand = F * (st["A"][0] - P0[0]) / 1000; tau2_stand = F * (st["A"][0] - st["E"][0]) / 1000
    tq = standup_torques(pts, F)
    rows.append(dict(th1=th1, ph2=ph2, L1=L1, L2=L2, bend=st["bend"], rho_f=st["rho_f"], H=st["H"], drop=st["drop"], reach=st["reach"], hfold=h, dip_max=dip_max, t_clear=t_clear, hcg=hcg, tip=tip,
                     tau1_stand=tau1_stand, tau2_stand=tau2_stand, tau1_peak=float(np.abs(tq[:, 3]).max()), tau2_peak=float(np.abs(tq[:, 4]).max()), m_dome=md))
print("feasible rows (closes, path reachable):", len(rows))
import pandas as pd
df = pd.DataFrame(rows)
df.to_csv(RES + "/g3_sweep_all.csv", index=False, float_format="%.3f")
sk = df[(df.hfold <= H_MAX) & (df["drop"] >= DROP_MIN) & (df.bend >= BEND_MIN)]
print("sketch-like feasible:", len(sk))
pd.set_option("display.width", 250); pd.set_option("display.max_columns", 30)
print(sk.sort_values("tip", ascending=False).head(15).round(1).to_string())
print("--- tallest/sketch-like (H>=250):")
print(sk[sk.H >= 250].sort_values("tip", ascending=False).head(8).round(1).to_string())
print("--- no bend filter, best tip:")
nb = df[(df.hfold <= H_MAX) & (df["drop"] >= DROP_MIN)]
print(nb.sort_values("tip", ascending=False).head(6).round(1).to_string())
