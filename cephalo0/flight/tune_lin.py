"""Linear closed-loop check of the horizontal loops of controller.py (one axis, continuous-time model with the flow delay as a lag).
python3 tune_lin.py   prints closed-loop eigenvalues for a gain set and a short scan."""
import numpy as np, json, os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import controller as C
def build(gn, tau_s=0.05, tau_f=0.03, Aqq=-5.19, Aqu=-0.69, It=0.0573, kd=0.109, obs=C.OBS_L, use_pos=True, ext_delay=0.0):
    g = 9.81; Bd = C.M_SLIDE * g / It
    # states: th q v d f | thh vh bh ith p iv
    n = 12; A = np.zeros((n, n))
    iTH, iQ, iV, iD, iF, iTHh, iVh, iBh, iIT, iP, iIV, iF2 = range(n)
    A[iTH, iQ] = 1
    A[iQ, iQ] = Aqq; A[iQ, iV] = Aqu; A[iQ, iD] = Bd
    A[iV, iTH] = g; A[iV, iV] = -kd
    A[iF2, iV] = 1 / tau_f; A[iF2, iF2] = -1 / tau_f          # two cascaded lags stand for the flow delay (40 ms) plus 50 Hz hold
    A[iF, iF2] = 1 / tau_f; A[iF, iF] = -1 / tau_f
    # observer
    L1, L2, L3 = obs
    A[iTHh, iQ] = 1; A[iTHh, iBh] = -1; A[iTHh, iF] = L1; A[iTHh, iVh] = -L1
    A[iVh, iTHh] = g; A[iVh, iVh] = -kd - L2; A[iVh, iF] = L2
    A[iBh, iF] = L3; A[iBh, iVh] = -L3
    A[iP, iVh] = 1
    # controller
    kv, kiv, kth, kith, kq, kp = gn["kv"], gn["kiv"], gn["kth"], gn["kith"], gn["kq"], (gn["kp_pos"] if use_pos else 0.0)
    # v_cmd = -kp p ; th_cmd = kv (v_cmd - vh)/g + iv ; iv' = kiv (v_cmd - vh)/g
    # eth = th_cmd - thh ; n = kth eth + ith - kq q ; d_cmd = n/(m g) ; ith' = kith eth
    ev = np.zeros(n); ev[iP] = -kp; ev[iVh] = -1.0
    th_cmd = kv * ev / g; th_cmd[iIV] += 1.0
    eth = th_cmd.copy(); eth[iTHh] -= 1.0
    ncmd = kth * eth; ncmd[iIT] += 1.0; ncmd[iQ] -= kq
    dcmd = ncmd / (C.M_SLIDE * g)
    A[iD, :] += dcmd / tau_s; A[iD, iD] -= 1 / tau_s
    A[iIT, :] = kith * eth
    A[iIV, :] = kiv * ev / g
    return A
if __name__ == "__main__":
    gn = dict(C.GAINS)
    ev = np.linalg.eigvals(build(gn)); ev = ev[np.argsort(-ev.real)]
    print("current gains: max Re", ev.real.max()); print(np.round(ev, 2))
    best = None
    for kv in (0.6, 0.9, 1.2, 1.6):
        for kth in (1.0, 1.7, 2.5):
            for kiv in (0.0, 0.1):
                for kith in (0.0, 0.3, 0.8):
                    for kp in (0.0, 0.4):
                        g2 = dict(gn, kv=kv, kth=kth, kiv=kiv, kith=kith, kp_pos=kp, kq=0.1)
                        e = np.linalg.eigvals(build(g2))
                        mr = e.real.max()
                        # require damping: min over complex of -Re/|lambda| for dominant
                        z = min([-x.real / abs(x) for x in e if abs(x) > 1e-6 and x.real > -2.0] or [1.0])
                        sc = mr
                        if best is None or sc < best[0]: best = (sc, g2, z)
                        if kith == 0.3 and kp == 0.4 and kiv == 0.0 and kth == 1.7: print(f"kv {kv} kth {kth} kiv {kiv} kith {kith} kp {kp}: max Re {mr:+.3f}  min zeta(slow) {z:.2f}")
    print("best", best[0], {k: best[1][k] for k in ("kv", "kth", "kiv", "kith", "kp_pos")}, "zeta", best[2])
