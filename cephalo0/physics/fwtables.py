"""Firmware lookup tables of the arm drives: crank servo angle <-> swing of the exit hinge, cord payout of the winch for a swing.
These are numbers the real firmware would carry in flash.  They come from the rev 5 linkage (rev5/rev5_features.linkage_for) and the cord path (rev5/arms_cad.cord_points),
exactly as rev5/arms_sim.py used them.  They are calibration data, not poses: the plant never reads them."""
import os, sys, math, json
import numpy as np
PHYS = os.path.dirname(os.path.abspath(__file__)); REV6 = os.path.abspath(os.path.join(PHYS, "..", "rev6"))
if REV6 not in sys.path: sys.path.insert(0, REV6)
import rev6_features as RF
import arms_cad as CD
import arm_gen as MG
import arms_common as AC

_C = {}
def tables(g):
    if g in _C: return _C[g]
    lk = RF.linkage_for(g); d = MG.DESIGN[g]
    phis = np.array(lk["phis"], float); ths = np.array(lk["ths"], float)           # deg; swing ths <= 0, crank phis
    order = np.argsort(phis)
    cps = CD.cord_points(g)
    t = dict(group=g, phi0=float(lk["phi0"]), phi_end=float(lk["phi_end"]), phis=phis, ths=ths, order=order,
             jp=d["jp"], jl=d["jl"], prop_swing=d["prop_swing"], leg_swing=float(ths[-1]),
             lever={int(j): float(c["lever"]) for j, c in cps.items()},
             deltas_prop=[float(x) for x in AC.deltas_mine(g, "propeller")], deltas_leg=[float(x) for x in AC.deltas_mine(g, "leg")])
    _C[g] = t
    return t

def crank_deg_for_swing(g, swing_deg):
    """servo angle (deg relative to stowed, joint sign) that gives the swing (deg, <= 0) of the exit / leg hinge"""
    t = tables(g); ths, phis = t["ths"], t["phis"]
    phi = float(np.interp(swing_deg, ths[::-1], phis[::-1])) if ths[0] > ths[-1] else float(np.interp(swing_deg, ths, phis))
    return phi - t["phi0"]

def swing_for_crank_deg(g, crank_deg):
    t = tables(g); phi = crank_deg + t["phi0"]
    return float(np.interp(phi, t["phis"][t["order"]], t["ths"][t["order"]]))

def winch_deg_for_swing(g, swing_deg, slack_mm=0.2, joint=None):
    """winch servo angle (deg of payout) for the cord path growth of the swing hinge: lever x |swing| + slack.  joint: the swing hinge (default: the leg-exit hinge jl, which is the A exit hinge j2 for both
    A modes and the B body hinge j0 in leg mode; the B propeller swing hinge j1 is not crank driven)."""
    t = tables(g); j = t["jl"] if joint is None else joint
    return (t["lever"][j] * math.radians(abs(swing_deg)) + slack_mm) / SPOOL_MM * 180.0 / math.pi

SPOOL_MM = 10.0
