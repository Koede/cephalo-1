"""Crank-rocker toggle linkage for the leg-exit swing hinge: a servo crank in the pocket, a coupler, and a lever pin on the swinging
segment.  The two dead centres of the crank-rocker are the two ends of the rocker's swing (stowed and leg), so each end is
mechanically locked by the linkage (toggle) and the servo is not loaded there.

Plane geometry in the stowed arm frame (x outward, z up), angles CCW from +x toward +z, same as cephalo0_joints.mat().
  H  hinge axis (pin point), P(th) lever pin on the swinging segment (distance c from H), O crank axis, Q crank pin (radius a), b coupler.
Synthesis: with the dead centres at the two ends, a = |D1 - D2| / 2 and b = (D1 + D2) / 2 where D = |P - O| at the ends.
"""
import math
import numpy as np


def rot(v, th_deg):
    c, s = math.cos(math.radians(th_deg)), math.sin(math.radians(th_deg))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])        # (x, z) rotated CCW by th: matches mat() acting on (x, z)


def lever_pin(H, v0, th_deg):
    """Lever pin position after the segment has turned th about H.  v0 = P0 - H in the stowed pose."""
    return np.asarray(H) + rot(v0, th_deg)


def circle_intersections(c0, r0, c1, r1):
    d = np.linalg.norm(c1 - c0)
    if d > r0 + r1 + 1e-6 or d < abs(r0 - r1) - 1e-6 or d == 0:
        return []
    a = (r0 ** 2 - r1 ** 2 + d ** 2) / (2 * d)
    h2 = r0 ** 2 - a ** 2
    h = math.sqrt(max(h2, 0.0))
    m = c0 + a * (c1 - c0) / d
    perp = np.array([-(c1 - c0)[1], (c1 - c0)[0]]) / d
    return [m + h * perp, m - h * perp]


def synthesize(H, v0, th_end, O, over_deg=3.0):
    """Crank radius a, coupler b with dead centres at th = 0 and th = th_end.  Returns dict or None."""
    P0 = lever_pin(H, v0, 0.0); P1 = lever_pin(H, v0, th_end)
    D0 = np.linalg.norm(P0 - O); D1 = np.linalg.norm(P1 - O)
    a = abs(D0 - D1) / 2.0; b = (D0 + D1) / 2.0
    if a < 1e-6:
        return None
    return dict(a=a, b=b, D0=D0, D1=D1, ext_at_stow=D0 > D1)


def crank_angle_of(O, Q):
    d = Q - O
    return math.degrees(math.atan2(d[1], d[0]))


def solve_rocker(H, v0, O, a, b, th_deg, Q_prev=None):
    """Crank pin Q for a given rocker angle: the point on the crank circle at distance b from P(th).  Chooses the branch nearer Q_prev."""
    P = lever_pin(H, v0, th_deg)
    sols = circle_intersections(np.asarray(O, float), a, P, b)
    if not sols:
        return None
    if Q_prev is None:
        return sols[0]
    return min(sols, key=lambda q: np.linalg.norm(q - Q_prev))


def sweep(H, v0, O, a, b, th_end, n=400, start_branch=0):
    """Crank angles (deg, unwrapped) and the rocker angles from 0 to th_end, following one branch.  Returns arrays or None if the linkage breaks."""
    ths = np.linspace(0.0, th_end, n)
    P0 = lever_pin(H, v0, 0.0)
    sols = circle_intersections(np.asarray(O, float), a, P0, b)
    if not sols:
        return None
    Q = sols[start_branch]
    phis = [crank_angle_of(np.asarray(O, float), Q)]
    Qs = [Q]
    for th in ths[1:]:
        Qn = solve_rocker(H, v0, O, a, b, th, Q)
        if Qn is None:
            return None
        Q = Qn; Qs.append(Q)
        phis.append(crank_angle_of(np.asarray(O, float), Q))
    phis = np.unwrap(np.radians(phis)); phis = np.degrees(phis)
    return ths, phis, np.array(Qs)


def advantage_and_transmission(H, v0, O, a, b, ths, Qs):
    """Torque advantage dphi/dth (rocker torque per crank torque) and the angle (deg) between the coupler and the lever pin's direction
    of motion (0 is the best force transfer, 90 deg is a singularity)."""
    adv = []; trans = []
    for th, Q in zip(ths, Qs):
        P = lever_pin(H, v0, th)
        r = P - np.asarray(H); cpl = Q - P
        # tangential direction of the lever pin motion
        tang = np.array([-r[1], r[0]]) / np.linalg.norm(r)
        cosg = abs(cpl @ tang) / np.linalg.norm(cpl)
        trans.append(math.degrees(math.acos(min(1.0, cosg))))     # angle between coupler and the lever pin's direction of motion: 0 is best, 90 is a singularity
    phi = np.unwrap(np.radians([crank_angle_of(np.asarray(O, float), Q) for Q in Qs]))
    adv = np.gradient(np.degrees(phi), ths)
    return np.abs(adv), np.array(trans)


def search(H, v0, th_end, region_pts, a_range=(8.0, 16.0), b_range=(18.0, 80.0), n=300):
    """Grid search over the crank axis O in region_pts for a feasible crank-rocker with the best minimum advantage over the middle 60 % of the swing."""
    best = []
    for O in region_pts:
        O = np.asarray(O, float)
        syn = synthesize(H, v0, th_end, O)
        if not syn: continue
        a, b = syn["a"], syn["b"]
        if not (a_range[0] <= a <= a_range[1] and b_range[0] <= b <= b_range[1]): continue
        for br in (0, 1):
            sw = sweep(H, v0, O, a, b, th_end, n=n, start_branch=br)
            if sw is None: continue
            ths, phis, Qs = sw
            # monotone rocker vs crank (no folding back)
            d = np.diff(phis)
            if not (np.all(d > 0) or np.all(d < 0)): continue
            adv, tr = advantage_and_transmission(H, v0, O, a, b, ths, Qs)
            mid = slice(int(0.2 * n), int(0.8 * n))
            best.append(dict(O=O, a=a, b=b, branch=br, crank_sweep=abs(phis[-1] - phis[0]), min_adv_mid=float(adv[mid].min()),
                             worst_angle_mid=float(tr[mid].max()), adv_mid_mean=float(adv[mid].mean())))
    best.sort(key=lambda r: -(min(r["min_adv_mid"], 1.6) + -0.01 * r["worst_angle_mid"]))
    return best
