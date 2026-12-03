"""Trivet rotor checks: fold-sweep and spin clearances (manifold min_gap), arm clearances, hand-over stand loads.

python3 trivet_checks.py   -> prints the tables and writes trivet_checks.json (~1 min)
"""
import json, numpy as np
import cephalo4 as C
import trivet as T

STAND = np.radians([-11.7, 0, 39.2, 0, 64.0, 0, -1.5, 0])
TULIP = np.radians([-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0])
CANDLE = np.radians([5.6, 0, -63.4, 0, -45.1, 0, 12.9, 0])
H_HANDOVER = 0.320                       # plate height while the arms hold the robot and the rotor folds / unfolds


def gap(a, b, reach=40.0):
    return float(a.min_gap(b, reach))


def fold_sweep(n=36):
    """Closest approach of every pair that must not touch, over the whole fold (runner drop 0 -> TRAVEL)."""
    pairs = [("blade0", "hub_core"), ("blade0", "hub_cheeks"), ("blade0", "runner_sleeve"), ("blade0", "runner_lugs"), ("blade0", "mast"), ("blade0", "blade1"),
             ("blade0", "link1"), ("link0", "runner_sleeve"), ("link0", "hub_core"), ("link0", "hub_cheeks"), ("link0", "mast"),
             ("runner_sleeve", "hub_cheeks"), ("runner_lugs", "hub_cheeks"), ("runner_lugs", "hub_core"), ("blade0", "cage")]
    worst = {p: (1e9, 0.0) for p in pairs}
    seat = []
    for s in np.linspace(0, T.TRAVEL, n):
        A, beta, h = T.assembly(s)
        for p in pairs:
            g = gap(A[p[0]], A[p[1]])
            if g < worst[p][0]:
                worst[p] = (g, beta)
        seat.append((s, beta, gap(A["runner_sleeve"], A["hub_core"])))
    return worst, seat


def spin_sweep():
    """Rotating parts against the stationary mast / cage / motor through a third of a turn, in flight and as legs."""
    out = {}
    for label, s in (("flight", 0.0), ("legs", T.TRAVEL)):
        w = {}
        for psi in np.arange(0, 120, 7.5):
            A, _, _ = T.assembly(s, psi)
            for rot in ("runner_sleeve", "runner_lugs", "link0", "blade0", "hub_core", "hub_cheeks", "shaft"):
                for st in ("mast", "cage", "motor"):
                    if (rot, st) in (("shaft", "motor"),):
                        continue
                    g = gap(A[rot], A[st], 30.0)
                    w[(rot, st)] = min(w.get((rot, st), 1e9), g)
        out[label] = w
    return out


def blade_envelope(betas):
    """(r, z, half-width) samples of the blades in the BODY frame (m) for every droop angle in betas: the volume swept
    while the rotor turns."""
    P = []
    for b in betas:
        for x in np.linspace(0, T.L_BLADE + T.TOE, 26):
            c = T.SHANK[0] if x < T.X_AIR else T.station(min(x, T.L_BLADE))[0]
            P.append(((T.R_H + x * np.cos(b * T.DEG)) * 1e-3, (T.Z_HINGE - x * np.sin(b * T.DEG)) * 1e-3, 0.5 * c * 1e-3))
    return np.array(P)


def arm_gap(q, betas, body_z=0.0):
    """Smallest distance between arm 0 (capsules) and the surface swept by the blades (axisymmetric bound)."""
    P, r, tip = C.arm_capsules(0, q, np.zeros(3))
    Rt, pt = tip
    P = np.vstack([P, pt + Rt[:, 0] * C.BLADE_OFF, pt + Rt[:, 0] * C.foot_drop()]); r = np.append(r, [0.020, 0.010])
    E = blade_envelope(betas)
    ra = np.hypot(P[:, 0], P[:, 1])
    d = np.hypot(ra[:, None] - E[None, :, 0], P[:, 2][:, None] - E[None, :, 1]) - E[None, :, 2] - r[:, None]
    return float(d.min())


def stand_pose(h):
    """Arm pose (all arms alike) with the feet where the 300 mm stand puts them and the plate at height h (m)."""
    foot, _ = C.tip_point(0, STAND, np.array([0, 0, 0.300]))
    q = C.ik(0, foot, None, STAND, STAND, np.array([0, 0, h]))
    f2, _ = C.tip_point(0, q, np.array([0, 0, h]))
    return q, float(np.linalg.norm(f2 - foot))


def stand_load(q, h, W):
    foot, _ = C.tip_point(0, q, np.array([0, 0, h]))
    tau = C.joint_torques(0, q, np.array([0, 0, h]), np.eye(3), np.array([[0, 0, W / 8]]), foot[None, :])
    return float(np.abs(tau / C.STALL).max()), float(np.abs(tau / C.RATED).max())


if __name__ == "__main__":
    L, _ = T.loads()
    res = {}
    worst, seat = fold_sweep()
    print("Fold sweep (36 steps): closest approach, mm (at droop deg)")
    for p, (g, b) in worst.items():
        print(f"   {p[0]:14s} - {p[1]:14s} {g:6.2f}  ({b:4.1f})")
    res["fold"] = {f"{a}-{b}": [g, be] for (a, b), (g, be) in worst.items()}
    print(f"   runner seat on the hub boss: gap {seat[0][2]:.1f} mm in flight -> {seat[-1][2]:.2f} mm at the end of travel")
    res["seat_gap_end"] = seat[-1][2]
    sp = spin_sweep()
    for label, w in sp.items():
        print(f"Spin, {label}: rotating vs stationary, mm")
        for (a, b), g in sorted(w.items(), key=lambda kv: kv[1])[:6]:
            print(f"   {a:14s} - {b:6s} {g:6.2f}")
        res["spin_" + label] = {f"{a}-{b}": g for (a, b), g in w.items()}
    sweep = np.linspace(T.BETA_F, T.BETA_L, 20)
    qh, err = stand_pose(H_HANDOVER)
    print(f"Hand-over stand: plate {H_HANDOVER*1000:.0f} mm, IK residual {err*1000:.2f} mm, pose {np.round(np.degrees(qh), 1)}")
    s_st, s_rt = stand_load(qh, H_HANDOVER, L["W"]); s0, r0 = stand_load(STAND, 0.300, L["W"])
    print(f"   static servo load: {s_st:.2f} x stall / {s_rt:.2f} x rated at 320 mm   (300 mm stand: {s0:.2f} / {r0:.2f})")
    tip_z = H_HANDOVER * 1000 + T.Z_HINGE + T.FOOT_Z
    g_arm = {"hand-over stand (blades anywhere 1-38 deg, turning)": arm_gap(qh, sweep),
             "300 mm stand, blades parked flat (walking)": arm_gap(STAND, [T.BETA_ENG]),
             "flight tulip, rotor spinning": arm_gap(TULIP, [T.BETA_F]),
             "quad-mode candle, rotor spinning": arm_gap(CANDLE, [T.BETA_F]),
             "tripod, arms in the tulip pose": arm_gap(TULIP, [T.BETA_L]),
             "tripod, arms hanging in the stand pose": arm_gap(STAND, [T.BETA_L])}
    print("Arm to blade-swept surface, mm:")
    for k, v in g_arm.items():
        print(f"   {k:55s} {v*1000:7.1f}")
    print(f"   toe above the floor while folding at the hand-over height: {tip_z:.0f} mm; parked flat at the 300 mm stand: "
          f"{300 + T.Z_HINGE - (T.L_BLADE + T.TOE) * np.sin(T.BETA_ENG * T.DEG):.0f} mm")
    res.update(arm_gap_mm={k: v * 1000 for k, v in g_arm.items()}, handover=dict(h=H_HANDOVER, ik_err=err, stall=s_st, rated=s_rt,
               q_deg=list(np.degrees(qh)), toe_clear_mm=tip_z))
    json.dump(res, open("trivet_checks.json", "w"), indent=1, default=float)
