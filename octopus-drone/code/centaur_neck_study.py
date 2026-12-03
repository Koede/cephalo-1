#!/usr/bin/env python3
"""Centaur design study, subsystem NECK / WITHERS (2026-11-14).

The receiver that the octopus's four docking bars slide down into, the latch, the capture funnel, the contacts
across the joint and the question of whether the neck should articulate.  Hand estimates only: no CAD, no sim.

    python3 neck_study.py   ->  neck.json, neck_1_receivers.png, neck_2_latch.png, neck_3_articulation.png,
                                neck_4_recommended.png, neck.md, DONE.md   (all in this folder; runs in a few seconds)

Octopus frame: origin = centre of the plate underside, +z up.  SI units in the code (m, N, N m), mm in the documents.
Everything marked (est.) is an estimate to be replaced by CAD and bench tests.
"""
import json
import os
import sys
import warnings

warnings.filterwarnings("ignore", category=RuntimeWarning, module="mpl_toolkits")   # autoscale noise before Scene.done sets the limits

sys.path.insert(0, "/home/claude/octodrone")
import numpy as np
import sk3d
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Rectangle

OUT = os.path.dirname(os.path.abspath(__file__))
C = sk3d.COL
G = 9.81
RAD = np.pi / 180.0

# ====================================================================================================================
# 1. Facts from the brief (octopus) and from makers' listings
# ====================================================================================================================
OCTO_M = 12.81
W = OCTO_M * G                              # 125.7 N
COM_LOW, COM_HIGH = 0.060, 0.150            # CoM above the plate underside: arms low (brief, est.) / arms raised (est. bound)
PLATE_R, PLATE_T = 0.125, 0.006
HUB_R, PAD_R, PAD_Z = 0.057, 0.0475, -0.034
TRUN_R, TRUN_Z, TRUN_BR, TRUN_HL = 0.070, -0.016, 0.014, 0.026
FOLLOWER_R = 0.092
BAR_R, BAR_L = 0.070, 0.222
HEAD_T, SHANK_L = 0.005, 0.044              # head 45 x 13 x 5, shank 37 x 13 x 44 (taken as 44 below the head)
SHANK_TAN, SHANK_RAD = 0.037, 0.013
AIR_L = BAR_L - HEAD_T - SHANK_L            # 0.173 airfoil
CH_TIP, CH_ROOT = 0.026, 0.036
TC_TIP, TC_ROOT = 0.11, 0.18
PITCH_TIP, PITCH_ROOT = 3.0, 9.0            # deg.  Brief: "pitch <= 9 deg".  Linear 9 -> 3 is an estimate (see check below)
TIP_STOW, STROKE_DOCK, STROKE_FULL = 0.030, 0.108, 0.194
EYE_FROM_TIP, EYE_BORE, EYE_CAP = 0.061, 0.0062, 980.0
GUEST = dict(tan=0.036, r0=0.0650, r1=0.0746, depth=0.082, chamfer=0.003, pin_d=0.006, pin_in=0.006)
ARM_WORK = 12.0                             # N m, two arms working (first pass, est.)
PROP_MAX, N_PROP = 26.5, 8                  # N per arm prop
HORSE_M, CENTAUR_M, CENTAUR_ZC = 8.6, 21.4, 0.480
Y_FOOT, L_HIP = 0.170, 0.440
XC_FRONT = 0.166                            # centaur CoM behind the front hip line (first pass: front share 62.2 %)
Z_PLATE = 0.534                             # plate underside above the ground (first pass, option B)
BODY_TOP, BODY_BOT, BODY_W = 0.410, 0.310, 0.150
X_NECK = -0.110
# T-Motor MN605-S (maker's page, 2026-11): 2 x 626ZZ bearings, 6 mm shaft, max thrust 8.6 kg, 350 g
MOTOR = dict(C0=950.0, C=2340.0, shaft_d=0.006, thrust_max=8.6 * G, spacing=0.020,    # spacing between the bearings: est.
             sigma_allow=400e6)                                                       # shaft steel allowable: est.
MOTOR["axial_allow"] = 0.25 * MOTOR["C0"]                                             # small deep-groove bearings: about 0.25 C0
MOTOR["M_bearing"] = MOTOR["C0"] * MOTOR["spacing"]
MOTOR["M_shaft"] = MOTOR["sigma_allow"] * np.pi * MOTOR["shaft_d"] ** 3 / 32

# strengths used in the project (est.)
S_PACF, S_BEAR, S_PETG_Z = 80e6, 60e6, 20e6
E_PACF = 6.0e9                              # printed PA-CF (est.)
E_TPU = 40e6                                # TPU 95A thin pad in compression, incl. shape effect (est.)
MU_TPU = 0.6                                # TPU on the plate (est.)

# real actuators / parts (brief table + listings fetched 2026-11)
STS3215 = dict(rated=0.98, stall=2.94, m=0.055, s60=0.222)
STS3250 = dict(rated=1.63, stall=4.90, m=0.0745, s60=0.20)
CYBERGEAR = dict(rated=4.0, peak=12.0, m=0.317, rpm=240)
AK70 = dict(rated=8.3, peak=24.8, m=0.521, rpm=148)
L16_150 = dict(force=200.0, backdrive=102.0, speed=0.008, m=0.074, stall_A=0.65)      # Actuonix L16-100-150-12-P
US5881 = dict(bop_max=30e-3, brp_min=9.5e-3, vmin=3.5, vmax=24.0)                       # Adafruit 158 (Melexis datasheet)
MILLMAX_9A = 9.0                                                                        # Mill-Max 08xx rugged spring pin, 10 C rise

# ====================================================================================================================
# 2. The recommended neck (option D): dimensions in the octopus frame, octopus seated
# ====================================================================================================================
N = dict(
    pad_r0=0.100, pad_r1=0.112, pad_half_deg=9.0, n_pad=8, pad_t=0.003,     # TPU seat pads on the plate underside
    cup_r=0.096, collar_r=0.118,                                             # cup inner wall clears the followers (r 92)
    deck_z=-0.0355,                                                          # 1.5 mm under the hub pad: nothing touches the hub
    mouth_tan=0.066, mouth_rad=0.044, funnel_d=0.021,                        # sheath mouth at the deck, funnel depth
    sheath_clr=0.0008, sheath_wall=0.002, sheath_bot=-0.228,                 # open bottom 4 mm below the seated tip
    horn_tan=0.034, horn_rad=0.0084, horn_r0=0.0656, horn_tip_z=0.025,       # draw horn in the octopus's guest socket
    horn_tip_tan=0.022, horn_tip_rad=0.003, horn_taper=0.010, horn_foot_z=-0.070,
    slot_w=0.0082, slot_h=0.0070,                                            # slot for the octopus's own 6 mm latch pin
    wedge_deg=8.0, wedge_stroke=0.0085, wedge_z=-0.052, wedge_w=0.010, wedge_h=0.007, takeup=0.0010,
    bolt_d=0.004, bolt_stroke=0.0075, bolt_z=-0.163, bolt_cant=0.0025, bolt_bore_L=0.020, latch_clr=0.0004,
    post_R=0.1254, post_h=0.008, post_lead=0.004, post_half_deg=9.0,
    key_d=0.008, cam1_deg=45.0, cam2_deg=35.0, belt_ratio=2.0,
    pogo_r=(0.113, 0.123),
)


def blade(s, pitch=None):
    """Airfoil at distance s (m) from the tip: chord, thickness, pitch (deg), radial envelope, tangential envelope."""
    f = np.clip(np.asarray(s, float) / AIR_L, 0.0, 1.0)
    c = CH_TIP + (CH_ROOT - CH_TIP) * f
    t = (TC_TIP + (TC_ROOT - TC_TIP) * f) * c
    th = (PITCH_TIP + (PITCH_ROOT - PITCH_TIP) * f) if pitch is None else pitch + 0 * f
    env = c * np.sin(th * RAD) + t * np.cos(th * RAD)
    tan = c * np.cos(th * RAD) + t * np.sin(th * RAD)
    return c, t, th, env, tan


def bar_env(s, pitch=None):
    """Radial and tangential envelope of the whole bar at distance s from the tip (airfoil, then shank)."""
    s = np.asarray(s, float)
    _, _, _, env, tan = blade(s, pitch)
    return np.where(s > AIR_L, SHANK_RAD, env), np.where(s > AIR_L, SHANK_TAN, tan)


def sheath(d, pitch=None):
    """Inner section of the tapered sheath at depth d (m) below the deck: (radial, tangential).  The sheath follows the
    SEATED blade with N['sheath_clr'] all round; the top N['funnel_d'] is the funnel from the mouth."""
    d = np.asarray(d, float)
    s_seat = (N["deck_z"] - (-(TIP_STOW + STROKE_FULL))) - d          # blade station that sits at this depth when seated
    er, et = bar_env(np.maximum(s_seat, 0.0), pitch)
    wr, wt = er + 2 * N["sheath_clr"], et + 2 * N["sheath_clr"]
    er0, et0 = bar_env((N["deck_z"] + TIP_STOW + STROKE_FULL) - N["funnel_d"], pitch)
    f = np.clip(d / N["funnel_d"], 0, 1)
    fr = N["mouth_rad"] + (er0 + 2 * N["sheath_clr"] - N["mouth_rad"]) * f
    ft = N["mouth_tan"] + (et0 + 2 * N["sheath_clr"] - N["mouth_tan"]) * f
    return np.where(d < N["funnel_d"], np.maximum(fr, wr), wr), np.where(d < N["funnel_d"], np.maximum(ft, wt), wt)


# ====================================================================================================================
# 3. Joint load model: rigid plate on compression-only pads, tension-only ties with slack and preload
# ====================================================================================================================
def solve_joint(pads, ties, Fz, M, phi):
    """pads: array rows (x, y, k, area).  ties: array rows (x, y, k, s0, kind) with force k * max(0, u - s0).
    u(x, y) = w + a x + b y is the plate lift (0 = pads just touching).  Fz = net downward force on the plate,
    M = tipping moment whose pad reaction shifts toward +phi (rad).  Active-set iteration on a 3 x 3 system."""
    px, py, pk, pa = pads.T
    tx, ty, tk, ts = ties[:, 0], ties[:, 1], ties[:, 2], ties[:, 3]
    fp = np.column_stack([np.ones_like(px), px, py]); ft = np.column_stack([np.ones_like(tx), tx, ty])
    L = np.array([Fz, M * np.cos(phi), M * np.sin(phi)])
    ap = np.ones(len(px), bool); at = np.zeros(len(tx), bool)
    q = np.zeros(3)
    for _ in range(200):
        K = (fp[ap].T * pk[ap]) @ fp[ap] + (ft[at].T * tk[at]) @ ft[at] + 1e-3 * np.eye(3)
        rhs = (ft[at].T * (tk[at] * ts[at])).sum(axis=1) - L
        q = np.linalg.solve(K, rhs)
        up, ut = fp @ q, ft @ q
        ap2, at2 = up < 0, ut > ts
        if (ap2 == ap).all() and (at2 == at).all():
            break
        ap, at = ap2, at2
    up, ut = fp @ q, ft @ q
    Fp = np.where(up < 0, -pk * up, 0.0); Ft = np.where(ut > ts, tk * (ut - ts), 0.0)
    return dict(q=q, Fp=Fp, Ft=Ft, p_max=(Fp / pa).max(), gap=max(up.max(), 0.0), tilt=np.degrees(np.hypot(q[1], q[2])),
                Mpad=(Fp * (px * np.cos(phi) + py * np.sin(phi))).sum(), Npad=Fp.sum())


def collar_pads():
    rows = []
    r = 0.5 * (N["pad_r0"] + N["pad_r1"])
    a_pad = np.pi * (N["pad_r1"] ** 2 - N["pad_r0"] ** 2) * (2 * N["pad_half_deg"] / 360.0)
    for i in range(N["n_pad"]):
        for da in (-6.0, 0.0, 6.0):
            a = (45.0 * i + da) * RAD
            rows.append((r * np.cos(a), r * np.sin(a), E_TPU * (a_pad / 3) / N["pad_t"], a_pad / 3))
    return np.array(rows), a_pad


def hub_pad():
    rows = []
    for r0, r1 in ((0.0, 0.020), (0.020, 0.036), (0.036, PAD_R)):
        area = np.pi * (r1 ** 2 - r0 ** 2) / 12
        for j in range(12):
            a = 30.0 * j * RAD; r = 0.5 * (r0 + r1)
            rows.append((r * np.cos(a), r * np.sin(a), E_TPU * area / 0.004, area))
    return np.array(rows)


P_HORN = 18.0                                     # N per horn from the wedge (mu 0.15, see latch_numbers)
K_BAR, K_BELT, K_HORN = 2.0e6, 4.0e4, 3.0e6      # N/m per tie (est.): seated bar through hub and motor / through the elevator belts / horn
BAR, GUEST_TIE = 0, 1                             # tie kinds: on the rotating hub / on the octopus body


def option_model(name, P_horn=P_HORN):
    """Returns pads, ties (with s0 set so that the stated preload exists at rest), seat-on-hub flag."""
    ring = lambda r, az0, k, kind: [(r * np.cos((az0 + 90 * i) * RAD), r * np.sin((az0 + 90 * i) * RAD), k, 0.0, kind) for i in range(4)]
    if name == "A":       # dummy belly: seat on the hub pad, bars at the dock stroke held by the elevator belts, 60 N cinch
        pads = hub_pad(); ties = np.array(ring(BAR_R, 0, K_BELT, GUEST_TIE)); pre = np.full(4, 15.0); slack = np.zeros(4)
    elif name == "B":     # deep collar: seated bars, snug (0.1 mm), no preload
        pads = collar_pads()[0]; ties = np.array(ring(BAR_R, 0, K_BAR, BAR)); pre = np.zeros(4); slack = np.full(4, 1e-4)
    elif name == "C":     # B + four horse bars latched by the octopus (seated on shoulders in the horse)
        pads = collar_pads()[0]; ties = np.array(ring(BAR_R, 0, K_BAR, BAR) + ring(BAR_R, 45, K_BAR, GUEST_TIE))
        pre = np.zeros(8); slack = np.full(8, 1e-4)
    else:                 # D: four draw horns preloaded by self-locking wedges; bars bolted with 1.1 mm of free play
        pads = collar_pads()[0]; ties = np.array(ring(0.0698, 45, K_HORN, GUEST_TIE) + ring(BAR_R, 0, K_BAR, BAR))
        pre = np.r_[np.full(4, P_horn), np.zeros(4)]; slack = np.r_[np.zeros(4), np.full(4, 1.1e-3)]
    u_rest = -(W + pre.sum()) / pads[:, 2].sum()
    ties[:, 3] = u_rest - pre / ties[:, 2] + slack
    return pads, ties, name == "A"


CASES = [   # name, sideways g, arm moment, weight factor on the seat, CoM height above the plate underside
    ("trot, 0.5 g sideways", 0.5, 0.0, 1.0, COM_LOW),
    ("hard stop, 1 g", 1.0, 0.0, 1.0, COM_LOW),
    ("arms working + 0.5 g", 0.5, ARM_WORK, 1.0, COM_HIGH),
    ("horse on its side", 1.0, 0.0, 0.0, COM_LOW),
    ("3 g tip-over, arms low", 3.0, 0.0, 0.0, COM_LOW),
    ("3 g tip-over, arms high", 3.0, 0.0, 0.0, COM_HIGH),
]


def neck_loads():
    out = {}
    lift = min(N_PROP * PROP_MAX - W, HORSE_M * G)            # abuse: full throttle with the latch closed
    for name in "ABCD":
        pads, ties, on_hub = option_model(name)
        seat_h = -PAD_Z if on_hub else 0.0
        kind = ties[:, 4]
        rows = {}
        for cname, g_lat, m_arm, wf, h in CASES + [("lift-off with the latch closed", 0.0, 0.0, None, 0.0)]:
            Fz = -lift if wf is None else wf * W
            M = g_lat * W * (h + seat_h) + m_arm
            worst = dict(tie=0.0, tie_guest=0.0, m_ax=0.0, m_mom=0.0, p=0.0, gap=0.0, tilt=0.0)
            for phi in np.radians(np.arange(0, 91, 7.5)):
                r = solve_joint(pads, ties, Fz, M, phi)
                Fb = r["Ft"] * (kind == BAR)
                m_ax = Fb.sum(); m_mom = np.hypot((Fb * ties[:, 0]).sum(), (Fb * ties[:, 1]).sum())
                if on_hub:                                     # seat reaction itself passes through the motor
                    m_ax, m_mom = r["Npad"], abs(r["Mpad"])
                worst = dict(tie=max(worst["tie"], Fb.max() if (kind == BAR).any() else 0.0),
                             tie_guest=max(worst["tie_guest"], (r["Ft"] * (kind == GUEST_TIE)).max()),
                             m_ax=max(worst["m_ax"], m_ax), m_mom=max(worst["m_mom"], m_mom), p=max(worst["p"], r["p_max"]),
                             gap=max(worst["gap"], r["gap"]), tilt=max(worst["tilt"], r["tilt"]))
            worst.update(M=M, Fz=Fz, shaft_sigma=32 * worst["m_mom"] / (np.pi * MOTOR["shaft_d"] ** 3),
                         brg_radial=worst["m_mom"] / MOTOR["spacing"],
                         ok_motor=bool(worst["m_mom"] <= MOTOR["M_shaft"] and (on_hub or worst["m_ax"] <= MOTOR["axial_allow"])),
                         ok_tie=bool(max(worst["tie"], worst["tie_guest"]) <= EYE_CAP))
            rows[cname] = worst
        # moment at which the seat starts to rock (first pad point lifts) with the weight on it
        lo, hi = 0.0, 80.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            g = max(solve_joint(pads, ties, W, mid, ph)["gap"] for ph in np.radians([0, 22.5, 45]))
            lo, hi = (mid, hi) if g <= 1e-9 else (lo, mid)
        seat_r = PAD_R if on_hub else 0.5 * (N["pad_r0"] + N["pad_r1"])
        pre = dict(A=60.0, B=0.0, C=0.0, D=4 * P_HORN)[name]
        out[name] = dict(cases=rows, rock_start=lo, tip_edge=(W + pre) * (PAD_R if on_hub else N["pad_r1"]), preload=pre,
                         yaw_friction=MU_TPU * (W + pre) * (2 / 3 * PAD_R if on_hub else seat_r),
                         shear_friction=MU_TPU * (W + pre), seat_r=seat_r)
    out["lift_pull"] = lift
    return out


# ====================================================================================================================
# 4. Latch, release, cinch
# ====================================================================================================================
def spring(d, D, n, Gs=79e9):
    """Helical compression spring: rate (N/m) for wire d, mean diameter D, n active coils (music wire)."""
    return Gs * d ** 4 / (8 * D ** 3 * n)


def spring_tau(F, d, D):
    c = D / d; kw = (4 * c - 1) / (4 * c - 4) + 0.615 / c
    return 8 * F * D * kw / (np.pi * d ** 3)


def hall_B(z, Br=1.2, R=0.0015, t=0.002):
    """On-axis field of a disc magnet (N35, dia 3 x 2 mm) at distance z from its face, tesla."""
    return 0.5 * Br * ((z + t) / np.hypot(z + t, R) - z / np.hypot(z, R))


def latch_numbers():
    o = {}
    # --- geometry facts the latch depends on
    o["eye_z"] = -(TIP_STOW + STROKE_FULL) + EYE_FROM_TIP                         # -0.163
    o["guest_tip_z"] = PAD_Z + (TIP_STOW + STROKE_DOCK + PAD_Z)                   # partner tip in the receiver's frame: +0.070
    o["guest_pin_z"] = o["guest_tip_z"] - EYE_FROM_TIP                            # +0.009: where the octopus's own pin sits
    c, t, th, env, tan = blade(EYE_FROM_TIP)
    o["blade_at_eye"] = dict(chord=float(c), t=float(t), pitch=float(th), env=float(env))
    # --- bar bolts (lower cam): dia 4 nose in the 6.2 eyelet, fired by a spring, withdrawn by the key shaft
    o["bolt_window"] = 0.5 * (EYE_BORE - N["bolt_d"])                             # +-1.1 mm of height error accepted
    o["pin6_window"] = 0.5 * (EYE_BORE - 0.006)                                   # a 6 mm pin would need +-0.1 mm
    stack = dict(eyelet_to_head=0.2, shoulder_to_hub=0.2, hub_to_plate=0.2, tpu_pad=0.15, collar_height=0.2,
                 core_163mm_print=0.33)                                           # mm, est.
    o["stack"] = stack; o["stack_worst"] = sum(stack.values()); o["stack_rss"] = float(np.sqrt(sum(v * v for v in stack.values())))
    kb = spring(0.0005, 0.0055, 12)
    o["bolt_spring"] = dict(d=0.5, D=5.5, n=12, k=kb, F_home=4.0, F_back=4.0 + kb * N["bolt_stroke"])
    o["bolt_spring"]["tau"] = spring_tau(o["bolt_spring"]["F_back"], 0.0005, 0.0055)
    # bolt strength at the eyelet rating
    A4 = np.pi * N["bolt_d"] ** 2 / 4
    o["bolt"] = dict(shear_cap=A4 * 600e6, bend_at_980=32 * EYE_CAP * N["bolt_cant"] / (np.pi * N["bolt_d"] ** 3),
                     eyelet_cap_d4=EYE_CAP * N["bolt_d"] / 0.006,
                     bore_bearing_cap=N["bolt_d"] * 0.008 * S_BEAR)               # 8 mm edge zone of the printed bore
    # ramp-nose alternative (copy of the octopus guest latch: 6 mm pin, 45 deg nose, snaps passively)
    Fs = o["bolt_spring"]["F_back"]
    o["ramp"] = {f"mu{mu}": 4 * Fs * np.tan(45 * RAD + np.arctan(mu)) for mu in (0.2, 0.3)}
    o["elevator_push"] = dict(first_pass_cinch=60.0, sts3215_rated_on_20T=STS3215["rated"] / 0.00637)
    o["octo_pin_ramp"] = 4 * 8.0 * np.tan(45 * RAD + np.arctan(0.3))               # octopus pins riding over the horn tips (8 N springs, est.)
    # --- cinch: draw horns pulled down by self-locking wedge bars (upper cam)
    a = N["wedge_deg"] * RAD
    Fw = 8.0
    kw_ = spring(0.0007, 0.0063, 13.5)
    cinch = dict(F_spring=Fw, spring=dict(d=0.7, D=6.3, n=13.5, k=kw_, F_back=Fw + kw_ * N["wedge_stroke"]))
    cinch["spring"]["tau"] = spring_tau(cinch["spring"]["F_back"], 0.0007, 0.0063)
    cinch["spring"]["len_home"] = 0.033 - Fw / kw_; cinch["spring"]["len_back"] = 0.033 - cinch["spring"]["F_back"] / kw_
    for mu in (0.10, 0.15, 0.30):
        ph = np.arctan(mu)
        ratio = 1.0 / (np.tan(a + ph) + np.tan(ph))
        P = Fw * ratio
        pull = P * (np.tan(ph) + np.tan(ph - a)) + cinch["spring"]["F_back"]
        cinch[f"mu{mu:.2f}"] = dict(ratio=ratio, P_horn=P, P_total=4 * P, pull_out=pull, self_locking=bool(a < 2 * ph))
    cinch["stroke_for_takeup"] = N["takeup"] / np.tan(a)
    Fj = W + 4 * P_HORN                                                                           # a jacking collar lifts the octopus too
    o["cinch_alt"] = dict(cam_ring_T=Fj * 0.106 * (np.tan(3 * RAD + np.arctan(0.2)) + 0.2),
                          screw_jack_T=Fj * 0.0035 * np.tan(np.arctan(0.002 / (np.pi * 0.007)) + np.arctan(0.2)),
                          elevator_pull=60.0, wedge_force_total=4 * Fw)
    o["cinch"] = cinch
    # --- key shaft torques (one-sided spiral cams: wedges 0-45 deg, bolts 45-80 deg)
    dr1 = N["wedge_stroke"] / (N["cam1_deg"] * RAD); dr2 = N["bolt_stroke"] / (N["cam2_deg"] * RAD)
    T1 = 4 * cinch["mu0.15"]["pull_out"] * dr1; T1w = 4 * cinch["mu0.30"]["pull_out"] * dr1
    T2 = 4 * o["bolt_spring"]["F_back"] * 1.3 * dr2
    shaft_rated = STS3215["rated"] * N["belt_ratio"] * 0.95; shaft_stall = STS3215["stall"] * N["belt_ratio"] * 0.95
    o["key"] = dict(dr1=dr1, dr2=dr2, T_uncinch=T1, T_uncinch_worst=T1w, T_bolts=T2, shaft_rated=shaft_rated, shaft_stall=shaft_stall,
                    margin_rated=shaft_rated / max(T1, T2), margin_stall=shaft_stall / max(T1w, T2),
                    servo_load=max(T1, T2) / (N["belt_ratio"] * 0.95),
                    t_move=(N["cam1_deg"] + N["cam2_deg"]) / 60.0 * STS3215["s60"] * N["belt_ratio"],
                    manual_T=max(T1w, T2) + 0.3 * N["belt_ratio"], handle=0.100)                 # servo back-drive 0.3 N m (est.)
    o["key"]["manual_F"] = o["key"]["manual_T"] / o["key"]["handle"]                              # N per side of a 100 mm T-handle
    # --- horn strength
    At = (N["horn_tan"] - N["wedge_w"]) * N["horn_rad"]                                           # net section at the wedge slot
    o["bolt_fit"] = dict(tan=(N["latch_clr"] + 0.0003), vert=0.0003)                              # eyelet error at the bolt after the one-time shim (est.)
    o["bolt_fit"]["total"] = float(np.hypot(o["bolt_fit"]["tan"], o["bolt_fit"]["vert"])); o["bolt_fit"]["margin"] = o["bolt_window"] / o["bolt_fit"]["total"]
    eng = (GUEST["r1"] - GUEST["pin_in"]); eng = (N["horn_r0"] + N["horn_rad"]) - eng              # pin overlap in the horn: 5.4 mm
    o["horn"] = dict(net_area=At, sigma_at_980=EYE_CAP / At, pin_overlap=eng, slot_bearing_cap=0.006 * eng * S_BEAR,
                     shear_out_cap=2 * eng * 0.008 * 0.5 * S_PACF,
                     wedge_bearing_at_980=EYE_CAP / (N["horn_rad"] * N["wedge_w"]),
                     wedge_bend_at_980=(EYE_CAP * 0.012 / 4) / (N["wedge_w"] * N["wedge_h"] ** 2 / 6))
    # --- lock-confirm Hall switches (Adafruit 158, US5881LUA) with a dia 3 x 2 mm N35 magnet on each bolt / wedge
    home, short = 0.0025, 0.0025 + 0.0044          # gap when the bolt is home / when its nose rests on the blade (4.4 mm short)
    o["hall"] = dict(B_home=hall_B(home), B_short=hall_B(short), B_back=hall_B(home + N["bolt_stroke"]),
                     on_margin=hall_B(home) / US5881["bop_max"], off_margin=US5881["brp_min"] / hall_B(short))
    return o


# ====================================================================================================================
# 5. Capture and alignment
# ====================================================================================================================
def capture_numbers():
    o = {}
    tip_r, tip_t = bar_env(0.0)
    cap_r, cap_t = 0.5 * (N["mouth_rad"] - float(tip_r)), 0.5 * (N["mouth_tan"] - float(tip_t))
    o["stage1"] = dict(rad=cap_r, tan=cap_t, h=TIP_STOW + STROKE_DOCK + N["deck_z"])        # tips reach the deck at this height
    lever = TIP_STOW + STROKE_DOCK + COM_LOW                                                  # tips below the octopus CoM

    def d_max(yaw_deg, tilt_deg):
        """Largest sideways offset (any direction) at which all four tips still fall inside their mouths."""
        phis = np.radians(np.arange(0, 360, 2.5)); az = np.radians(45 + 90 * np.arange(4))
        def ok(d):
            rad = d * np.cos(phis[:, None] - az[None, :]); tan = d * np.sin(phis[:, None] - az[None, :]) + BAR_R * yaw_deg * RAD
            return bool((np.abs(rad) <= cap_r).all() and (np.abs(tan) <= cap_t).all())
        lo, hi = 0.0, 0.06
        for _ in range(40):
            mid = 0.5 * (lo + hi); lo, hi = (mid, hi) if ok(mid) else (lo, mid)
        return max(lo - lever * np.tan(tilt_deg * RAD), 0.0)

    o["offset_alone"] = d_max(0, 0)
    o["yaw_alone"] = np.degrees(cap_t / BAR_R)
    o["tilt_alone"] = np.degrees(np.arctan(o["offset_alone"] / lever))
    o["combo"] = {f"yaw{y}_tilt{t}": d_max(y, t) for y, t in ((2, 0), (5, 0), (0, 1), (0, 2), (2, 1), (3, 2))}
    o["lever"] = lever
    # stage 2: play of the bars in the tapered sheaths while the octopus comes down (bars at the dock stroke)
    hs = np.linspace(o["stage1"]["h"], 0.0, 120)
    play_r, play_t = [], []
    for h in hs:
        D = o["stage1"]["h"] - h
        dd = np.linspace(0.0, max(D, 1e-6), 60)
        wr, wt = sheath(dd); er, et = bar_env(D - dd)
        play_r.append(0.5 * float((wr - er).min())); play_t.append(0.5 * float((wt - et).min()))
    o["h"] = hs; o["play_r"] = np.array(play_r); o["play_t"] = np.array(play_t)
    play_at = lambda h: (float(np.interp(-h, -hs, o["play_r"])), float(np.interp(-h, -hs, o["play_t"])))
    wr9, _ = sheath(np.array([0.0425]), 9.0); er9, _ = bar_env(np.array([0.0]), 9.0)
    o["play_r_h60_pitch9"] = 0.5 * float(wr9[0] - er9[0])
    # stage 3: the hub passes the horn tips, then the horn tips enter the octopus's guest sockets
    h_hub = N["horn_tip_z"] - PAD_Z                                                           # 59 mm
    tip_in = N["horn_r0"] + 0.5 * N["horn_rad"] - 0.5 * N["horn_tip_rad"]                     # inboard face of the horn tip
    clr_hub = tip_in - HUB_R
    cx, cy = tip_in, 0.5 * N["horn_tip_tan"]                                                  # horn tip corner nearest a trunnion (bar at 45 deg)
    clr_trun = abs((cy - cx) / np.sqrt(2)) - TRUN_HL
    tol = dict(print=0.3, bar_tip=1.0, hub_park=BAR_R * 1.0 * RAD * 1e3, horn=0.3, guest_slot=0.3)   # mm (est.)
    o["tol"] = tol
    pr, pt = play_at(h_hub)
    o["stage3a"] = dict(h=h_hub, clr_hub=clr_hub, clr_trun=clr_trun, play_r=pr, play_t=pt,
                        need=pr + (tol["print"] + tol["bar_tip"] + tol["horn"]) * 1e-3)
    h_horn = N["horn_tip_z"]
    cap3_r = 0.5 * (GUEST["r1"] - GUEST["r0"]) - 0.5 * N["horn_tip_rad"] + GUEST["chamfer"]
    cap3_t = 0.5 * GUEST["tan"] - 0.5 * N["horn_tip_tan"] + GUEST["chamfer"]
    pr, pt = play_at(h_horn)
    o["stage3b"] = dict(h=h_horn, cap_r=cap3_r, cap_t=cap3_t, play_r=pr, play_t=pt,
                        need_r=pr + (tol["print"] + tol["bar_tip"] + tol["horn"] + tol["guest_slot"]) * 1e-3,
                        need_t=pt + (tol["print"] + tol["bar_tip"] + tol["horn"] + tol["guest_slot"] + tol["hub_park"]) * 1e-3)
    # stage 4: full horn section in the guest slot; stage 5: rim posts; final
    o["stage4"] = dict(h=h_horn - N["horn_taper"], play_r=0.5 * (GUEST["r1"] - GUEST["r0"] - N["horn_rad"]),
                       play_t=0.5 * (GUEST["tan"] - N["horn_tan"]))
    o["stage5"] = dict(h=N["post_h"] + N["post_lead"], cap=N["post_lead"], play=N["post_R"] - PLATE_R)
    o["final"] = dict(offset=N["post_R"] - PLATE_R, yaw=np.degrees(o["stage4"]["play_t"] / 0.0698))
    o["station"] = dict(calm=0.001, turbulent=0.014)
    o["margin_calm"] = o["offset_alone"] / 0.001; o["margin_turb"] = o["offset_alone"] / 0.014
    # clearances of the parked hub inside the cup
    o["clear"] = dict(trunnion_corner_r=float(np.hypot(TRUN_R + TRUN_BR, TRUN_HL)), cup_to_follower=N["cup_r"] - FOLLOWER_R,
                      deck_to_pad=PAD_Z - N["deck_z"], deck_to_trunnion=(TRUN_Z - TRUN_BR) - N["deck_z"],
                      shank_below_trunnion=(TRUN_Z - TRUN_BR) - (-(TIP_STOW + STROKE_FULL) + AIR_L),
                      horn_to_trunnion_deg=45 - np.degrees(np.arctan(TRUN_HL / TRUN_R)) - np.degrees(np.arctan(0.5 * N["horn_tan"] / 0.0698)))
    o["clear"]["horn_to_trunnion"] = o["clear"]["horn_to_trunnion_deg"] * RAD * 0.070
    return o


# ====================================================================================================================
# 6. Electrical contacts
# ====================================================================================================================
def contact_numbers():
    o = {}
    V = (19.8, 22.2, 25.2)
    P_walk, P_hotel = 125.0, 40.0                         # W: first-pass walking power; octopus electronics + arms idle (est.)
    o["I_hotel"] = P_hotel / V[1]; o["I_walk"] = P_walk / V[0]; o["I_half_C"] = 5.0; o["I_1C"] = 10.0
    o["pin_rating"] = MILLMAX_9A; o["pins_per_pole"] = 2; o["derate"] = 0.7
    o["pole_rating"] = o["pins_per_pole"] * o["derate"] * MILLMAX_9A
    r_pin = 0.020                                         # ohm per spring pin contact (est.)
    r_loop = 2 * r_pin / o["pins_per_pole"]
    o["drop_walk"] = o["I_walk"] * r_loop; o["heat_walk"] = o["I_walk"] ** 2 * r_loop
    o["equalise"] = 3.0 / (0.019 + r_loop + 0.010)        # two packs 3 V apart tied directly through the pins
    o["wipe"] = 0.002 * np.tan(20 * RAD)                  # pins leaned 20 deg, 2 mm stroke
    o["walk_min"] = (85.0, 170.0)                         # first pass: 85 min on the horse's two packs; with the octopus's two as well
    o["n_pins"] = 2 * o["pins_per_pole"] + 3
    o["margin_walk"] = o["pole_rating"] / o["I_walk"]
    return o


# ====================================================================================================================
# 7. Articulation
# ====================================================================================================================
ARM_REACH = 0.450 + 0.080                                  # arm about 450 mm plus hand (80 est.)
ROOT_LOCAL = np.array([PLATE_R * np.cos(22.5 * RAD), PLATE_R * np.sin(22.5 * RAD), 0.020])   # front-left arm root in the octopus frame
TARGETS = {"ground 200 ahead of the front feet": np.array([0.200, 0.100, 0.0]),
           "ground beside a front foot": np.array([0.0, 0.260, 0.0])}


def pitch_about(p, pivot_x, pivot_z, deg):
    b = deg * RAD; dx, dz = p[0] - pivot_x, p[2] - pivot_z
    return np.array([pivot_x + dx * np.cos(b) + dz * np.sin(b), p[1], pivot_z - dx * np.sin(b) + dz * np.cos(b)])


def tip_side(zc):
    return np.degrees(np.arctan(Y_FOOT / zc))


def artic_numbers():
    o = {}
    # holding torque about the neck pivot
    o["hold"] = {f"h{int(h * 1e3)}": {f"{a}deg": W * h * np.sin(a * RAD) + ARM_WORK for a in (10, 20, 30)} for h in (0.060, 0.105, 0.150)}
    o["hit3g"] = {f"h{int(h * 1e3)}": 3 * W * h for h in (0.060, 0.105, 0.150)}
    I = OCTO_M * 0.105 ** 2 + 0.25                           # about the pivot, kg m2 (est.)
    o["move_extra"] = I * (60 * RAD / 0.3)                   # reach 60 deg/s in 0.3 s
    T30 = o["hold"]["h150"]["30deg"]; T3g = o["hit3g"]["h150"]
    lever = 0.110
    lam = lambda lead: np.arctan(lead / (np.pi * 0.007))
    scr = lambda F, lead, mu=0.2: F * 0.0035 * np.tan(lam(lead) + np.arctan(mu))
    rpm = 60.0 / (STS3215["s60"] * 6)
    o["strut"] = dict(lever=lever, F_hold=T30 / lever, F_hit=T3g / lever, stroke30=2 * lever * np.sin(15 * RAD),
                      t8x2=dict(lead_deg=np.degrees(lam(0.002)), locks=bool(lam(0.002) < np.arctan(0.2)), T=scr(T30 / lever, 0.002),
                                speed=rpm / 60 * 0.002, deg_s=np.degrees(rpm / 60 * 0.002 / lever)),
                      t8x8=dict(lead_deg=np.degrees(lam(0.008)), locks=bool(lam(0.008) < np.arctan(0.2)), T=scr(T30 / lever, 0.008),
                                speed=rpm / 60 * 0.008, deg_s=np.degrees(rpm / 60 * 0.008 / lever)),
                      l16=dict(force=L16_150["force"], backdrive=L16_150["backdrive"], deg_s=np.degrees(L16_150["speed"] / lever),
                               ok_hold=bool(L16_150["backdrive"] >= T30 / lever), ok_hit=bool(L16_150["backdrive"] >= T3g / lever)))
    o["can"] = dict(cyber_ratio_hold=T30 / CYBERGEAR["rated"], cyber_ratio_hit=T3g / CYBERGEAR["peak"],
                    ak70_ratio_hold=T30 / AK70["rated"], ak70_ratio_hit=T3g / AK70["peak"],
                    cyber_deg_s_6to1=CYBERGEAR["rpm"] * 6 / 6.0, ak70_deg_s_3to1=AK70["rpm"] * 6 / 3.0)
    # tail swing of the sheaths below a pivot placed d_p under the plate
    tail = lambda d_p: -N["sheath_bot"] - d_p
    o["tail"] = {f"pivot{int(d * 1e3)}": dict(tail=tail(d), swing20=tail(d) * np.sin(20 * RAD), swing30=tail(d) * np.sin(30 * RAD),
                                              com_h=COM_LOW + d) for d in (0.060, 0.090)}
    o["tail_slot"] = 2 * 0.071 + 2 * o["tail"]["pivot60"]["swing20"]
    # cost: mass and height -> sideways tip angle
    def tipcost(m_add, z_add, dh):
        zc = (CENTAUR_M * CENTAUR_ZC + OCTO_M * dh + m_add * z_add) / (CENTAUR_M + m_add)
        return dict(m_add=m_add, dh=dh, zc=zc, tip=tip_side(zc), d_tip=tip_side(zc) - tip_side(CENTAUR_ZC))
    o["cost"] = {"fixed": tipcost(0.0, 0.45, 0.0),
                 "pitch: bow hinge, 1 screw strut": tipcost(0.35, 0.43, 0.0),
                 "pitch + roll: gimbal, 2 screw struts": tipcost(0.90, 0.45, 0.045),
                 "pitch + roll: gimbal, 2 x AK70-10 3:1": tipcost(2 * AK70["m"] + 0.60, 0.45, 0.060),
                 "pitch + yaw: bow hinge + turntable": tipcost(0.80, 0.45, 0.030),
                 "fixed, plate 86 lower (keel or dock stroke)": tipcost(0.0, 0.45, -0.086)}
    # reach of a hand to the ground
    base = np.array([X_NECK, 0.0, Z_PLATE]); root0 = base + ROOT_LOCAL
    hip_low = 0.45 * 0.380; hip_std = 0.361
    bow = np.degrees(np.arctan((hip_std - hip_low) / L_HIP))
    roots = {
        "fixed neck, standing": root0,
        "neck pitch 30 (pivot 60 under the plate)": pitch_about(root0, X_NECK, Z_PLATE - 0.060, 30),
        "neck bow hinge 30 (hinge at the body top, front)": pitch_about(root0, -0.040, BODY_TOP, 30),
        "plate 86 lower (keel or dock stroke)": root0 - [0, 0, 0.086],
        "legs: play bow (front hips to 45 %)": pitch_about(root0, -L_HIP, hip_std, bow),
        "legs: crouch on all four (45 %)": root0 - [0, 0, hip_std - hip_low],
        "legs: lie down on the belly": root0 - [0, 0, BODY_BOT],
    }
    o["reach"] = {k: dict(root_z=float(r[2]), **{t: float(ARM_REACH - np.linalg.norm(r - p)) for t, p in TARGETS.items()}) for k, r in roots.items()}
    o["leg_pose"] = dict(pitch=bow, roll=np.degrees(np.arctan((0.97 * 0.380 - hip_low) / (2 * Y_FOOT))), height=0.97 * 0.380 - hip_low,
                         knee_hold=11.0, knee_rated=CYBERGEAR["rated"] * 2 * 0.95, knee_motor=11.0 / (2 * 0.95))
    com_shift = 0.120 * np.sin(30 * RAD)
    o["com_shift"] = dict(octo=com_shift, centaur=com_shift * OCTO_M / CENTAUR_M, share_pts=100 * com_shift * OCTO_M / CENTAUR_M / L_HIP)
    bh = pitch_about(base + [0, 0, COM_LOW], -0.040, BODY_TOP, 30) - (base + [0, 0, COM_LOW])
    o["bow_hinge"] = dict(com_fwd=float(bh[0]), com_up=float(bh[2]), centaur_fwd=float(bh[0]) * OCTO_M / CENTAUR_M,
                          front_share=62.2 + 100 * float(bh[0]) * OCTO_M / CENTAUR_M / L_HIP,
                          close_moment=W * 0.070)
    o["yaw"] = dict(sweep_d=2 * (BAR_R + 0.5 * SHANK_RAD + N["sheath_clr"] + N["sheath_wall"]) * 1.0, body_w=BODY_W,
                    motor_Kt=60 / (2 * np.pi * 170), motor_T20A=20 * 60 / (2 * np.pi * 170))
    return o


# ====================================================================================================================
# 8. Structure, mass, print layout, bill of materials
# ====================================================================================================================
PRINT = [   # part, qty, material, bounding box mm, orientation, mass each g (est.)
    ("Crown ring (collar, cup wall, pad seats)", 1, "PA-CF", "236 x 236 x 33", "seat face up, flat on the bed", 105),
    ("Throat (deck, 4 funnels, upper sheaths, horn guides, wedge channels)", 1, "PA-CF", "192 x 192 x 89", "deck down on the bed, sheaths vertical", 215),
    ("Sheath block (lower sheaths, bolt bores, cassette bay, body flange)", 1, "PA-CF", "150 x 150 x 104", "sheaths vertical", 165),
    ("Draw horn", 4, "PA-CF", "34 x 8.4 x 95", "flat on the 34 face (layers along the pull)", 19),
    ("Wedge bar", 4, "CF resin", "46 x 10 x 7", "flat", 3),
    ("Bar bolt (slider + pressed dia 4 x 20 dowel)", 4, "CF resin + steel", "30 x 10 x 8", "flat", 5),
    ("Cam disc", 2, "PA-CF", "92 x 92 x 5", "flat", 15),
    ("Rim post", 4, "PA-CF", "32 x 14 x 48", "on its side", 6),
    ("Seat pad", 8, "TPU 95A", "34 x 12 x 3", "flat", 1.5),
    ("Belly cap with key handle", 1, "PETG", "120 x 120 x 20", "flat", 28),
    ("Withers cap (storage, rain)", 1, "TPU 95A", "236 x 236 x 30", "upside down", 60),
]
BOM = [     # item, qty, spec / source, mass each g, USD each (est. unless noted)
    ("Feetech STS3215 servo (key shaft)", 1, "0.98 / 2.94 N m, 12 V, 45.2 x 24.7 x 35", 55, 20),
    ("GT2 pulleys 20T + 40T (bore 8), closed belt 6 mm", 1, "2:1 to the key shaft; belt length from CAD", 14, 8),
    ("Key shaft: carbon tube 8 x 6 x 200", 1, "stock tube, cams pinned with M3", 8, 4),
    ("688ZZ bearing 8 x 16 x 5", 2, "key shaft", 4, 1.5),
    ("Dowel pin dia 4 x 20, hardened (ISO 8734)", 4, "bolt noses", 2, 0.3),
    ("Compression spring 0.5 x 6 OD x 35, 0.31 N/mm", 4, "bar bolts (catalogue part to pick)", 0.5, 0.5),
    ("Compression spring 0.7 x 7 OD x 33, 0.70 N/mm", 4, "wedge bars (catalogue part to pick)", 1, 0.5),
    ("Hall switch US5881LUA", 8, "Adafruit 158, 3.5 to 24 V, open collector", 0.1, 2),
    ("Magnet dia 3 x 2 N35", 8, "one per bolt and wedge", 0.1, 0.3),
    ("Lever micro switch", 2, "seat confirm, opposite sides", 2, 1.5),
    ("Mill-Max 08xx rugged spring pin, 9 A", 4, "power, 2 per pole (part number from the PR 617 sheet)", 1, 4),
    ("Signal spring pins", 3, "CAN H, CAN L, heading ID", 0.3, 1),
    ("M3 x 8 shoulder / cap screws (cam followers)", 8, "", 0.6, 0.2),
    ("M4 x 12 + heat-set inserts", 16, "crown to throat, throat to sheath block", 2.2, 0.3),
    ("M5 x 16 + inserts (body flange)", 8, "neck to the horse body", 4, 0.4),
    ("Wire, connector, conformal coat", 1, "", 20, 5),
]


def structure_numbers(loads):
    o = {}
    o["print_mass"] = sum(q * m for _, q, _, _, _, m in PRINT)
    o["print_mass_no_cap"] = o["print_mass"] - 60
    o["bom_mass"] = sum(q * m for _, q, _, m, _ in BOM)
    o["mass"] = (o["print_mass_no_cap"] + o["bom_mass"]) * 1e-3
    o["usd"] = sum(q * u for _, q, _, _, u in BOM)
    o["first_pass_allowance"] = 0.35
    a_pad = collar_pads()[1]
    o["pad_area_total"] = N["n_pad"] * a_pad
    o["p_static"] = W / o["pad_area_total"]; o["p_cinched"] = (W + 4 * P_HORN) / o["pad_area_total"]
    o["pad_force_worst"] = loads["D"]["cases"]["3 g tip-over, arms high"]["p"] * a_pad      # hardest-loaded pad in the worst case
    o["wall_stress_one_pad"] = o["pad_force_worst"] / (0.002 * 0.033)                         # 2 mm wall under a 33 mm pad arc
    o["post_shear_3g"] = 3 * W / 2 / (PLATE_T * 0.030)                    # two posts, plate edge 6 x 30 mm each
    o["sheath_top"] = [float(v[0]) for v in sheath(np.array([N["funnel_d"]]))]
    o["sheath_eye"] = [float(v[0]) for v in sheath(np.array([N["deck_z"] - (-0.163)]))]
    o["sheath_bottom"] = [float(v[0]) for v in sheath(np.array([N["deck_z"] + 0.224]))]
    o["buried"] = N["deck_z"] + TIP_STOW + STROKE_FULL
    o["neck_above_body"] = (Z_PLATE - BODY_TOP)
    o["sheath_y_max"] = BAR_R * np.sin(45 * RAD) + (0.5 * (SHANK_TAN + 2 * 0.0008) + 0.002 + 0.5 * (SHANK_RAD + 2 * 0.0008) + 0.002) / np.sqrt(2)
    o["latch_below_body_top"] = (Z_PLATE - 0.163) - BODY_TOP
    wr, wt = sheath(np.array([N["deck_z"] + (Z_PLATE - BODY_TOP)]))
    o["sheath_y_max_in_body"] = BAR_R * np.sin(45 * RAD) + (0.5 * float(wt[0]) + 0.002 + 0.5 * float(wr[0]) + 0.002) / np.sqrt(2)
    return o


def numbers():
    S = dict(loads=neck_loads(), latch=latch_numbers(), capture=capture_numbers(), contacts=contact_numbers(), artic=artic_numbers())
    S["struct"] = structure_numbers(S["loads"])
    S["blade"] = {f"s{int(s * 1e3)}": dict(zip(("chord", "t", "pitch", "env", "tan"), [float(v) for v in blade(s)])) for s in (0.0, 0.061, 0.104, 0.173)}
    S["guest_check"] = dict(env_at_82=float(blade(0.082)[3]), clear_total=GUEST["r1"] - GUEST["r0"] - float(blade(0.082)[3]),
                            env_at_82_pitch9=float(blade(0.082, 9.0)[3]))
    S["motor"] = MOTOR
    return S


def report(S):
    L = S["loads"]
    print("LOADS  (worst over the direction of the push; forces N, moments N m)")
    for n in "ABCD":
        o = L[n]
        print(f" {n}: seat r {o['seat_r']*1e3:.1f} mm, preload {o['preload']:.0f} N, rocking starts at {o['rock_start']:.1f} N m, tips about the edge at "
              f"{o['tip_edge']:.1f} N m, yaw friction {o['yaw_friction']:.1f} N m, shear friction {o['shear_friction']:.0f} N")
        for c, r in o["cases"].items():
            print(f"     {c:32s} M {r['M']:5.1f}  bar tie {r['tie']:6.1f}  guest/horn tie {r['tie_guest']:6.1f}  motor axial {r['m_ax']:6.1f} "
                  f"moment {r['m_mom']:5.2f} (shaft {r['shaft_sigma']/1e6:5.0f} MPa)  pad {r['p']/1e6:5.2f} MPa  gap {r['gap']*1e3:5.2f} mm  tilt {r['tilt']:5.2f} deg"
                  f"  motor {'ok' if r['ok_motor'] else 'OVER'}")
    print(f" motor allowables: axial {MOTOR['axial_allow']:.0f} N, moment {MOTOR['M_shaft']:.1f} N m (shaft), {MOTOR['M_bearing']:.1f} N m (bearings); lift pull {L['lift_pull']:.1f} N")
    la = S["latch"]
    print("LATCH")
    print(f" eyelet z {la['eye_z']*1e3:.0f}, guest pin z {la['guest_pin_z']*1e3:+.0f}, blade at eyelet {la['blade_at_eye']}")
    print(f" bolt window +-{la['bolt_window']*1e3:.2f} mm (6 mm pin: +-{la['pin6_window']*1e3:.2f}); stack worst {la['stack_worst']:.2f} rss {la['stack_rss']:.2f} mm")
    print(f" bolt spring {la['bolt_spring']}")
    print(f" bolt {la['bolt']}")
    print(f" ramp alternative total {la['ramp']}; elevator {la['elevator_push']}; octopus pins over horns {la['octo_pin_ramp']:.0f} N")
    print(f" cinch {json.dumps(la['cinch'], default=float)}")
    print(f" key {json.dumps(la['key'], default=float)}")
    print(f" horn {json.dumps(la['horn'], default=float)}")
    print(f" hall {json.dumps(la['hall'], default=float)}")
    ca = S["capture"]
    print("CAPTURE")
    for k in ("stage1", "offset_alone", "yaw_alone", "tilt_alone", "combo", "stage3a", "stage3b", "stage4", "stage5", "final", "margin_calm", "margin_turb",
              "clear", "play_r_h60_pitch9", "tol"):
        print(f"  {k}: {json.dumps(ca[k], default=float)}")
    print("CONTACTS", json.dumps(S["contacts"], default=float))
    ar = S["artic"]
    print("ARTICULATION")
    for k, v in ar.items():
        print(f"  {k}: {json.dumps(v, default=float)}")
    print("STRUCTURE", json.dumps(S["struct"], default=float))
    print("BLADE", json.dumps(S["blade"], default=float)); print("GUEST CHECK", S["guest_check"])



# ====================================================================================================================
# 9. Drawing helpers
# ====================================================================================================================
LIGHT = "#cdd8e6"          # printed neck body in the sections
RED, GRN, YEL, DRK, ORG = C["latch"], C["spring"], C["tpu"], C["act"], C["octo"]
FS = 11


def X(T, v):
    return T[1] + T[0] @ np.asarray(v, float)


def tcyl(sc, T, a, b, r, fc, alpha=1.0, n=18):
    sc.cyl(X(T, a), X(T, b), r, fc, alpha, n=n)


def tbox(sc, T, c, size, az=0.0, fc="#888888", alpha=1.0):
    sc.box(X(T, c), size, T[0] @ sk3d.rot("z", az), fc, alpha, sub=1)


def tring(sc, T, r0, r1, z0, z1, fc, alpha=1.0, n=24, a0=0.0, a1=360.0):
    th = np.radians(np.linspace(a0, a1, n + 1))
    P = lambda r, t, z: X(T, (r * np.cos(t), r * np.sin(t), z))
    for i in range(n):
        t0, t1 = th[i], th[i + 1]
        for q in ([P(r1, t0, z0), P(r1, t1, z0), P(r1, t1, z1), P(r1, t0, z1)], [P(r0, t0, z0), P(r0, t1, z0), P(r0, t1, z1), P(r0, t0, z1)],
                  [P(r0, t0, z1), P(r1, t0, z1), P(r1, t1, z1), P(r0, t1, z1)], [P(r0, t0, z0), P(r1, t0, z0), P(r1, t1, z0), P(r0, t1, z0)]):
            sc.poly(q, fc, alpha, ec=(0, 0, 0, 0))


def tdome(sc, T, z0, a, cz, fc, alpha=1.0, n=8):
    ph = np.linspace(0, np.pi / 2, n + 1); th = np.linspace(0, 2 * np.pi, 2 * n + 1)
    P = lambda p_, t: X(T, (a * np.cos(p_) * np.cos(t), a * np.cos(p_) * np.sin(t), z0 + cz * np.sin(p_)))
    for i in range(n):
        for j in range(2 * n):
            sc.poly([P(ph[i], th[j]), P(ph[i], th[j + 1]), P(ph[i + 1], th[j + 1]), P(ph[i + 1], th[j])], fc, alpha, ec=(0, 0, 0, 0))


def octo(sc, T, bars=None, arms="none", alpha=1.0):
    """Cephalo-1 stand-in (copy of sk3d.Scene.octopus) in a local frame T = (R, p): origin = plate underside centre,
    +x = centaur front, bars at 45 deg + 90 k, arm roots at 22.5 + 45 i."""
    Z = np.array([0, 0, 1.0])
    tcyl(sc, T, (0, 0, 0), (0, 0, 0.006), 0.125, C["frame"], alpha, n=28)
    tdome(sc, T, 0.006, 0.125, 0.150, C["octo"], alpha)
    tcyl(sc, T, (0, 0, 0.100), (0, 0, 0.224), 0.090, C["octo2"], alpha, n=24)
    tcyl(sc, T, (0, 0, -0.034), (0, 0, -0.003), 0.057, C["act"], alpha, n=20)
    for k in range(4):
        a = (45 + 90 * k) * RAD; er = np.array([np.cos(a), np.sin(a), 0]); et = np.array([-np.sin(a), np.cos(a), 0])
        tcyl(sc, T, 0.070 * er - 0.016 * Z - 0.026 * et, 0.070 * er - 0.016 * Z + 0.026 * et, 0.014, C["act"], alpha, n=10)
        if bars is not None:
            tip = -(0.030 + bars); L = min(0.222, -tip)
            tbox(sc, T, 0.070 * er + Z * (tip + 0.5 * L), (0.013, 0.037, L), 45 + 90 * k, C["bar"], alpha)
    if arms == "none":
        return
    for i in range(8):
        a = (22.5 + 45 * i) * RAD; er = np.array([np.cos(a), np.sin(a), 0]); root = 0.125 * er + 0.020 * Z
        if arms == "centaur" and i in (0, 7):
            side = np.array([0, 1.0 if i == 0 else -1.0, 0]); f = np.array([1.0, 0, 0])
            pts = [root, root + 0.16 * er + 0.02 * Z, 0.33 * f + 0.14 * side - 0.03 * Z, 0.47 * f + 0.10 * side - 0.12 * Z]
            sc.tube([X(T, q) for q in pts], 0.016, C["octo2"], alpha); sc.sphere(X(T, pts[-1]), 0.03, C["tpu"], alpha, n=5)
        else:
            pts = [root, root + 0.15 * er + 0.03 * Z, root + 0.24 * er + 0.15 * Z, root + 0.24 * er + 0.28 * Z]
            sc.tube([X(T, q) for q in pts], 0.016, C["octo2"], alpha)
            sc.disc(X(T, pts[-1] + 0.012 * Z), 0.095, T[0] @ Z, C["octo"], 0.25 * alpha)


def cartridge(sc, T, horns=True, cut=(10.0, 230.0), posts=True, alpha=1.0):
    """The neck receiver in the octopus frame: cup, deck, four sheaths, four horns."""
    dz = N["deck_z"]
    tring(sc, T, N["cup_r"], N["collar_r"], dz, -0.003, C["frame"], alpha, a0=cut[0], a1=cut[1])
    for i in range(8):
        if cut[0] <= (45 * i) % 360 <= cut[1]:
            tring(sc, T, N["pad_r0"], N["pad_r1"], -0.003, 0.0, YEL, alpha, n=3, a0=45 * i - 9, a1=45 * i + 9)
    tcyl(sc, T, (0, 0, dz - 0.004), (0, 0, dz), N["cup_r"], "#aebccc", alpha, n=28)
    tcyl(sc, T, (0, 0, -0.124), (0, 0, dz - 0.004), 0.050, C["horse"], alpha, n=20)
    for k in range(4):
        a = (45 + 90 * k) * RAD; er = np.array([np.cos(a), np.sin(a), 0])
        tbox(sc, T, 0.070 * er + np.array([0, 0, 0.5 * (dz + N["sheath_bot"])]), (0.018, 0.042, dz - N["sheath_bot"]), 45 + 90 * k, C["frame"], alpha)
        tbox(sc, T, 0.070 * er + np.array([0, 0, dz + 0.0008]), (0.030, 0.056, 0.0012), 45 + 90 * k, C["bar"], alpha)
        if horns:
            a = 90 * k * RAD; eh = np.array([np.cos(a), np.sin(a), 0])
            tbox(sc, T, 0.0698 * eh + np.array([0, 0, 0.5 * (dz + N["horn_tip_z"])]), (0.0084, 0.034, N["horn_tip_z"] - dz), 90 * k, RED, alpha)
            if posts:
                tbox(sc, T, 0.1285 * eh + np.array([0, 0, -0.006]), (0.006, 0.030, 0.036), 90 * k, C["frame"], alpha)


def horse(sc, legs=True, pitch=0.0):
    sc.box((-0.22, 0, 0.36), (0.56, 0.15, 0.10), fc=C["horse"])
    if legs:
        for x in (0.0, -0.44):
            for s_ in (1, -1):
                hip = np.array([x, s_ * 0.14, 0.361]); foot = np.array([x, s_ * 0.17, 0.02])
                knee = np.array([x + 0.06 * (1 if x == 0 else -1), s_ * 0.155, 0.19])
                sc.cyl(hip - [0, 0.02 * s_, 0], hip + [0, 0.02 * s_, 0], 0.04, C["act"])
                sc.tube([hip, knee, foot], 0.014, C["horse"]); sc.sphere(foot, 0.022, C["tpu"])


# ---------------------------------------------------------------- 2D half sections (mm)
def _rect(ax, r0, r1, z0, z1, fc, ec="k", lw=0.6, z=3, side=1, alpha=1.0):
    x0, x1 = (r0, r1) if side > 0 else (-r1, -r0)
    ax.add_patch(Rectangle((x0, z0), x1 - x0, z1 - z0, fc=fc, ec=ec, lw=lw, zorder=z, alpha=alpha))


def _poly(ax, pts, fc, ec="k", lw=0.6, z=3, side=1):
    ax.add_patch(Polygon([(side * r, zz) for r, zz in pts], closed=True, fc=fc, ec=ec, lw=lw, zorder=z))


def _spring(ax, r0, r1, zc, h, side=1, n=6):
    rr = np.linspace(r0, r1, 2 * n + 1); zz = zc + 0.5 * h * np.array([0] + [1, -1] * n)[: 2 * n + 1]
    ax.plot(side * rr, zz, color=GRN, lw=1.4, zorder=6)


def _lab(ax, xy, txt, xytext, color="k", fs=FS, ha="center"):
    ax.annotate(txt, xy=xy, xytext=xytext, fontsize=fs, color=color, ha=ha, va="center", zorder=20,
                arrowprops=dict(arrowstyle="-", lw=0.7, color=color, shrinkA=1, shrinkB=1),
                bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.85))


def _dim(ax, p0, p1, txt, off=(0, 0), fs=FS, color="#333333", rot=0):
    ax.annotate("", xy=p0, xytext=p1, arrowprops=dict(arrowstyle="<->", lw=0.9, color=color), zorder=18)
    ax.text(0.5 * (p0[0] + p1[0]) + off[0], 0.5 * (p0[1] + p1[1]) + off[1], txt, fontsize=fs, color=color, ha="center", va="center",
            rotation=rot, zorder=19, bbox=dict(boxstyle="round,pad=0.1", fc="white", ec="none", alpha=0.9))


def bar_outline(tip):
    ss = np.linspace(0, AIR_L, 24); env = bar_env(ss)[0] * 1e3
    L = [(70 - e / 2, tip + s * 1e3) for s, e in zip(ss, env)]; Rr = [(70 + e / 2, tip + s * 1e3) for s, e in zip(ss, env)][::-1]
    top = tip + 222.0; sh = tip + 173.0
    return L + [(63.5, sh), (63.5, top), (76.5, top), (76.5, sh)] + Rr


def section(ax, opt, labels=True, zlim=(-245, 45), xlim=(-140, 150)):
    """Left half (-r): the plane 45 deg from the bars (octopus guest socket).  Right half (+r): through a bar."""
    stroke = 108.0 if opt == "A" else 194.0
    tip = -(30.0 + stroke); deck = N["deck_z"] * 1e3
    # ---- octopus
    for side, holes in ((1, (63.5, 76.5)), (-1, (65.0, 74.6))):
        _rect(ax, 0, holes[0], 0, 6, C["frame"], side=side); _rect(ax, holes[1], 125, 0, 6, C["frame"], side=side)
    zz = np.linspace(6, zlim[1], 20); rr = 125 * np.sqrt(np.clip(1 - ((zz - 6) / 150.0) ** 2, 0, 1))
    for side in (1, -1):
        ax.plot(side * rr, zz, color=ORG, lw=2.0, zorder=4)
    _rect(ax, -57, 57, -30, 0, DRK); _rect(ax, -47.5, 47.5, -34, -30, YEL)
    ax.add_patch(Circle((70, -16), 14, fc="#5b6068", ec="k", lw=0.6, zorder=4))
    for r in (-65.0, -74.6):                                             # guest socket walls up into the dome
        ax.plot([r, r], [6, min(82, zlim[1])], color=ORG, lw=1.0, zorder=4)
    _poly(ax, [(r, min(z, zlim[1])) for r, z in bar_outline(tip)], C["bar"], z=7)
    ax.add_patch(Circle((70, tip + 61), 2.6, fc="white", ec="k", lw=0.5, zorder=8))
    # ---- neck
    if opt == "A":
        blk = [(0, -68), (95, -68), (95, -160), (0, -160)]
        for side in (1, -1):
            _poly(ax, blk, LIGHT, side=side); _rect(ax, 0, 47.5, -68, -40, LIGHT, side=side); _rect(ax, 0, 47.5, -40, -34, YEL, side=side)
        _rect(ax, 65.0, 74.6, -150, -68, "white", z=5); _rect(ax, -74.6, -65.0, -150, -68, "white", z=5, side=1)
        _rect(ax, 68.6, 92, -80, -74, RED, z=9)
        _dim(ax, (-88, -34), (-88, -68), "68 open", off=(-30, 0))
        if labels:
            _lab(ax, (30, -37), "pad seat r 47.5", (-70, -100)); _lab(ax, (85, -77), "pin, 43 down", (20, -136))
            _lab(ax, (70, -120), "socket 82 deep", (95, -185))
    else:
        body = [(0, deck), (96, deck), (96, deck - 4), (86, deck - 12), (86, -124), (92, -124), (92, -130), (82, -130), (82, -228), (0, -228)]
        for side in (1, -1):
            _poly(ax, body, LIGHT, side=side); _rect(ax, 96, 118, deck, -3, C["frame"], side=side); _rect(ax, 100, 112, -3, 0, YEL, side=side)
        dd = np.linspace(0, deck - N["sheath_bot"] * 1e3, 50) * 1e-3; wr = sheath(dd)[0] * 1e3
        cav = [(70 - w / 2, deck - d * 1e3) for d, w in zip(dd, wr)] + [(70 + w / 2, deck - d * 1e3) for d, w in zip(dd, wr)][::-1]
        _poly(ax, cav, "white", z=5)
        nose = 2.0 if opt == "D" else 3.0
        _rect(ax, 38, 62, -167, -159, RED, z=9); _rect(ax, 62, 72.4, -163 - nose, -163 + nose, RED, z=9); _spring(ax, 20, 38, -163, 6)
        _rect(ax, -43, 43, -173, -169, "#6f7780", z=6)
        for side in (1, -1):
            ax.plot([side * 92, side * xlim[1]], [-124, -124], color=C["horse"], lw=1.2, ls="--", zorder=2)
        if opt == "C":
            _poly(ax, [(65.6, -150), (74.0, -150), (74.0, 55), (71.5, 70), (68.1, 70), (65.6, 55)], RED, side=-1, z=7)
            ax.add_patch(Circle((-69.8, 9), 2.6, fc="white", ec="k", lw=0.5, zorder=8))
            _rect(ax, 68.6, 92, 6, 12, C["octo2"], side=-1, z=9)
        if opt == "D":
            tz = N["horn_tip_z"] * 1e3
            _poly(ax, [(65.6, -70), (74.0, -70), (74.0, tz - 10), (71.3, tz), (68.3, tz), (65.6, tz - 10)], RED, side=-1, z=7)
            _rect(ax, 66.4, 73.2, 5.5, 12.5, "white", side=-1, z=8)
            _rect(ax, 68.6, 92, 6, 12, C["octo2"], side=-1, z=9)
            _poly(ax, [(38, -42.0), (82, -42.0), (82, -49.0), (38, -55.0)], GRN, side=-1, z=9)
            _spring(ax, 14, 38, -48.0, 6, side=-1)
            _rect(ax, -46, 46, -63, -58, "#6f7780", z=6); _rect(ax, -4, 4, -236, -42, "#9aa7b4", z=5)
            _rect(ax, 125.4, 131.4, -12, 12, C["frame"], side=-1); _rect(ax, 113, 123, -3, 0, C["pack"], side=1, z=6)
        if labels:
            _lab(ax, (107, -20), "collar", (132, -55)); _lab(ax, (50, -163), "bolt" if opt == "D" else "pin", (28, -200))
            if opt == "B":
                _lab(ax, (-50, -90), "no tie to\nthe body here", (-75, -175))
            if opt == "C":
                _lab(ax, (-69.8, -100), "horse bar\nrises 104", (-112, -180), color=RED); _lab(ax, (-85, 9), "octopus pin", (-100, 30))
            if opt == "D":
                _lab(ax, (-69.8, -20), "draw horn", (-118, -85), color=RED); _lab(ax, (-60, -50), "wedge 8°", (-100, -150), color=GRN)
                _lab(ax, (-85, 9), "octopus pin", (-100, 30))
    _dim(ax, (138, -30), (138, tip), f"{stroke:.0f} stroke", rot=90, off=(-9, 0))
    ax.plot([0, 0], [zlim[0], zlim[1]], color="k", lw=0.5, ls="-.", zorder=1)
    ax.set_xlim(*xlim); ax.set_ylim(*zlim); ax.set_aspect("equal"); ax.axis("off")


# ====================================================================================================================
# 10. Sheets
# ====================================================================================================================
def sheet1(S):
    L = S["loads"]
    fig = sk3d.figure(16, 9, "Neck 1: the receiver. Four ways for the bars to enter the horse")
    names = {"A": "A  dummy belly (108 stroke)", "B": "B  deep collar (194 stroke)", "C": "C  B + powered horse bars", "D": "D  B + draw horns (pick)"}
    c3 = lambda n, k: L[n]["cases"]["3 g tip-over, arms low"][k]
    notes = {
        "A": [f"Seat: hub pad r 47.5. Rocks at {L['A']['rock_start']:.1f} N m",
              f"1 g stop: rotor shaft {L['A']['cases']['hard stop, 1 g']['shaft_sigma']/1e6:.0f} MPa (limit 400)",
              f"3 g: {c3('A','tie_guest'):.0f} N on the elevator belts", "Octopus change: none.  Rejected"],
        "B": [f"Seat: collar r 106. Rocks at {L['B']['rock_start']:.1f} N m",
              f"3 g: bar tie {c3('B','tie'):.0f} N, rotor shaft {c3('B','m_mom'):.1f} N m",
              f"(shaft limit {MOTOR['M_shaft']:.1f} N m).  Yaw: friction {L['B']['yaw_friction']:.0f} N m", "Octopus change: none"],
        "C": [f"8 ties.  3 g: {c3('C','tie'):.0f} N, shaft {c3('C','m_mom'):.1f} N m",
              "Body keyed in yaw by the horse bars", "Costs a second elevator in the neck", "Octopus change: none"],
        "D": [f"Horns hold the body.  Preload {L['D']['preload']:.0f} N",
              f"3 g: horn {c3('D','tie_guest'):.0f} N, rotor shaft {c3('D','m_mom'):.0f} N m",
              f"Rocks at {L['D']['rock_start']:.1f} N m.  Yaw {L['D']['yaw_friction']:.0f} N m + keys", "Octopus change: none"],
    }
    for i, n in enumerate("ABCD"):
        x0 = 0.004 + 0.249 * i
        fig.text(x0 + 0.008, 0.925, names[n], fontsize=13.5, fontweight="bold", color=RED if n == "D" else "k")
        sc = sk3d.Scene(fig, [x0, 0.545, 0.245, 0.375], elev=20, azim=-60)
        sc.box((0, 0, 0.36), (0.36, 0.15, 0.10), fc=C["horse"], alpha=0.45)
        if n == "A":
            zp = 0.508
            sc.cyl((0, 0, 0.41), (0, 0, 0.44), 0.095, C["frame"], n=28); sc.cyl((0, 0, 0.44), (0, 0, 0.468), 0.0475, C["frame"], n=24)
            sc.cyl((0, 0, 0.468), (0, 0, 0.474), 0.0475, YEL, n=24)
            for k in range(4):
                a = (45 + 90 * k) * RAD
                sc.box((0.070 * np.cos(a), 0.070 * np.sin(a), 0.4408), (0.0096, 0.036, 0.0012), sk3d.rot("z", 45 + 90 * k), C["bar"], sub=1)
        else:
            zp = Z_PLATE
            cartridge(sc, (np.eye(3), np.array([0, 0, zp])), horns=(n == "D"))
            if n == "C":
                for k in range(4):
                    a = 90 * k * RAD
                    sc.box((0.0698 * np.cos(a), 0.0698 * np.sin(a), zp + 0.5 * (N["deck_z"] + 0.070)), (0.0084, 0.030, 0.070 - N["deck_z"]),
                           sk3d.rot("z", 90 * k), RED, sub=1)
        lift = 0.150
        sc.octopus(base=(0, 0, zp + lift), yaw=45, bars=0.108 if n == "A" else 0.194, arms="none")
        sc.arrow((0.16, -0.10, zp + lift + 0.10), (0, 0, -0.10), text=None)
        sc.done((-0.20, -0.20, 0.30), (0.20, 0.20, 0.93))
        fig.text(x0 + 0.008, 0.538, "\n".join(notes[n]), fontsize=FS, va="top", linespacing=1.3)
        ax = fig.add_axes([x0, 0.005, 0.245, 0.415]); section(ax, n)
    fig.text(0.995, 0.972, "Top: octopus lifted 150 mm.  Bottom: left half between the bars, right half through a bar (mm).",
             fontsize=FS, ha="right", va="center", color="#444444")
    sk3d.save(fig, os.path.join(OUT, "neck_1_receivers.png"))



def sheet2(S):
    la = S["latch"]; ci = la["cinch"]; ky = la["key"]
    fig = sk3d.figure(16, 9, "Neck 2: latch, cinch and release. One key shaft, two cams, eight bolts")
    T = (np.eye(3), np.zeros(3)); Z = np.array([0, 0, 1.0])
    sc = sk3d.Scene(fig, [0.0, 0.17, 0.40, 0.77], elev=20, azim=-58)
    sc.disc((0, 0, 0.0), 0.125, Z, ORG, 0.13)
    for i in range(8):
        tring(sc, T, N["pad_r0"], N["pad_r1"], -0.003, 0.0, YEL, n=3, a0=45 * i - 9, a1=45 * i + 9)
    tcyl(sc, T, (0, 0, -0.236), (0, 0, -0.040), 0.004, "#b9c2cc")
    tcyl(sc, T, (0, 0, -0.063), (0, 0, -0.058), 0.046, C["pack"], n=28); tcyl(sc, T, (0, 0, -0.173), (0, 0, -0.168), 0.043, C["pack"], n=28)
    for k in range(4):
        a = 90 * k * RAD; e = np.array([np.cos(a), np.sin(a), 0])
        tbox(sc, T, 0.0698 * e - 0.0225 * Z, (0.0084, 0.034, 0.095), 90 * k, RED)
        tbox(sc, T, 0.060 * e - 0.052 * Z, (0.044, 0.010, 0.007), 90 * k, GRN)
        tcyl(sc, T, 0.014 * e - 0.052 * Z, 0.038 * e - 0.052 * Z, 0.003, GRN, 0.7, n=8)
        tcyl(sc, T, 0.0686 * e + 0.009 * Z, 0.094 * e + 0.009 * Z, 0.003, C["octo2"], n=8)
        a = (45 + 90 * k) * RAD; e = np.array([np.cos(a), np.sin(a), 0])
        tbox(sc, T, 0.070 * e - 0.129 * Z, (0.005, 0.030, 0.190), 45 + 90 * k, C["bar"])
        tbox(sc, T, 0.049 * e - 0.163 * Z, (0.024, 0.010, 0.008), 45 + 90 * k, RED)
        tcyl(sc, T, 0.061 * e - 0.163 * Z, 0.0724 * e - 0.163 * Z, 0.002, RED, n=8)
        tcyl(sc, T, 0.016 * e - 0.163 * Z, 0.037 * e - 0.163 * Z, 0.0025, GRN, 0.7, n=8)
    sc.box((0.030, -0.012, -0.115), (0.0247, 0.0452, 0.035), fc=DRK, sub=1)
    tcyl(sc, T, (0.030, 0, -0.096), (0.030, 0, -0.090), 0.0064, DRK); tcyl(sc, T, (0, 0, -0.096), (0, 0, -0.090), 0.0127, DRK)
    sc.tube([(0, 0.0127, -0.093), (0.030, 0.0064, -0.093), (0.030, -0.0064, -0.093), (0, -0.0127, -0.093), (-0.0127, 0, -0.093), (0, 0.0127, -0.093)],
            0.0012, C["belt"], balls=False)
    tcyl(sc, T, (-0.05, 0, -0.242), (0.05, 0, -0.242), 0.005, DRK)
    sc.done((-0.135, -0.135, -0.26), (0.135, 0.135, 0.04))
    leg = [(C["octo2"], "the octopus's own latch pins (its half of the lock)"), (RED, "4 draw horns (top) and 4 bar bolts (bottom)"),
           (GRN, "4 wedge bars, 8 deg, with their springs"), (C["pack"], "2 cam discs on the key shaft"),
           (C["bar"], "the octopus's bars, seated at the 194 stroke"), (DRK, "STS3215 with GT2 2:1, and the manual T-key below")]
    for i, (c_, t_) in enumerate(leg):
        fig.patches.append(Rectangle((0.012, 0.150 - 0.026 * i), 0.012, 0.016, transform=fig.transFigure, fc=c_, ec="k", lw=0.5))
        fig.text(0.030, 0.158 - 0.026 * i, t_, fontsize=FS, va="center")
    # ---- (a) cinch section
    ax = fig.add_axes([0.385, 0.49, 0.32, 0.42])
    ax.set_title("Cinch: each horn is drawn down by its own wedge", fontsize=13, fontweight="bold", loc="left")
    deck = N["deck_z"] * 1e3
    _poly(ax, [(0, deck), (96, deck), (96, deck - 4), (86, deck - 12), (86, -80), (0, -80)], LIGHT)
    _rect(ax, 96, 118, deck, -3, C["frame"]); _rect(ax, 100, 112, -3, 0, YEL)
    _rect(ax, 0, 65.0, 0, 6, C["frame"]); _rect(ax, 74.6, 125, 0, 6, C["frame"])
    for r in (65.0, 74.6):
        ax.plot([r, r], [6, 40], color=ORG, lw=1.2)
    _rect(ax, 0, 57, -30, 0, DRK); _rect(ax, 0, 47.5, -34, -30, YEL)
    tz = N["horn_tip_z"] * 1e3
    _poly(ax, [(65.6, -70), (74.0, -70), (74.0, tz - 10), (71.3, tz), (68.3, tz), (65.6, tz - 10)], RED, z=7)
    _rect(ax, 66.4, 73.2, 5.5, 12.5, "white", z=8); _rect(ax, 68.6, 96, 6, 12, C["octo2"], z=9)
    _poly(ax, [(38, -42.0), (82, -42.0), (82, -49.0), (38, -55.0)], GRN, z=9); _spring(ax, 12, 38, -48, 7)
    _rect(ax, 0, 46, -63, -58, C["pack"], z=6); _rect(ax, 39, 42, -58, -50, DRK, z=10); _rect(ax, 0, 4, -80, -40, "#b9c2cc", z=5)
    ax.annotate("", xy=(104, -46), xytext=(86, -46), arrowprops=dict(arrowstyle="->", lw=2, color=GRN), zorder=20)
    ax.annotate("", xy=(79, -75), xytext=(79, -58), arrowprops=dict(arrowstyle="->", lw=2, color=RED), zorder=20)
    _lab(ax, (88, 9), "octopus pin dia 6", (118, 28)); _lab(ax, (70, 20), "horn slot 8.2 x 7.0", (30, 30))
    _lab(ax, (60, -50), f"wedge 8°, spring {ci['F_spring']:.0f} N", (120, -62), color=GRN)
    _lab(ax, (70, -22), f"horn pulls {ci['mu0.15']['P_horn']:.0f} N", (120, -22), color=RED)
    _lab(ax, (106, -1.5), "TPU pad", (132, -8)); _lab(ax, (20, -60.5), "upper cam", (22, -72))
    ax.set_xlim(-2, 150); ax.set_ylim(-82, 42); ax.set_aspect("equal"); ax.axis("off")
    # ---- (b) bar bolt section
    ax = fig.add_axes([0.70, 0.49, 0.295, 0.42])
    ax.set_title("Bar bolt: dia 4 through the 6.2 eyelet", fontsize=13, fontweight="bold", loc="left")
    _rect(ax, 8, 98, -198, -132, LIGHT, ec="none")
    zz = np.linspace(-198, -132, 30); d = (deck - zz) * 1e-3; w = sheath(d)[0] * 1e3
    _poly(ax, [(70 - a_ / 2, z_) for a_, z_ in zip(w, zz)] + [(70 + a_ / 2, z_) for a_, z_ in zip(w, zz)][::-1], "white", z=4)
    env = bar_env((zz + 224.0) * 1e-3)[0] * 1e3
    _poly(ax, [(70 - a_ / 2, z_) for a_, z_ in zip(env, zz)] + [(70 + a_ / 2, z_) for a_, z_ in zip(env, zz)][::-1], C["bar"], z=6)
    _rect(ax, 67.6, 72.4, -166.1, -159.9, "white", ec="#b08d2a", lw=1.5, z=7)
    _rect(ax, 22, 62, -167.6, -158.4, "white", z=4); _rect(ax, 62, 66.2, -165.3, -160.7, "white", ec="none", z=5)
    _rect(ax, 36, 60, -167, -159, RED, z=8); _rect(ax, 60, 72.4, -165, -161, "#8d99a6", ec=RED, lw=1.2, z=9); _spring(ax, 22, 36, -163, 6)
    _rect(ax, 51, 55, -159, -157, C["pack"], z=9); _rect(ax, 50, 56, -155.5, -151.5, "#2e9e5b", z=9)
    _rect(ax, 38.5, 41.5, -172, -167, DRK, z=9); _rect(ax, 8, 43, -176, -172, C["pack"], z=6)
    _lab(ax, (53, -153.5), "Hall switch + magnet", (40, -140)); _lab(ax, (70, -180), "blade 4.0 thick", (88, -192))
    _lab(ax, (66, -163), f"window ±{la['bolt_window']*1e3:.1f} mm", (88, -147), color=RED)
    _lab(ax, (25, -174), "lower cam", (24, -188)); _dim(ax, (36, -169.5), (28.5, -169.5), "7.5", off=(-10, -1))
    ax.set_xlim(6, 100); ax.set_ylim(-199, -131); ax.set_aspect("equal"); ax.axis("off")
    # ---- (c) timing of the key shaft
    ax = fig.add_axes([0.43, 0.10, 0.25, 0.30])
    ang = np.array([0, N["cam1_deg"], N["cam1_deg"] + N["cam2_deg"]])
    ax.plot(ang, [0, N["wedge_stroke"] * 1e3, N["wedge_stroke"] * 1e3], color=GRN, lw=3, label="wedge bars")
    ax.plot(ang, [0, 0, N["bolt_stroke"] * 1e3], color=RED, lw=3, label="bar bolts")
    ax.set_xticks(ang); ax.set_xticklabels(["0°\nLOCKED", "45°\nun-cinched", "80°\nARMED / free"], fontsize=FS)
    ax.set_ylabel("pulled back, mm", fontsize=FS); ax.tick_params(labelsize=FS); ax.legend(fontsize=FS, loc="upper left", frameon=False)
    ax.set_title("Key shaft: 80° in %.1f s, no power at 0°" % ky["t_move"], fontsize=13, fontweight="bold", loc="left")
    ax.grid(alpha=0.3); ax.set_ylim(-0.5, 11.5)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    lines = [
        f"Wedge: {ci['F_spring']:.0f} N spring gives {ci['mu0.15']['P_horn']:.0f} N per horn",
        f"   = {ci['mu0.15']['P_total']:.0f} N preload ({ci['mu0.30']['P_total']:.0f} to {ci['mu0.10']['P_total']:.0f} N, friction 0.3 to 0.1)",
        "   8° is below twice the friction angle: it locks",
        f"Un-cinch {ky['T_uncinch']:.2f} N m, bolts {ky['T_bolts']:.2f} N m at the key",
        f"Servo gives {ky['shaft_rated']:.2f} N m rated: x{ky['margin_rated']:.1f}",
        f"Manual T-key: {ky['manual_T']:.1f} N m = {ky['manual_F']:.0f} N per hand",
        f"Bolt: eyelet takes {la['bolt']['eyelet_cap_d4']:.0f} N (est.); normal load 0 N",
        f"Hall: {la['hall']['B_home']*1e3:.0f} mT home, {la['hall']['B_short']*1e3:.1f} mT if not through",
        "   (switch points 30 and 9.5 mT)",
        f"Octopus pins over the horn tips: {la['octo_pin_ramp']:.0f} N (est.) of 126 N",
    ]
    sk3d.panel_text(fig, 0.705, 0.445, lines, fs=FS, title="Numbers")
    sk3d.save(fig, os.path.join(OUT, "neck_2_latch.png"))


def sheet3(S):
    ar = S["artic"]; rc = ar["reach"]; co = ar["cost"]
    fig = sk3d.figure(16, 9, "Neck 3: should the neck articulate?  Octopus 12.8 kg, arms working 12 N m")
    base = np.array([X_NECK, 0.0, Z_PLATE])
    def pose(R, pivot):
        return (R, pivot + R @ (base - pivot))
    hinge = np.array([-0.040, 0, BODY_TOP]); gim = base - [0, 0, 0.060]
    opts = [("Fixed (recommended)", pose(np.eye(3), base), None),
            ("Pitch: bow hinge + 1 strut", pose(sk3d.rot("y", 25), hinge), "bow"),
            ("Pitch + roll: withers gimbal", pose(sk3d.rot("y", 12) @ sk3d.rot("x", 16), gim), "gimbal"),
            ("Pitch + yaw: bow + turntable", pose(sk3d.rot("y", 20) @ sk3d.rot("z", 35), hinge), "yaw")]
    h30 = ar["hold"]["h150"]["30deg"]; st = ar["strut"]
    notes = [
        ["Adds 0 kg and 0 mm.  Tip angle %.1f°" % co["fixed"]["tip"],
         "Legs give pitch %.0f°, roll %.0f°, %.0f mm lift" % (ar["leg_pose"]["pitch"], ar["leg_pose"]["roll"], ar["leg_pose"]["height"] * 1e3),
         "Receiver is part of the body spine"],
        ["Hold %.0f N m at 30°, 3 g hit %.0f N m" % (h30, ar["hit3g"]["h150"]),
         "T8x2 screw: %.0f N, locks, %.1f°/s" % (st["F_hold"], st["t8x2"]["deg_s"]),
         "+%.2f kg.  Front legs carry %.0f %% at 30°" % (co["pitch: bow hinge, 1 screw strut"]["m_add"], ar["bow_hinge"]["front_share"])],
        ["Sheath tail swings ±%.0f mm at 20°" % (ar["tail"]["pivot60"]["swing20"] * 1e3),
         "2 x AK70-10 at 3:1: %.0f°/s, +%.1f kg" % (ar["can"]["ak70_deg_s_3to1"], co["pitch + roll: gimbal, 2 x AK70-10 3:1"]["m_add"]),
         "Tip angle %+.1f° (plate %.0f mm higher)" % (co["pitch + roll: gimbal, 2 x AK70-10 3:1"]["d_tip"], co["pitch + roll: gimbal, 2 x AK70-10 3:1"]["dh"] * 1e3)],
        ["Sheaths sweep dia %.0f, body is %.0f wide" % (ar["yaw"]["sweep_d"] * 1e3, BODY_W * 1e3),
         "+%.1f kg.  Tip angle %+.1f°" % (co["pitch + yaw: bow hinge + turntable"]["m_add"], co["pitch + yaw: bow hinge + turntable"]["d_tip"]),
         "8 arms and 4 headings already cover yaw"],
    ]
    for i, (name, T, kind) in enumerate(opts):
        x0 = 0.002 + 0.2495 * i
        sc = sk3d.Scene(fig, [x0, 0.455, 0.248, 0.46], elev=12, azim=-68)
        fig.text(x0 + 0.008, 0.925, name, fontsize=13.5, fontweight="bold", color=RED if i == 0 else "k")
        sc.ground((-0.62, -0.36), (0.46, 0.36)); horse(sc)
        cartridge(sc, T, horns=False, cut=(0.0, 360.0), posts=False)
        octo(sc, T, bars=None, arms="centaur")
        if kind in ("bow", "yaw"):
            sc.tube([(-0.235, 0, 0.415), X(T, (-0.100, 0, -0.045))], 0.009, DRK); sc.sphere((-0.040, 0.0, 0.415), 0.016, RED)
            sc.cyl((-0.040, -0.08, 0.415), (-0.040, 0.08, 0.415), 0.008, RED)
        if kind == "gimbal":
            sc.ring((X_NECK, 0), 0.122, 0.134, 0.466, 0.480, RED)
            sc.tube([(-0.250, 0, 0.415), X(T, (-0.105, 0, -0.030))], 0.008, DRK); sc.tube([(X_NECK, -0.074, 0.415), X(T, (0, -0.110, -0.030))], 0.008, DRK)
        if kind == "yaw":
            tring(sc, T, 0.100, 0.126, -0.052, -0.038, RED)
        sc.done((-0.62, -0.38, 0.0), (0.46, 0.38, 0.98))
        fig.text(x0 + 0.008, 0.452, "\n".join(notes[i]), fontsize=FS, va="top", linespacing=1.3)
    # ---- holding torque
    ax = fig.add_axes([0.045, 0.075, 0.25, 0.24])
    th = np.linspace(0, 30, 31)
    for h, c_ in ((0.060, "#5b7fa6"), (0.105, "#7a5cc0"), (0.150, RED)):
        ax.plot(th, W * h * np.sin(th * RAD) + ARM_WORK, color=c_, lw=2.5, label=f"CoM {h*1e3:.0f} above the pivot")
    for v, t_ in ((CYBERGEAR["rated"], "CyberGear rated 4"), (AK70["rated"], "AK70-10 rated 8.3")):
        ax.axhline(v, color="#555555", ls="--", lw=1.2); ax.text(0.4, v + 0.4, t_, fontsize=FS, color="#333333")
    ax.set_xlabel("lean, deg", fontsize=FS); ax.set_ylabel("holding torque, N m", fontsize=FS); ax.tick_params(labelsize=FS)
    ax.set_ylim(0, 32); ax.set_xlim(0, 30); ax.legend(fontsize=FS, loc="upper left", frameon=False); ax.grid(alpha=0.3)
    ax.set_title("Torque to hold the lean", fontsize=13, fontweight="bold", loc="left")
    # ---- reach
    ax = fig.add_axes([0.50, 0.075, 0.20, 0.24])
    tgt = "ground 200 ahead of the front feet"
    short = {"fixed neck, standing": "fixed, standing", "neck pitch 30 (pivot 60 under the plate)": "neck pitch 30°",
             "neck bow hinge 30 (hinge at the body top, front)": "bow hinge 30°", "plate 86 lower (keel or dock stroke)": "plate 86 lower",
             "legs: play bow (front hips to 45 %)": "legs: play bow", "legs: crouch on all four (45 %)": "legs: crouch", "legs: lie down on the belly": "legs: lie down"}
    keys = list(rc.keys()); vals = [rc[k][tgt] * 1e3 for k in keys]
    ax.barh(range(len(keys)), vals, color=[GRN if v > 0 else RED for v in vals]); ax.set_yticks(range(len(keys)))
    ax.set_yticklabels([short[k] for k in keys], fontsize=FS); ax.invert_yaxis(); ax.axvline(0, color="k", lw=0.8); ax.tick_params(labelsize=FS)
    ax.set_xlabel("hand reach to spare, mm", fontsize=FS); ax.grid(alpha=0.3, axis="x")
    ax.set_title("Can a hand touch the ground?", fontsize=13, fontweight="bold", loc="left")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    lines = ["A neck joint at 30° gains %.0f mm of reach." % ((rc["neck pitch 30 (pivot 60 under the plate)"][tgt] - rc["fixed neck, standing"][tgt]) * 1e3),
             "A leg bow gains %.0f mm, lying down %.0f mm." % ((rc["legs: play bow (front hips to 45 %)"][tgt] - rc["fixed neck, standing"][tgt]) * 1e3,
                                                             (rc["legs: lie down on the belly"][tgt] - rc["fixed neck, standing"][tgt]) * 1e3),
             "The buried sheaths swing like a pendulum:",
             "  a %.0f mm slot through the body for ±20°." % (ar["tail_slot"] * 1e3),
             "A leg bow costs 11 N m at the knee",
             "  (rated %.1f): minutes, not hours." % ar["leg_pose"]["knee_rated"],
             "Verdict: fixed neck now.  The bow hinge",
             "is the only upgrade worth a later look."]
    sk3d.panel_text(fig, 0.725, 0.335, lines, fs=FS, title="What it buys")
    sk3d.save(fig, os.path.join(OUT, "neck_3_articulation.png"))


def sheet4(S):
    from matplotlib.patches import Wedge
    ca = S["capture"]; stt = S["struct"]; co = S["contacts"]
    fig = sk3d.figure(16, 9, "Neck 4: the recommended neck (option D), dimensions in mm")
    ax = fig.add_axes([0.0, 0.02, 0.47, 0.90])
    section(ax, "D", labels=False, zlim=(-252, 62), xlim=(-185, 215))
    for z_, t_ in ((0, "0  seat plane"), (-35.5, "-35.5  deck"), (-124, "-124  body top"), (-163, "-163  bolts"), (-228, "-228  open end")):
        ax.plot([120 if z_ > -100 else 94, 150], [z_, z_], color="#333333", lw=0.8, zorder=15)
        ax.text(153, z_, t_, fontsize=FS, va="center", ha="left", zorder=30, bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none"))
    _lab(ax, (-69.8, 18), "draw horn 34 x 8.4\ntip +25", (-140, 48), color=RED); _lab(ax, (-88, 9), "octopus pin +9", (-150, 22))
    _lab(ax, (-128, -5), "rim post\nR 125.4", (-160, -30)); _lab(ax, (-60, -48), "wedge bar 8°", (-140, -62), color=GRN)
    _lab(ax, (-30, -60.5), "upper cam", (-135, -92)); _lab(ax, (0, -110), "key shaft dia 8", (-130, -125))
    _lab(ax, (-30, -171), "lower cam", (-130, -190)); _lab(ax, (0, -236), "T-key under the belly", (-105, -244))
    _lab(ax, (84, -45), "funnel mouth\n66 x 44", (40, -78)); _lab(ax, (74, -110), "sheath follows the\nblade, 0.8 clear", (38, -128))
    _lab(ax, (50, -163), "bolt dia 4", (30, -200)); _lab(ax, (118, -1.5), "contacts", (150, 22)); _lab(ax, (106, -1.5), "TPU pad r 100-112", (150, 42))
    _lab(ax, (70, -226), "tip, 4 clear", (112, -244)); _lab(ax, (20, -32), "1.5 gap under the hub pad", (30, 52))
    # ---- plan
    ax = fig.add_axes([0.475, 0.41, 0.27, 0.50])
    ax.set_title("Plan: bars at 45° to the body axis", fontsize=13, fontweight="bold", loc="left")
    ax.add_patch(Circle((0, 0), 96, fc=LIGHT, ec="k", lw=0.6)); ax.add_patch(Wedge((0, 0), 118, 0, 360, width=22, fc=C["frame"], ec="k", lw=0.6))
    ax.add_patch(Circle((0, 0), 125, fc="none", ec=ORG, lw=1.6, ls="--"))
    rot2 = lambda a, r, t: (r * np.cos(a) - t * np.sin(a), r * np.sin(a) + t * np.cos(a))
    for i in range(8):
        ax.add_patch(Wedge((0, 0), 112, 45 * i - 9, 45 * i + 9, width=12, fc=YEL, ec="k", lw=0.5))
        a = (22.5 + 45 * i) * RAD; ax.plot([125 * np.cos(a), 146 * np.cos(a)], [125 * np.sin(a), 146 * np.sin(a)], color=ORG, lw=5, solid_capstyle="butt")
    for k in range(4):
        a = (45 + 90 * k) * RAD
        ax.add_patch(Polygon([rot2(a, 70 + r_, t_) for r_, t_ in ((-22, -33), (22, -33), (22, 33), (-22, 33))], fc="white", ec="k", lw=0.8))
        ax.add_patch(Polygon([rot2(a, 70 + r_, t_) for r_, t_ in ((-6.7, -18.9), (6.7, -18.9), (6.7, 18.9), (-6.7, 18.9))], fc=C["bar"], ec="k", lw=0.5))
        a = 90 * k * RAD
        ax.add_patch(Polygon([rot2(a, 69.8 + r_, t_) for r_, t_ in ((-4.2, -17), (4.2, -17), (4.2, 17), (-4.2, 17))], fc=RED, ec="k", lw=0.5))
        ax.add_patch(Wedge((0, 0), 131.4, 90 * k - 9, 90 * k + 9, width=6, fc="#6f7780", ec="k", lw=0.5))
    ax.add_patch(Wedge((0, 0), 123, 174, 186, width=10, fc=C["pack"], ec="k", lw=0.5)); ax.add_patch(Circle((0, 0), 46, fc="none", ec=C["pack"], lw=1.2, ls="--"))
    ax.add_patch(Circle((0, 0), 4, fc="#b9c2cc", ec="k", lw=0.5))
    for y_ in (-75, 75):
        ax.plot([-175, 175], [y_, y_], color=C["horse"], lw=1.2, ls="--")
    ax.annotate("", xy=(182, 0), xytext=(138, 0), arrowprops=dict(arrowstyle="->", lw=2.5, color="k")); ax.text(160, 9, "front", fontsize=FS, ha="center")
    _lab(ax, rot2(45 * RAD, 70, 0), "sheath", (150, 132)); _lab(ax, (0, 69.8), "horn", (-15, 150), color=RED); _lab(ax, rot2(135 * RAD, 106, 0), "pad", (-150, 132))
    _lab(ax, (-118, 0), "contacts", (-160, 30)); _lab(ax, rot2(-67.5 * RAD, 140, 0), "arm root", (120, -140), color=C["octo2"])
    _lab(ax, (0, -128.4), "rim post", (-40, -150)); _lab(ax, (-150, -75), "body, 150 wide", (-128, -100), color=C["horse"])
    ax.set_xlim(-185, 190); ax.set_ylim(-160, 160); ax.set_aspect("equal"); ax.axis("off")
    # ---- capture
    ax = fig.add_axes([0.80, 0.50, 0.185, 0.37])
    h = ca["h"] * 1e3; pl = ca["play_r"] * 1e3
    hh = np.r_[h[h > 25], 25, 15, 12, 8, 0]; pp = np.r_[pl[h > 25], np.interp(-25, -h, pl), 0.6, 0.6, 0.4, 0.4]
    ax.plot(hh, pp, color=C["horse"], lw=3)
    for h_, v_, t_, ha_, dx, fy in ((102.5, ca["offset_alone"] * 1e3, "mouths ±%.0f" % (ca["offset_alone"] * 1e3), "left", -3, 1.18),
                                    (59, ca["stage3a"]["clr_hub"] * 1e3, "hub clears: 11 mm", "left", -3, 1.18),
                                    (25, ca["stage3b"]["cap_r"] * 1e3, "horn tips: 6.3", "right", 3, 1.18), (4, 0.4, "seated ±0.4", "right", 9, 0.62)):
        ax.plot([h_], [v_], "o", color=RED, ms=7); ax.text(h_ + dx, v_ * fy, t_, fontsize=FS, color=RED, ha=ha_, va="bottom")
    ax.set_yscale("log"); ax.set_ylim(0.15, 40); ax.set_xlim(108, -2); ax.tick_params(labelsize=FS)
    ax.set_xlabel("height above the seat, mm", fontsize=FS); ax.set_ylabel("sideways play, mm", fontsize=FS); ax.grid(alpha=0.3, which="both")
    ax.set_title("Capture funnel", fontsize=13, fontweight="bold", loc="left")
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    lines = [
        f"Mass {stt['mass']:.2f} kg (est.).  First pass allowed {stt['first_pass_allowance']:.2f} kg.",
        "Three printed bodies, PA-CF, largest 236 mm: crown ring, throat, sheath block.",
        "All sheaths print vertical.  Horns print flat, layers along the pull.",
        f"Bars buried {stt['buried']*1e3:.0f} mm.  Sheaths are open tubes: rain and grit fall out at the belly.",
        f"Body interface: 8 x M5 flange at the body top.  Sheaths need ±{stt['sheath_y_max_in_body']*1e3:.0f} mm of the 150 mm width.",
        f"Contacts at the nape: 4 x 9 A spring pins + 3 signal.  Walking share {co['I_walk']:.1f} A, x{co['margin_walk']:.1f} margin.",
        f"From the air: ±{ca['offset_alone']*1e3:.0f} mm, or 14 mm with 2° yaw and 1° tilt.  Bars lead as probes at the 108 stroke.",
        "Octopus change: none.  Optional: four contact pads under the plate.",
    ]
    sk3d.panel_text(fig, 0.505, 0.375, lines, fs=FS, title="Build facts")
    sk3d.save(fig, os.path.join(OUT, "neck_4_recommended.png"))



# ====================================================================================================================
# 11. neck.md, written from the numbers above so that the text cannot drift from the script
# ====================================================================================================================
SRC = {
    "MN605-S": "https://store.tmotor.com/product/mn605-s-kv170-motor-navigator-type.html",
    "626-2Z": "https://www.mrosupply.com/bearings/2066941_626-2z_skf-bearing/",
    "L16": "https://cdn.robotshop.com/media/F/Fir/RB-Fir-111/pdf/ActuonixL16Datasheet.pdf",
    "Hall": "https://www.adafruit.com/products/158",
    "US5881": "https://core-electronics.com.au/attachments/localcontent/US5881_rev007_451519e801f.pdf",
    "Mill-Max": "https://www.mill-max.com/new_products/detail/79",
    "Adafruit 5358": "https://www.adafruit.com/product/5358",
}
OPT_MASS = dict(A=0.30, B=0.76, C=1.11)        # kg, est.: B = D without horns, wedges, one cam, posts; C = B + a second elevator and four bars
OPT_USD = dict(A=40, B=88, C=130)


def write_md(S):
    L, la, ca, co, ar, st = S["loads"], S["latch"], S["capture"], S["contacts"], S["artic"], S["struct"]
    ci, ky = la["cinch"], la["key"]
    A = []; w = A.append
    c = lambda n, case, k, sc=1.0: L[n]["cases"][case][k] * sc
    T3, T3H, HS, TR, AW, SIDE, LIFT = ("3 g tip-over, arms low", "3 g tip-over, arms high", "hard stop, 1 g", "trot, 0.5 g sideways",
                                       "arms working + 0.5 g", "horse on its side", "lift-off with the latch closed")
    w("# Neck / withers: the receiver for the octopus's four bars (Equo-1 design study)")
    w("")
    w("Design study, no CAD. Every number below is printed by `neck_study.py` (also in `neck.json`). Frame: origin at the centre of the "
      "octopus plate underside, +z up, mm. \"(est.)\" marks an estimate. Sheets: `neck_1_receivers.png`, `neck_2_latch.png`, "
      "`neck_3_articulation.png`, `neck_4_recommended.png`.")
    w("")
    w("## Recommendation in short")
    w("")
    w(f"1. **Receiver D, deep collar with four draw horns.** The plate sits on eight TPU pads (r 100 to 112). The four bars slide the full "
      f"194 mm stroke into four tapered sheaths and are buried {st['buried']*1e3:.0f} mm. Four horns stand {N['horn_tip_z']*1e3:.0f} mm above the seat "
      "and enter the octopus's own guest sockets, where the octopus's own latch pins snap into them.")
    w("2. **Mutual lock.** The octopus holds the horse's horns with its pins. The horse holds the octopus's bars with four bolts through the bar "
      "eyelets. Each side holds the other's tongues, and both must let go. It stays locked with no power.")
    w(f"3. **One key shaft does everything on the horse side.** One STS3215, two cams, eight spring bolts. 0 deg locked, 45 deg un-cinched, "
      f"80 deg bolts withdrawn, in {ky['t_move']:.1f} s. A T-key under the belly does the same by hand ({ky['manual_T']:.1f} N m).")
    w(f"4. **Capture.** The bars lead as probes at the 108 dock stroke. The sheath mouths catch +-{ca['offset_alone']*1e3:.0f} mm, the sheaths steer "
      f"the hub between the horns, the horns enter the guest sockets, four rim posts finish at +-{ca['final']['offset']*1e3:.1f} mm.")
    w("5. **Neck fixed.** The legs already bow, level and lean the body, and they do it better than a neck joint. A pitch \"bow hinge\" is the "
      "only articulation worth a later look.")
    w("")
    w(f"Nothing touches the rotor hub. The rotor motor carries no joint load (the first-pass option B put {c('B', T3, 'm_mom'):.1f} N m on its "
      f"6 mm shaft in a 3 g tip-over). Octopus change: none. Neck mass {st['mass']:.2f} kg (est.), bought parts about ${st['usd']:.0f} (est.).")
    w("")
    w("## 0. Geometry facts derived from the brief")
    w("")
    w("| Fact | Value | Note |")
    w("|---|---|---|")
    w(f"| Bar at the full stroke | tip z -224, eyelet z {la['eye_z']*1e3:.0f}, head z -7 to -2, shank z -51 to -7 | shank taken as 44 mm below the head |")
    w(f"| Shank showing under the trunnion | {ca['clear']['shank_below_trunnion']*1e3:.0f} mm | 16 mm if the 44 mm includes the head |")
    w(f"| Octopus guest latch pin | z {la['guest_pin_z']*1e3:+.0f} | a partner tip reaches z {la['guest_tip_z']*1e3:+.0f}, its eyelet is 61 lower |")
    w(f"| Trunnion corner radius | {ca['clear']['trunnion_corner_r']*1e3:.1f} mm | brief says 84; the cup clears both |")
    for k, lab in (("s0", "tip"), ("s61", "eyelet"), ("s104", "at the deck when docked at 108"), ("s173", "airfoil root")):
        b = S["blade"][k]
        w(f"| Blade, {lab} | chord {b['chord']*1e3:.1f}, thickness {b['t']*1e3:.1f}, pitch {b['pitch']:.1f} deg, radial envelope {b['env']*1e3:.1f} | pitch 9 to 3 deg is an estimate |")
    w(f"| Check of the pitch estimate | envelope {S['guest_check']['env_at_82']*1e3:.1f} mm at 82 mm from the tip | fits the 9.6 mm guest socket; "
      f"with 9 deg all along it would be {S['guest_check']['env_at_82_pitch9']*1e3:.1f} mm |")
    w(f"| Rotor motor T-Motor MN605-S | 626ZZ bearings (C0 {MOTOR['C0']:.0f} N each; two assumed), 6 mm shaft, max thrust {MOTOR['thrust_max']:.0f} N | maker's page; closes part of the open item |")
    w(f"| Rotor motor allowables used | axial {MOTOR['axial_allow']:.0f} N, moment {MOTOR['M_shaft']:.1f} N m | 0.25 C0; shaft at 400 MPa; bearing spacing 20 mm (all est.) |")
    w("")
    w("## 1. Receiver type")
    w("")
    w("| | A dummy belly | B deep collar | C B + powered horse bars | **D B + draw horns (pick)** |")
    w("|---|---|---|---|---|")
    w("| Idea | neck top copies a drone's guest side | plate on a collar, bars to the full stroke | B, and four horse bars rise 104 mm into the octopus's guest sockets | B, and four short horns stand in the cup; the octopus sits down onto them |")
    w("| Stroke, bar buried | 108, 104 mm | 194, 188 mm | 194, 188 mm | 194, 188 mm |")
    w("| Seat | hub pad r 47.5 (on the rotor) | 8 TPU pads r 100 to 112 (on the plate) | as B | as B |")
    w("| Ties | 4 bars through the elevator belts | 4 bars through heads, trunnions, hub, motor | 4 bars + 4 horse bars | 4 horns to the octopus body; 4 bars as a slack second lock |")
    w("| Preload | 60 N (elevator, est.) | 0 | 0 | " + f"{L['D']['preload']:.0f} N (wedges) |")
    row = lambda lab, f: w(f"| {lab} | " + " | ".join(f(n) for n in "ABCD") + " |")
    row("Seat starts to rock at", lambda n: f"{L[n]['rock_start']:.1f} N m")
    row("Tips about the seat edge at", lambda n: f"{L[n]['tip_edge']:.1f} N m")
    row("1 g hard stop: rotor shaft", lambda n: f"{c(n, HS, 'm_mom'):.1f} N m, {c(n, HS, 'shaft_sigma', 1e-6):.0f} MPa")
    row("3 g tip-over, arms low: worst tie", lambda n: f"{max(c(n, T3, 'tie'), c(n, T3, 'tie_guest')):.0f} N")
    row("3 g, arms low: rotor shaft", lambda n: f"{c(n, T3, 'm_mom'):.1f} N m" + ("" if L[n]['cases'][T3]['ok_motor'] else " (over)"))
    row("3 g tip-over, arms high: worst tie", lambda n: f"{max(c(n, T3H, 'tie'), c(n, T3H, 'tie_guest')):.0f} N")
    row("3 g, arms high: rotor shaft", lambda n: f"{c(n, T3H, 'm_mom'):.1f} N m" + ("" if L[n]['cases'][T3H]['ok_motor'] else " (over)"))
    row("Yaw held by friction up to", lambda n: f"{L[n]['yaw_friction']:.1f} N m")
    w("| Yaw key | hub cones only; the body turns on the motor | none on the body (bars hold the hub, the body can turn on the motor) | horse bars in the body's sockets | horns in the body's sockets, +-"
      + f"{ca['final']['yaw']:.1f} deg |")
    w("| Octopus change | none | none | none | none |")
    w(f"| Mass, bought parts (est.) | {OPT_MASS['A']:.2f} kg, ${OPT_USD['A']} | {OPT_MASS['B']:.2f} kg, ${OPT_USD['B']} | {OPT_MASS['C']:.2f} kg, ${OPT_USD['C']} | {st['mass']:.2f} kg, ${st['usd']:.0f} |")
    w("| Verdict | rejected: every load goes through the 6 mm rotor shaft | works for walking; a tip-over overloads the rotor shaft; no yaw key | works; needs a second elevator | **recommended** |")
    w("")
    w("Load model (replaces the first pass). The plate is rigid. The seat is a set of compression-only TPU springs. Each tie is a tension-only "
      "spring with its own slack and preload. The push direction is swept and the worst value kept. Stiffness values are estimates "
      f"(TPU {E_TPU/1e6:.0f} MPa, seated bar {K_BAR/1e6:.0f} kN/mm, horn {K_HORN/1e6:.0f} kN/mm, elevator belts {K_BELT/1e3:.0f} N/mm). "
      f"The first pass gave 71 N for B in a 3 g tip-over; with 0.1 mm of play in the latch one bar takes {c('B', T3, 'tie'):.0f} N, "
      "because the far bar loads up before the others. The arms-high rows use a CoM 150 mm above the plate (est.).")
    w("")
    w("Recommended option D, all cases (CoM 60 mm above the plate unless \"arms high\" or \"arms working\", which use 150 mm):")
    w("")
    w("| Case | Moment N m | Worst horn tie N | Bar tie N | Rotor shaft N m | Peak pad pressure MPa | Gap at the pads mm |")
    w("|---|---|---|---|---|---|---|")
    for cs in (TR, HS, AW, SIDE, T3, T3H, LIFT):
        r = L["D"]["cases"][cs]
        w(f"| {cs} | {r['M']:.1f} | {r['tie_guest']:.0f} | {r['tie']:.0f} | {r['m_mom']:.1f} | {r['p']/1e6:.2f} | {r['gap']*1e3:.2f} |")
    w("")
    w(f"Ratings against these loads: octopus latch pin and eyelet about {EYE_CAP:.0f} N (est., brief), so the worst horn tie has a margin of "
      f"{EYE_CAP / c('D', T3H, 'tie_guest'):.1f}. Horn slot bearing {la['horn']['slot_bearing_cap']:.0f} N, shear-out {la['horn']['shear_out_cap']:.0f} N (PA-CF, est.). "
      f"TPU pads: {st['p_static']/1e6:.3f} MPa under the weight alone, {st['p_cinched']/1e6:.3f} MPa cinched. Shear: friction holds {L['D']['shear_friction']:.0f} N "
      f"(1 g is {W:.0f} N); above that the four rim posts carry it, {st['post_shear_3g']/1e6:.1f} MPa on the plate edge at 3 g. "
      f"Lift-off with the latch closed: the arm props can pull {L['lift_pull']:.0f} N more than the octopus weighs (limited by the horse's weight), "
      f"which is {c('D', LIFT, 'tie_guest'):.0f} N per horn including the preload.")
    w("")
    w("Same cases for B (bars are the only ties), to show why the horns are worth having:")
    w("")
    w("| Case | Worst bar tie N | Axial pull on the motor N | Rotor shaft N m | Shaft stress MPa |")
    w("|---|---|---|---|---|")
    for cs in (TR, HS, AW, SIDE, T3, T3H, LIFT):
        r = L["B"]["cases"][cs]
        w(f"| {cs} | {r['tie']:.0f} | {r['m_ax']:.0f} | {r['m_mom']:.1f} | {r['shaft_sigma']/1e6:.0f} |")
    w("")
    w("Why D:")
    w("- The horns tie the horse to the octopus **body** (its guest sockets are in the plate and dome, not on the rotor). Weight goes plate to pads, "
      "tension goes horn to octopus pin to plate. The rotor hub, its trunnions and the 6 mm motor shaft carry nothing.")
    w("- The horns are a positive yaw key on the body. In B and A the bars hold only the rotor hub, and the body could turn on the motor bearings; "
      "only seat friction and the push rods would resist.")
    w("- It is the mutual lock without a second elevator. The octopus comes to the horse's bars instead of the horse sending them up.")
    w("- D contains B. If the guest sockets turn out to be unusable, the horns are left off and the neck is B.")
    w("")
    w("What the octopus must change or confirm for D:")
    w("- Change: none in hardware.")
    w("- Confirm: the guest socket mouths are open at the plate underside (r 65.0 to 74.6, 36 wide), the latch pin sits at z +9 and comes from the "
      "outboard wall, and the pin and its seat can carry the cinch and tie loads above.")
    w("- Confirm: the plate underside is free at r 100 to 112 over +-9 deg at the eight pad positions (0, 45, 90 ... deg in the horse frame, "
      "all between arm roots), and the rim is bare over +-9 deg at the four post positions. The arm roots are not modelled.")
    w("- Software: a mount routine (park the hub, bars to 108, descend, bars to 194 on the horse's signal) and the reverse.")
    w("")
    w("## 2. Latch, cinch and release")
    w("")
    w("### 2.1 How the horse holds the bars")
    w("")
    w("| | Ramp snap pin (copy of the octopus latch) | **Fired bolt, dia 4 (pick)** |")
    w("|---|---|---|")
    w("| What | 6 mm pin, 45 deg nose, snaps as the eyelet passes | spring bolt held back by the key shaft, released when the bars are seated |")
    w(f"| Height error it accepts | +-{la['pin6_window']*1e3:.1f} mm (6 mm pin in the 6.2 eyelet) | +-{la['bolt_window']*1e3:.1f} mm |")
    w(f"| Error to expect | {la['stack_rss']:.2f} mm (root sum square), {la['stack_worst']:.2f} mm worst case, est. | same; a one-time shim brings it to "
      f"{la['bolt_fit']['total']*1e3:.2f} mm, margin {la['bolt_fit']['margin']:.1f} |")
    w(f"| Force on the entering bars | {la['ramp']['mu0.2']:.0f} to {la['ramp']['mu0.3']:.0f} N for four pins; the elevator cinch was taken as "
      f"{la['elevator_push']['first_pass_cinch']:.0f} N (est.) | 0 N |")
    w("| Works with the horse unpowered | yes | no (the horns still latch, so the octopus can sit and hold) |")
    w(f"| Strength | pin stronger than the eyelet | eyelet bearing about {la['bolt']['eyelet_cap_d4']:.0f} N (est.), bolt bending {la['bolt']['bend_at_980']/1e6:.0f} MPa at 980 N, "
      f"shear capacity {la['bolt']['shear_cap']/1e3:.1f} kN |")
    w("")
    w("At the full stroke the bar heads sit on hard shoulders, so the eyelet height is fixed by the whole stack. A 6 mm pin cannot be relied on to "
      "find a 6.2 mm hole there. The dia 4 bolt can. A 15 mm long tighter zone in the sheath (" + f"{N['latch_clr']*1e3:.1f}" + " mm clearance) holds the blade sideways at the bolt.")
    w("")
    w("### 2.2 How the play is taken out (cinch)")
    w("")
    w("| | Elevator pulls the bars back up | Jacking collar (cam ring or 3 screws) | **Draw horns with wedge bars (pick)** |")
    w("|---|---|---|---|")
    w(f"| Force the actuator must make | {la['cinch_alt']['elevator_pull']:.0f} N, held by the servo | lifts the octopus too: {la['cinch_alt']['cam_ring_T']:.1f} N m on a cam ring, "
      f"or {la['cinch_alt']['screw_jack_T']:.2f} N m on three T8 screws | none: four {ci['F_spring']:.0f} N springs |")
    w("| Holds with no power | no (belts and servo) | yes | yes (8 deg wedge) |")
    w("| Load path of the preload | bars, hub, motor bearings | through whichever ties are latched | horns to the octopus body |")
    w("| Each tie takes up its own tolerance | no | no | yes |")
    w("")
    w("### 2.3 The mechanism (sheet 2)")
    w("")
    w(f"- **Draw horn** (4): PA-CF, 34 x 8.4, slides {N['takeup']*1e3:.1f} mm in a slot through the deck. Tip +{N['horn_tip_z']*1e3:.0f}, tapered over the last "
      f"{N['horn_taper']*1e3:.0f} mm to 22 x 3. Slot {N['slot_w']*1e3:.1f} wide x {N['slot_h']*1e3:.1f} high for the octopus's 6 mm pin. The pin overlaps the horn by "
      f"{la['horn']['pin_overlap']*1e3:.1f} mm.")
    w(f"- **Wedge bar** (4): flat top under the core roof, {N['wedge_deg']:.0f} deg underside through a cross-slot in the horn foot. A spring of {ci['F_spring']:.0f} N "
      f"(wire {ci['spring']['d']}, mean dia {ci['spring']['D']}, {ci['spring']['n']} turns, {ci['spring']['k']/1e3:.2f} N/mm, {ci['spring']['tau']/1e6:.0f} MPa at "
      f"{ci['spring']['F_back']:.0f} N) pushes it outward. That pulls the horn down with {ci['mu0.15']['P_horn']:.0f} N at friction 0.15 "
      f"({ci['mu0.30']['P_horn']:.0f} N at 0.3, {ci['mu0.10']['P_horn']:.0f} N at 0.1). Total preload {ci['mu0.15']['P_total']:.0f} N "
      f"({ci['mu0.30']['P_total']:.0f} to {ci['mu0.10']['P_total']:.0f} N). It locks because 8 deg is below twice the friction angle in all three cases. "
      f"Take-up {N['takeup']*1e3:.1f} mm needs {ci['stroke_for_takeup']*1e3:.1f} mm of the {N['wedge_stroke']*1e3:.1f} mm stroke.")
    w(f"- **Bar bolt** (4): CF-resin slider 30 x 10 x 8 with a pressed dia 4 x 20 hardened dowel. Stroke {N['bolt_stroke']*1e3:.1f} mm. Spring "
      f"{la['bolt_spring']['F_home']:.0f} N home, {la['bolt_spring']['F_back']:.1f} N back ({la['bolt_spring']['k']/1e3:.2f} N/mm, {la['bolt_spring']['tau']/1e6:.0f} MPa).")
    w(f"- **Key shaft**: dia 8 on the neck axis, from the deck to the belly. Upper cam pulls the four wedge bars in over 0 to {N['cam1_deg']:.0f} deg. "
      f"Lower cam pulls the four bolts in over {N['cam1_deg']:.0f} to {N['cam1_deg']+N['cam2_deg']:.0f} deg. Both cams are one-sided: they can only pull, so every bolt "
      "is free to go home on its own spring and nothing back-drives the shaft.")
    w(f"- **Torque**: un-cinch {ky['T_uncinch']:.2f} N m ({ky['T_uncinch_worst']:.2f} N m at friction 0.3), bolts {ky['T_bolts']:.2f} N m. One STS3215 through a GT2 "
      f"{N['belt_ratio']:.0f}:1 gives {ky['shaft_rated']:.2f} N m rated and {ky['shaft_stall']:.2f} N m stall at the shaft: margin {ky['margin_rated']:.1f} on rated, "
      f"{ky['margin_stall']:.1f} on stall. Servo load {ky['servo_load']:.2f} N m of 0.98 rated.")
    w(f"- **Manual release**: a T-key on the bottom of the shaft, under the belly. {ky['manual_T']:.1f} N m including the servo back-drive (est.), "
      f"{ky['manual_F']:.0f} N per hand on a 100 mm handle.")
    w(f"- **Octopus pins over the horn tips**: about {la['octo_pin_ramp']:.0f} N for four pins (8 N springs assumed, est.) against {W:.0f} N of weight.")
    w("")
    w("### 2.4 Sequences")
    w("")
    w("Mount: (1) horse levels the collar with its legs and turns the key to 80 deg (armed). (2) Octopus parks the hub, pushes the bars to 108 and "
      "descends. (3) Plate on the pads; the octopus's four pins snap into the horn slots; seat switches close. (4) Octopus pushes the bars to 194; "
      "heads seat. (5) Key to 45 deg: bolts fire through the eyelets, four Hall switches confirm. (6) Key to 0 deg: wedges cinch, servo off.")
    w("")
    w("Dismount: key to 45 deg (un-cinch), then 80 deg (bolts out). Octopus retracts its bars, spins up the arm props, pulls its own four pins and lifts off.")
    w("")
    w("Horse without power: the octopus can still sit down and latch onto the horns. It is held, not cinched, and the bars are not bolted.")
    w("")
    w("### 2.5 Lock-confirm sensing")
    w("")
    w(f"- One Hall switch per bolt and per wedge bar: US5881LUA (Adafruit 158), 3.5 to 24 V, open collector. A dia 3 x 2 N35 magnet gives "
      f"{la['hall']['B_home']*1e3:.0f} mT when the bolt is home and {la['hall']['B_short']*1e3:.1f} mT when its nose rests on the blade "
      f"(switch points: on by 30 mT, off below 9.5 mT). Margins {la['hall']['on_margin']:.1f} and {la['hall']['off_margin']:.1f} (field values est.).")
    w("- A wedge bar that travels to its end stop means no octopus pin is in that horn: its Hall switch flags it.")
    w("- Two lever micro switches in the collar confirm the plate is down on both sides. The key servo reports its angle and load.")
    w("")
    w("## 3. Capture and alignment")
    w("")
    w("The horns stand 25 mm above the seat and the rotor hub hangs 34 mm below the plate, so the hub must already be centred when it passes the "
      "horn tips. That is why the bars go first.")
    w("")
    w("| Stage | Height above the seat | What meets what | Catches | Leaves, or needs |")
    w("|---|---|---|---|---|")
    w(f"| 1 | {ca['stage1']['h']*1e3:.0f} mm | bar tips (108 stroke) enter the sheath mouths, 66 x 44 | +-{ca['stage1']['rad']*1e3:.1f} radial, +-{ca['stage1']['tan']*1e3:.1f} tangential | funnel 21 mm deep |")
    w(f"| 2 | {ca['stage1']['h']*1e3:.0f} to {ca['stage3a']['h']*1e3:.0f} mm | blades in the tapered sheaths | steers | play {ca['stage3a']['play_r']*1e3:.1f} mm at {ca['stage3a']['h']*1e3:.0f} mm |")
    w(f"| 3a | {ca['stage3a']['h']*1e3:.0f} mm | hub and trunnions pass the horn tips | needs {ca['stage3a']['need']*1e3:.1f} mm with tolerances | free: {ca['stage3a']['clr_hub']*1e3:.1f} mm to the hub, {ca['stage3a']['clr_trun']*1e3:.1f} mm to a trunnion |")
    w(f"| 3b | {ca['stage3b']['h']*1e3:.0f} mm | horn tips (22 x 3) enter the guest sockets | +-{ca['stage3b']['cap_r']*1e3:.1f} radial, +-{ca['stage3b']['cap_t']*1e3:.0f} tangential | needs {ca['stage3b']['need_r']*1e3:.1f} and {ca['stage3b']['need_t']*1e3:.1f} mm |")
    w(f"| 4 | {ca['stage4']['h']*1e3:.0f} mm | full horn section in the socket | | +-{ca['stage4']['play_r']*1e3:.1f} radial, +-{ca['stage4']['play_t']*1e3:.1f} tangential |")
    w(f"| 5 | {ca['stage5']['h']*1e3:.0f} to {N['post_h']*1e3:.0f} mm | plate rim between four posts (R {N['post_R']*1e3:.1f}) | +-{ca['stage5']['cap']*1e3:.0f} mm | +-{ca['stage5']['play']*1e3:.1f} mm |")
    w(f"| 6 | 0 | plate on the pads, pins in the horn slots, cinch | | offset +-{ca['final']['offset']*1e3:.1f} mm, yaw +-{ca['final']['yaw']:.1f} deg, then clamped |")
    w("")
    w(f"- Capture of stage 1 alone: offset +-{ca['offset_alone']*1e3:.1f} mm, or yaw +-{ca['yaw_alone']:.0f} deg, or tilt +-{ca['tilt_alone']:.1f} deg "
      f"(the tips hang {ca['lever']*1e3:.0f} mm below the octopus CoM). Combined: {ca['combo']['yaw2_tilt0']*1e3:.1f} mm with 2 deg yaw, "
      f"{ca['combo']['yaw0_tilt2']*1e3:.1f} mm with 2 deg tilt, {ca['combo']['yaw2_tilt1']*1e3:.1f} mm with 2 deg yaw and 1 deg tilt, "
      f"{ca['combo']['yaw3_tilt2']*1e3:.1f} mm with 3 deg yaw and 2 deg tilt.")
    w(f"- From the air: margin {ca['margin_calm']:.0f} in calm air (1 mm station keeping), {ca['margin_turb']:.1f} in turbulence (14 mm) with no yaw or tilt error. "
      "In turbulence with tilt the first stage has no margin. A miss puts the tips on the deck and pushes the bars back against the elevator servo, "
      "which the octopus can feel; it lifts and tries again. Settling from a stand is the calm case.")
    w(f"- Tolerances assumed (mm, est.): print {ca['tol']['print']}, bar tip position {ca['tol']['bar_tip']}, hub parking 1 deg = {ca['tol']['hub_park']:.1f} at r 70, "
      f"horn {ca['tol']['horn']}, guest socket {ca['tol']['guest_slot']}.")
    w(f"- Clearances with the octopus seated: deck {ca['clear']['deck_to_pad']*1e3:.1f} mm under the hub pad, {ca['clear']['deck_to_trunnion']*1e3:.1f} mm under the trunnions, "
      f"cup wall {ca['clear']['cup_to_follower']*1e3:.0f} mm outside the followers, horn to trunnion {ca['clear']['horn_to_trunnion']*1e3:.0f} mm "
      f"({ca['clear']['horn_to_trunnion_deg']:.0f} deg of hub parking error).")
    w(f"- If the blade pitch is 9 deg all along, the play at stage 3a is {ca['play_r_h60_pitch9']*1e3:.1f} mm instead of {ca['stage3a']['play_r']*1e3:.1f} mm. The chain still closes.")
    w("- Four headings: the bars sit at 45 deg to the body axis, the horns on the axes. The octopus can sit at 0, 90, 180 or 270 deg. The arm roots "
      "(22.5 + 45 i deg) land on the same eight directions at every heading, so pads and posts always fall between them.")
    w("")
    w("## 4. Electrical contacts across the joint")
    w("")
    w("| | None (radio) | Data only | **Data + power share (pick, optional stage)** | Data + charging |")
    w("|---|---|---|---|---|")
    w("| Contacts | 0 | 3 (CAN H, CAN L, heading ID) | 7 (2 + 2 power, 3 signal) | 7 + a charger stage |")
    w(f"| Current | 0 | mA | {co['I_walk']:.1f} A walking on the octopus's packs at 19.8 V; {co['I_hotel']:.1f} A to feed the octopus's electronics | {co['I_half_C']:.0f} A at 0.5 C, {co['I_1C']:.0f} A at 1 C |")
    w(f"| Parts | none | signal spring pins, or Adafruit 5358 magnetic 4-pin (rating not stated on its page) | Mill-Max 08xx rugged spring pins, {co['pin_rating']:.0f} A each, 2 per pole, derated to {co['pole_rating']:.1f} A | as left + a current-limited charger |")
    w(f"| Margin | | | {co['margin_walk']:.1f} on the walking current; drop {co['drop_walk']:.2f} V, {co['heat_walk']:.1f} W in the pins (20 mOhm per pin, est.) | {co['pole_rating']/co['I_1C']:.2f} at 1 C |")
    w(f"| Benefit | no octopus change | wired link, heading known | walking time {co['walk_min'][0]:.0f} to {co['walk_min'][1]:.0f} min (first-pass energy number) | the horse refills the octopus once |")
    w("| Octopus change | none | 4 pad blocks under the plate | 4 pad blocks + a switched feed | as left |")
    w("")
    w("- Place: one spring-pin block on the collar at the nape (180 deg), r 113 to 123, outside the seat pads. The hub face spins in flight, so nothing sits there.")
    w("- Keying for the four headings: four identical pad blocks under the octopus plate, one at each guest-socket direction, wired in parallel. "
      "Whatever the heading, one block lands on the pins. A different ID resistor in each block tells the horse the heading.")
    w(f"- Wipe: the pins lean 20 deg, so a 2 mm stroke drags the tip {co['wipe']*1e3:.2f} mm across the pad.")
    w(f"- Protection: both sides keep their power pads dead until the seat switches are closed, the bolts are home and a CAN handshake has passed. "
      f"Ground pins are longer and mate first. Two packs 3 V apart tied straight through the pins would drive about {co['equalise']:.0f} A, so the power "
      "path needs ideal diodes (load sharing only) or a current-limited stage. The part for that is not selected. A current monitor on the feed "
      "(Adafruit INA260 class) goes on the overload list.")
    w("- Recommendation: build the mechanical neck with the pocket for the pin block. Start with radio. Add data + power share when the octopus gets its pad blocks.")
    w("")
    w("## 5. Should the neck articulate?")
    w("")
    hk = ar["hold"]; st_ = ar["strut"]; cn = ar["can"]; cs_ = ar["cost"]
    w(f"Loads on a neck joint: holding {hk['h60']['30deg']:.1f} to {hk['h150']['30deg']:.1f} N m at 30 deg lean with the arms working (CoM 60 to 150 mm above the pivot), "
      f"3 g hit {ar['hit3g']['h60']:.0f} to {ar['hit3g']['h150']:.0f} N m, plus {ar['move_extra']:.1f} N m to reach 60 deg/s in 0.3 s.")
    w("")
    w("| | Fixed (pick) | Pitch: bow hinge | Pitch + roll: withers gimbal | Pitch + yaw |")
    w("|---|---|---|---|---|")
    w("| Mechanism | receiver bolted into the body | hinge at the front of the body top, one screw strut behind | U-joint ring around the cup, two struts as a small parallel platform | bow hinge + turntable |")
    w(f"| Range | legs: pitch {ar['leg_pose']['pitch']:.0f} deg, roll {ar['leg_pose']['roll']:.0f} deg, height {ar['leg_pose']['height']*1e3:.0f} mm (est.) | 0 to 30 deg forward | +-20 deg both ways | 30 deg, +-45 deg |")
    w(f"| Real actuator | none | T8x2 lead screw + STS3215: {st_['F_hold']:.0f} N at a {st_['lever']*1e3:.0f} mm lever, {st_['t8x2']['T']:.2f} N m, self-locking, {st_['t8x2']['deg_s']:.1f} deg/s. "
      f"T8x8: {st_['t8x8']['deg_s']:.1f} deg/s, does not lock. Actuonix L16 150:1: {st_['l16']['deg_s']:.1f} deg/s but back-drives at {st_['l16']['backdrive']:.0f} N, below the {st_['F_hold']:.0f} N needed | "
      f"screw struts lock but are far too slow to stabilise. Fast: 2 x AK70-10 through 3:1 ({cn['ak70_deg_s_3to1']:.0f} deg/s; needs {cn['ak70_ratio_hold']:.1f}:1 to hold, {cn['ak70_ratio_hit']:.1f}:1 for the hit) "
      f"or 2 x CyberGear through 6:1 ({cn['cyber_deg_s_6to1']:.0f} deg/s; needs {cn['cyber_ratio_hold']:.1f}:1). Both need power to hold | as pitch, + a turntable drive |")
    w(f"| 3 g hit | into the body | {st_['F_hit']:.0f} N in the strut; at rest the cartridge sits on hard stops, closed by {ar['bow_hinge']['close_moment']:.1f} N m of its own weight | through the actuators | through hinge and turntable |")
    w(f"| Added mass (est.) | 0 | {cs_['pitch: bow hinge, 1 screw strut']['m_add']:.2f} kg | {cs_['pitch + roll: gimbal, 2 screw struts']['m_add']:.2f} kg (screws), {cs_['pitch + roll: gimbal, 2 x AK70-10 3:1']['m_add']:.2f} kg (AK70) | {cs_['pitch + yaw: bow hinge + turntable']['m_add']:.2f} kg |")
    w(f"| Plate raised | 0 | 0 (nests in the body) | {cs_['pitch + roll: gimbal, 2 screw struts']['dh']*1e3:.0f} to {cs_['pitch + roll: gimbal, 2 x AK70-10 3:1']['dh']*1e3:.0f} mm | {cs_['pitch + yaw: bow hinge + turntable']['dh']*1e3:.0f} mm |")
    w(f"| Sideways tip angle | {cs_['fixed']['tip']:.1f} deg | {cs_['pitch: bow hinge, 1 screw strut']['d_tip']:+.1f} deg | {cs_['pitch + roll: gimbal, 2 screw struts']['d_tip']:+.1f} to {cs_['pitch + roll: gimbal, 2 x AK70-10 3:1']['d_tip']:+.1f} deg | {cs_['pitch + yaw: bow hinge + turntable']['d_tip']:+.1f} deg |")
    w(f"| How the sheaths ride | fixed in the body | the whole cartridge (cup, sheaths, latch) swings up and back out of a pocket | the buried sheaths swing like a pendulum: +-{ar['tail']['pivot60']['swing20']*1e3:.0f} mm at 20 deg, "
      f"a {ar['tail_slot']*1e3:.0f} mm slot through the body | the sheaths sweep a {ar['yaw']['sweep_d']*1e3:.0f} mm circle; the body is {BODY_W*1e3:.0f} wide |")
    w("| Verdict | **recommended** | possible later | not worth it | no |")
    w("")
    w("What a hand can reach (arm 450 + hand 80 (est.), arm root at the plate rim, plate underside at 534). Positive = reach to spare, mm:")
    w("")
    w("| Strategy | Arm root height | " + " | ".join(TARGETS) + " |")
    w("|---|---|---|---|")
    for k, v in ar["reach"].items():
        w(f"| {k} | {v['root_z']*1e3:.0f} | " + " | ".join(f"{int(round(v[t]*1e3)):+d}" for t in TARGETS) + " |")
    w("")
    rr = ar["reach"]; tg = "ground 200 ahead of the front feet"
    w(f"- Standing with a fixed neck the hands do not reach the ground ({rr['fixed neck, standing'][tg]*1e3:+.0f} mm). A 30 deg neck pitch gains "
      f"{(rr['neck pitch 30 (pivot 60 under the plate)'][tg]-rr['fixed neck, standing'][tg])*1e3:.0f} mm. A leg bow gains "
      f"{(rr['legs: play bow (front hips to 45 %)'][tg]-rr['fixed neck, standing'][tg])*1e3:.0f} mm and lying down {(rr['legs: lie down on the belly'][tg]-rr['fixed neck, standing'][tg])*1e3:.0f} mm. "
      "The legs do this job, plainly.")
    w(f"- Balance: a 30 deg neck lean moves the octopus CoM {ar['com_shift']['octo']*1e3:.0f} mm and the centaur CoM {ar['com_shift']['centaur']*1e3:.0f} mm "
      f"({ar['com_shift']['share_pts']:.0f} points of front/rear share). The legs can shift the body further than that.")
    w(f"- The bow hinge moves the octopus CoM {ar['bow_hinge']['com_fwd']*1e3:.0f} mm forward at 30 deg and puts {ar['bow_hinge']['front_share']:.0f} % of the weight on the front legs.")
    w(f"- What the legs cannot do for free: hold a bow. A play bow costs about {ar['leg_pose']['knee_hold']:.0f} N m at the knee against {ar['leg_pose']['knee_rated']:.1f} N m rated "
      f"({ar['leg_pose']['knee_motor']:.1f} N m at the CyberGear, which its maker allows for about 700 s). Lying down costs nothing. A self-locking bow hinge would hold "
      "forever, which is its one real argument.")
    w(f"- Yaw: the octopus has eight arms around it and four headings, so a torso twist adds little. The rotor motor could turn the body on the latched hub "
      f"(B only, not with horns), but it makes about {ar['yaw']['motor_T20A']:.1f} N m at 20 A (from KV 170), far below the 12 N m of arm work.")
    w(f"- A free gain worth more than any joint: sit the octopus lower. With the sheath ends allowed 86 mm below the belly (a keel), or with the bars "
      f"at the 108 stroke, the plate drops 86 mm, the tip angle goes from {cs_['fixed']['tip']:.1f} to {cs_['fixed, plate 86 lower (keel or dock stroke)']['tip']:.1f} deg and the hands reach the ground standing. "
      "This is a body-level choice for the integrator; the receiver is the same part.")
    w("")
    w("## 6. Structure, sealing, print layout")
    w("")
    w(f"The receiver is a bolted cartridge of three printed bodies. It stands {st['neck_above_body']*1e3:.0f} mm above the body top and runs through the body to the belly. "
      f"The bolt level is {-st['latch_below_body_top']*1e3:.0f} mm below the body top. Inside the body the sheaths need a half-width of {st['sheath_y_max_in_body']*1e3:.0f} mm "
      f"of the {BODY_W*500:.0f} available ({st['sheath_y_max']*1e3:.0f} mm at the shank level, which is above the body).")
    w("")
    w(f"Sheath inner section (radial x tangential, {N['sheath_clr']*1e3:.1f} mm clear of the seated blade): {st['sheath_top'][0]*1e3:.1f} x {st['sheath_top'][1]*1e3:.1f} under the funnel, "
      f"{st['sheath_eye'][0]*1e3:.1f} x {st['sheath_eye'][1]*1e3:.1f} at the bolt, {st['sheath_bottom'][0]*1e3:.1f} x {st['sheath_bottom'][1]*1e3:.1f} at the tip. Wall {N['sheath_wall']*1e3:.0f} mm. "
      "The taper means the blade runs free on the way in and is held along its whole length when seated.")
    w("")
    w("| Printed part | Qty | Material | Box mm | Orientation | Mass each g (est.) |")
    w("|---|---|---|---|---|---|")
    for nme, q, mat, box, ori, m in PRINT:
        w(f"| {nme} | {q} | {mat} | {box} | {ori} | {m} |")
    w("")
    w("| Bought part | Qty | Spec | Mass each g | USD each (est.) |")
    w("|---|---|---|---|---|")
    for nme, q, spec, m, u in BOM:
        w(f"| {nme} | {q} | {spec} | {m} | {u} |")
    w("")
    w(f"- Mass: printed {st['print_mass_no_cap']:.0f} g (without the storage cap), bought {st['bom_mass']:.0f} g, total {st['mass']:.2f} kg (est.). "
      f"The first pass allowed {st['first_pass_allowance']:.2f} kg for the neck. Part of the difference replaces body structure, because the sheath block is the body's centre block.")
    w(f"- Stress: the hardest-loaded pad carries {st['pad_force_worst']:.0f} N in the worst case, which puts {st['wall_stress_one_pad']/1e6:.1f} MPa in a 2 mm collar wall (PETG across layers 20 MPa, est.). Horn net section "
      f"{la['horn']['sigma_at_980']/1e6:.1f} MPa at 980 N. Wedge bar {la['horn']['wedge_bend_at_980']/1e6:.0f} MPa bending and {la['horn']['wedge_bearing_at_980']/1e6:.1f} MPa bearing at 980 N. "
      f"Bolt bore edge bearing capacity {la['bolt']['bore_bearing_cap']:.0f} N.")
    w("- Water and dirt: the sheaths are open tubes from the deck to the belly, so rain and grit fall through and the blade pushes debris out ahead of it. "
      "The cup floor slopes into the four mouths. The pin block sits on the collar above the drain level. Bolt bores open into the sheaths, so the "
      "centre column needs a drain hole in the belly cap, the Hall switches a conformal coat and the servo a splash cover. No IP rating is claimed.")
    w("- Cap: a TPU lid over the cup for storage and rain, with clearance pockets for the horns. It is not needed for walking.")
    w("")
    w("## For the overload monitor")
    w("")
    w("| Item | Rating | Load |")
    w("|---|---|---|")
    w(f"| Key servo STS3215 | 0.98 N m rated, 2.94 N m stall, 12 V | {ky['servo_load']:.2f} N m for {ky['t_move']:.1f} s per move; 0 at rest |")
    w(f"| Horn tie / octopus latch pin | about {EYE_CAP:.0f} N (est.) | {c('D', TR, 'tie_guest'):.0f} N trotting, {c('D', AW, 'tie_guest'):.0f} N arms working, {c('D', T3H, 'tie_guest'):.0f} N worst |")
    w(f"| Bar bolt / bar eyelet | about {la['bolt']['eyelet_cap_d4']:.0f} N (est.) | 0 N unless the horns fail |")
    w(f"| Rotor motor shaft (octopus) | {MOTOR['M_shaft']:.1f} N m, {MOTOR['axial_allow']:.0f} N axial (est.) | 0 in D |")
    w(f"| TPU pads | a few MPa (est.) | {st['p_cinched']/1e6:.3f} MPa cinched, {c('D', T3H, 'p', 1e-6):.2f} MPa worst |")
    w(f"| Power pins, per pole | {co['pole_rating']:.1f} A | {co['I_walk']:.1f} A walking share |")
    w("| Hall switches, 8 | 3.5 to 24 V, a few mA each | 5 V rail |")
    w("")
    w("## Interfaces assumed")
    w("")
    w(f"- Neck axis at x = {X_NECK*1e3:.0f}, plate underside at z = {Z_PLATE*1e3:.0f} above the ground, body top at {BODY_TOP*1e3:.0f}, belly at {BODY_BOT*1e3:.0f} (first pass, unchanged).")
    w(f"- Four sheaths pass through the body at (x, y) = ({X_NECK*1e3:.0f} +- 49.5, +- 49.5), turned 45 deg, to z = {(Z_PLATE+N['sheath_bot'])*1e3:.0f} ({(BODY_BOT-Z_PLATE-N['sheath_bot'])*1e3:.0f} mm proud of the belly). "
      "The belly needs four open slots under them and a 120 mm access hole for the belly cap and T-key.")
    w("- The cartridge bolts to the body top with 8 x M5 and is steadied at the belly. The centre column (r 58) is taken by the key shaft, cams and servo.")
    w("- Supply: 12 V servo bus for one STS3215, 5 V for eight Hall switches and two micro switches, CAN to the horse computer.")
    w("- The horse levels the collar to about 2 deg before a dock from the air.")
    w("")
    w("## Open items, ranked")
    w("")
    w("1. Guest socket facts on the octopus: mouth flush and open at the plate underside, pin level +9, pin from the outboard wall, pin spring force, pin offset from mid chord. Option D stands on these.")
    w("2. Plate underside free at the eight pad positions and rim bare at the four post positions (arm roots are not modelled).")
    w(f"3. Plate height: 534 as now, or 86 lower by a keel or by docking at the 108 stroke. Gains {cs_['fixed, plate 86 lower (keel or dock stroke)']['d_tip']:.1f} deg of tip angle and ground reach. Integrator's call.")
    w("4. Real blade twist and section along the span, for the sheath shape.")
    w(f"5. Wedge friction: bench test on printed parts to fix the spring and the preload ({ci['mu0.30']['P_total']:.0f} to {ci['mu0.10']['P_total']:.0f} N over friction 0.3 to 0.1).")
    w("6. Rotor motor: bearing spacing, shaft steel and how the bell is retained in pull, to firm up the allowables (matters for B, for drone-to-drone docking, and as the backup path in D).")
    w("7. Elevator: force it can hold while the bars act as probes, and hub parking accuracy.")
    w("8. A dead octopus cannot be taken off by the horse alone: the octopus needs a manual release for its own pins.")
    w("9. Contacts: pad blocks on the octopus and the ideal-diode stage are not selected.")
    w("")
    w("## What is estimated or not checked")
    w("")
    w("- All loads come from a rigid-plate spring model with estimated stiffness. No FEA, no CAD, no collision check in 3D.")
    w("- Octopus CoM heights (60 and 150 mm), arm work moment (12 N m), eyelet capacity (980 N), elevator cinch (60 N) are the brief's estimates.")
    w("- Blade pitch along the span is my estimate; only \"up to 9 deg\" is given.")
    w("- Rotor motor allowables rest on an assumed 20 mm bearing spacing and a 400 MPa shaft allowable.")
    w("- Friction values (TPU 0.6, wedge 0.1 to 0.3), spring designs and Hall field values are calculated, not tested. Springs are sized by formula; catalogue parts are not picked.")
    w("- Masses are volume guesses. Prices other than the Hall switch and the Adafruit connector are guesses.")
    w("- The Mill-Max part number, the Adafruit magnetic connector rating and the STS3215 back-drive torque were not verified.")
    w("- Print strength across layers and creep of TPU and PA-CF under the standing preload are not checked.")
    w("- Leg pose ranges and the knee torque in a bow come from the first-pass leg numbers, not from the leg study.")
    w("- The Actuonix L16 figures are read from its datasheet table; the stroke and gear pairing should be confirmed before ordering.")
    w("- The 3D sketches are simplified stand-ins. The 2D sections are drawn to scale from the script's dimensions.")
    w("")
    w("## Sources for the real parts")
    w("")
    for k, u in SRC.items():
        w(f"- {k}: {u}")
    w("")
    open(os.path.join(OUT, "neck.md"), "w").write("\n".join(A))
    print("wrote", os.path.join(OUT, "neck.md"))



def write_done(S):
    L, la, ca, ar, st = S["loads"], S["latch"], S["capture"], S["artic"], S["struct"]
    ci, ky = la["cinch"], la["key"]; T3H = "3 g tip-over, arms high"; tg = "ground 200 ahead of the front feet"
    D = L["D"]["cases"][T3H]; B = L["B"]["cases"]
    t = f"""# DONE: neck / withers

**Recommended design**
- Receiver D: plate on eight TPU pads (r 100 to 112); four bars slide the full 194 mm into tapered sheaths (buried {st['buried']*1e3:.0f} mm); four draw horns rise {N['horn_tip_z']*1e3:.0f} mm into the octopus's guest sockets.
- Mutual lock, no power: octopus pins hold the horse's horns; four dia 4 horse bolts pass through the bar eyelets; 8 deg self-locking wedges cinch each horn.
- One key shaft (STS3215, two cams): 0 deg locked, 45 un-cinched, 80 free. T-key under the belly.
- Capture: bars lead as probes at the 108 stroke; mouths catch +-{ca['offset_alone']*1e3:.0f} mm; final +-{ca['final']['offset']*1e3:.1f} mm.
- Neck fixed; legs bow, level and lean. Contacts (4 x 9 A + 3 signal) optional later.

**Key numbers**
- Preload {ci['mu0.15']['P_total']:.0f} N ({ci['mu0.30']['P_total']:.0f} to {ci['mu0.10']['P_total']:.0f}). Worst horn tie {D['tie_guest']:.0f} N of about 980 N.
- Rotor shaft: 0 in D; B gives {B['3 g tip-over, arms low']['m_mom']:.1f} to {B[T3H]['m_mom']:.1f} N m against {MOTOR['M_shaft']:.1f} N m (est.).
- Key torque {ky['T_uncinch']:.2f} N m of {ky['shaft_rated']:.2f} rated; manual {ky['manual_T']:.1f} N m.
- Hand reach to the ground: fixed {ar['reach']['fixed neck, standing'][tg]*1e3:+.0f} mm, neck pitch 30 deg {ar['reach']['neck pitch 30 (pivot 60 under the plate)'][tg]*1e3:+.0f} mm, leg bow {ar['reach']['legs: play bow (front hips to 45 %)'][tg]*1e3:+.0f} mm.
- Mass {st['mass']:.2f} kg (est.; first pass {st['first_pass_allowance']:.2f}).

**Needed from the others**
- Octopus: no hardware change. Confirm guest sockets (open underside, pin at z +9, outboard) and free underside at pad and post positions. Add a mount routine.
- Body: four sheaths at ({X_NECK*1e3:.0f} +- 49.5, +- 49.5), half-width {st['sheath_y_max_in_body']*1e3:.0f} mm, open at the belly; 8 x M5 flange; 120 mm belly access.
- Integrator: plate at 534 or 86 lower ({ar['cost']['fixed, plate 86 lower (keel or dock stroke)']['d_tip']:+.1f} deg tip angle).
- Legs: level the collar to 2 deg for docking.

**Files**: neck_study.py, neck.json, neck.md, neck_1_receivers.png, neck_2_latch.png, neck_3_articulation.png, neck_4_recommended.png, DONE.md
"""
    open(os.path.join(OUT, "DONE.md"), "w").write(t)
    print("wrote", os.path.join(OUT, "DONE.md"), len(t.split()), "words")


class Enc(json.JSONEncoder):
    def default(self, o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating, np.integer, np.bool_)):
            return o.item()
        return super().default(o)


if __name__ == "__main__":
    S = numbers()
    json.dump(S, open(os.path.join(OUT, "neck.json"), "w"), indent=1, cls=Enc)
    report(S)
    sheet1(S); sheet2(S); sheet3(S); sheet4(S)
    write_md(S); write_done(S)
