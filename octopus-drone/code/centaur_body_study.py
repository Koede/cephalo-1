"""Equo-1 body study (2026-11-14): spine frame, balance trim, power and electronics for the centaur's horse.
Design study only: hand estimates and a small 3D beam model, no CAD, no sim.  Single source of every number in body.md.
    python3 body_study.py   ->  body.json, body_frame.png, body_trim.png, body_power.png, body_layout.png   (about 20 s)
SI units in code (m, kg, N, N m, Pa); mm in the docs.  Horse frame: x forward, y left, z up, origin on the ground under
the middle of the front hip line.  "d" = distance behind the front hip line (d = -x).
Everything marked est. is an estimate.  Octopus and baseline horse numbers come from ../BRIEF.md and ../../centaur_study.py
(the three leg functions below are copied from it, as the brief asks, so this file runs alone).
"""
import json, os, sys
import numpy as np

sys.path.insert(0, "/home/claude/octodrone")
import sk3d
import warnings
import matplotlib.pyplot as plt
warnings.filterwarnings("ignore", category=RuntimeWarning, module="mpl_toolkits")      # harmless projection overflow from the 2D callouts
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle, Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
G = 9.81
R = {}                      # every number the .md uses goes in here -> body.json

# =====================================================================================================================
# 0. Given (brief)
# =====================================================================================================================
OCTO_M = 12.81; D_NECK = 0.110; Z_PLATE = 0.534; OCTO_COM_Z = Z_PLATE + 0.060
L_HIP = 0.440; L1 = L2 = 0.190; H_HIP = 0.95 * (L1 + L2); Y_FOOT = 0.170; STRIDE = 0.140
R_SOCK = 0.070                                   # neck sockets: 4 on r 70 about the neck axis, turned 45 deg
SOCK_XY = [(-D_NECK + R_SOCK * np.cos(np.radians(a)), R_SOCK * np.sin(np.radians(a))) for a in (45, 135, 225, 315)]
Z_BELLY = 0.310                                  # bar tips at full stroke (brief: sockets end at the belly)
PACK = dict(m=0.81, L=0.155, w=0.050, h=0.045, Wh=5.0 * 22.2, r=0.019)      # octopus pack (brief)
V_MIN, V_NOM, V_MAX = 19.8, 22.2, 25.2

# verified actuator data (Xiaomi CyberGear manual, fetched 2026-11-14, see body.md sources)
CG = dict(v_lo=16.0, v_hi=28.0, kt=0.87, r_ll=0.45, i_rated_pk=6.5, i_peak_pk=23.0, t_rated=4.0, t_peak=12.0,
          standby_A=0.018, m=0.317, warn_C=75.0, fault_C=80.0,
          overload=[(12, 28), (11, 45), (10, 60), (9, 90), (8, 160), (7, 320), (6, 700), (5, 1800), (4.5, 2500)])
KNEE_RATIO, BELT_EFF = 2.0, 0.95                 # baseline leg option G: knee through a 2:1 belt (legs agent may change)

# material values.  Project values: PA-CF 80 MPa, bearing 60 MPa, across layers 20 MPa.  The rest are est.
E_CF, G_CF = 90e9, 4.5e9                         # 0/90 roll-wrapped tube along its axis, shear (est.; seller gives none)
S_CF, TAU_CF = 250e6, 30e6                       # allowables used for the tube: bending, torsion shear (est.)
E_PA, G_PA = 5.0e9, 1.9e9                        # printed PA-CF in the layer plane (est.)
S_PA, S_PA_Z, S_BEAR = 80e6, 20e6, 60e6
E_PL, G_PL = 55e9, 4.0e9                         # 0/90 woven carbon plate (est.)
TUBE = dict(od=0.025, id=0.022, kg_m=0.178, usd_m=37.0)      # Easy Composites 25 x 22 roll wrapped (verified size, mass)


def tube_sec(od, idd):
    A = np.pi / 4 * (od ** 2 - idd ** 2); I = np.pi / 64 * (od ** 4 - idd ** 4)
    return dict(A=A, Iy=I, Iz=I, J=2 * I, c=od / 2, kind="tube")


def box_sec(b, h, t):
    """Hollow printed box: b along local y, h along local z, wall t.  Iy = bending that deflects along z."""
    A = b * h - (b - 2 * t) * (h - 2 * t)
    Iy = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12
    Iz = (h * b ** 3 - (h - 2 * t) * (b - 2 * t) ** 3) / 12
    J = 4 * ((b - t) * (h - t)) ** 2 * t / (2 * (b - t + h - t))
    return dict(A=A, Iy=Iy, Iz=Iz, J=J, c=max(b, h) / 2, cy=b / 2, cz=h / 2, kind="box")


def plate_sec(b, t):
    """Flat plate strip: width b along local y, thickness t along local z."""
    return dict(A=b * t, Iy=b * t ** 3 / 12, Iz=t * b ** 3 / 12, J=b * t ** 3 / 3, c=b / 2, cy=b / 2, cz=t / 2, kind="plate",
                As_y=5 / 6 * b * t)


# =====================================================================================================================
# 1. Recommended body: geometry (the "keel ladder")
# =====================================================================================================================
Y_TUBE, Z_TUBE = 0.068, 0.280                    # two keel tubes under everything, also the sled rails
TUBE_X = (0.024, -0.466)                         # 490 long: both cut from one 1 m tube
Y_FACE = 0.115                                   # hip module bolt face on each girdle end (interface to the legs)
YOKE_Z = H_HIP
D_CRADLE = (0.055, 0.150)                        # withers: a cradle beam (front) and two saddles (rear) under the neck block
SLED = dict(c_fwd=0.203, c_aft=0.383, base=0.070, shoe=0.025, off2=0.0, off4=-0.009, m_tray=0.13,
            z_pack=0.280, lead=0.002, d_screw=0.008, d_root=0.0062, d_pitch=0.0070, screw_len=0.250,
            servo_rpm=60.0 / (0.222 * 6), ratio=3.0, mu=0.15, m_drive=0.221, loop_r=0.020)
SLED["travel"] = SLED["c_aft"] - SLED["c_fwd"]
LEG_M = 0.30 + 0.06 + 3 * CG["m"] + 0.03         # per leg: structure + knee belt + 3 CyberGear + foot (baseline G)


def mass_table(n_packs=2, c=None, docked=True, tail=None, d_neck=D_NECK):
    """Itemised masses: (name, kg, d behind the front hips, z, note).  c = sled bushing-base centre (d)."""
    c = SLED["c_aft"] if c is None else c
    d_p = c + (SLED["off2"] if n_packs <= 2 else SLED["off4"])
    L_t = TUBE_X[0] - TUBE_X[1]
    T = [("legs front (2)", 2 * LEG_M, 0.0, 0.310, "0.30 structure + 0.06 belt + 3 x 0.317 + 0.03 foot each (baseline G)"),
         ("legs rear (2)", 2 * LEG_M, L_HIP, 0.310, "same"),
         ("keel tubes (2)", 2 * L_t * TUBE["kg_m"], -(TUBE_X[0] + TUBE_X[1]) / 2, Z_TUBE, "25 x 22 x 490, 178 g/m (verified)"),
         ("girdle front", 0.15, 0.0, 0.340, "PA-CF, est."),
         ("girdle rear", 0.15, L_HIP, 0.340, "PA-CF, est."),
         ("withers cradle + 2 saddles", 0.10, d_neck - 0.0075, 0.295, "PA-CF, est."),
         ("neck socket block", 0.35, d_neck, 0.420, "brief (neck agent's part)"),
         ("deck + lid", 0.08, 0.305, 0.350, "PETG, est."),
         ("handle tube + mounts", 0.04, 0.320, 0.425, "16 x 14 tube, est."),
         ("fasteners", 0.08, 0.220, 0.330, "est."),
         ("sled tray, shoes, nut", SLED["m_tray"] * (1 if n_packs <= 2 else 1.6), d_p, 0.285, "PETG, est."),
         ("sled drive", SLED["m_drive"], 0.430, 0.325, "screw 76 g, nut, 2 x 608, STS3215, belt, mount (est.)"),
         ("electronics", 0.25, 0.310, 0.360, "est."),
         ("wiring + connectors", 0.25, 0.220, 0.330, "est."),
         ("fairings + skids", 0.20, 0.220, 0.360, "PETG 1.2 mm + TPU, est."),
         (f"packs ({n_packs})", n_packs * PACK["m"], d_p, SLED["z_pack"], "6S 5000 mAh, 0.81 kg each (brief)")]
    if tail:
        T.append(("tail ballast", tail[0], tail[1], 0.36, "est."))
    if docked:
        T.append(("octopus", OCTO_M, d_neck, OCTO_COM_Z, "brief"))
    return T


def com(T):
    m = sum(t[1] for t in T)
    return m, sum(t[1] * t[2] for t in T) / m, sum(t[1] * t[3] for t in T) / m


def share(T, L=L_HIP, d0=0.0):
    """Front-leg share of the weight.  d0 shifts the front hip line forward (wheelbase L grows by the same amount)."""
    m, d, z = com(T)
    return 1 - (d + d0) / (L + d0)


# =====================================================================================================================
# 2. Leg loads (copied from centaur_study.py: plain 2-link leg, vertical foot force; conservative)
# =====================================================================================================================
def knee_xz(x, H, sign=1.0):
    d = np.hypot(x, H); a = (L1 ** 2 - L2 ** 2 + d ** 2) / (2 * d); h = np.sqrt(max(L1 ** 2 - a ** 2, 0.0))
    u = np.array([x, -H]) / d; n = np.array([H, x]) / d * sign
    return a * u + h * n


def stance(F, H=H_HIP, stride=STRIDE):
    xs = np.linspace(stride / 2, -stride / 2, 41)
    th = np.array([F * x for x in xs]); tk = np.array([F * (x - knee_xz(x, H)[0]) for x in xs])
    return np.abs(th), np.abs(tk)


def leg_case(m_tot, sh):
    """Joint torques of ONE leg of the pair that carries the share `sh`: {gait: {joint: (rms, peak)}}."""
    W = m_tot * G; Ff = sh * W; haa_arm = 0.015 + 0.05 * H_HIP; res = {}
    th, tk = stance(Ff / 2, stride=0.0)
    res["stand"] = dict(hfe=(th.max(), th.max()), kfe=(tk.max(), tk.max()), haa=(Ff / 2 * 0.015,) * 2)
    th1, tk1 = stance(Ff); th2, tk2 = stance(Ff / 2)
    rw = lambda a, b: np.sqrt(0.75 * (np.mean(a ** 2) / 3 + 2 * np.mean(b ** 2) / 3))
    res["walk"] = dict(hfe=(rw(th1, th2), 1.2 * th1.max()), kfe=(rw(tk1, tk2), 1.2 * tk1.max()),
                       haa=(np.sqrt(0.75 * (1 / 3 + 2 / 12)) * Ff * haa_arm, 1.2 * Ff * haa_arm))
    res["trot"] = dict(hfe=(np.sqrt(0.5 * np.mean(th1 ** 2)), 1.4 * th1.max()), kfe=(np.sqrt(0.5 * np.mean(tk1 ** 2)), 1.4 * tk1.max()),
                       haa=(np.sqrt(0.5) * Ff * haa_arm, 1.4 * Ff * haa_arm))
    th, tk = stance(Ff / 2, H=0.45 * (L1 + L2), stride=0.0)
    res["get up"] = dict(hfe=(0.0, th.max()), kfe=(0.0, tk.max()), haa=(0.0, Ff / 2 * 0.015))
    return res


# =====================================================================================================================
# 3. Trim study
# =====================================================================================================================
def trim_study():
    out = {}
    T2a = mass_table(2, docked=False); m_h2 = com(T2a)[0]
    nopack = [t for t in mass_table(2, docked=False) if not t[0].startswith("packs") and not t[0].startswith("sled tray")]
    m0, d0, z0 = com(nopack)
    out["horse_no_packs"] = dict(m=m0, d=d0, z=z0)
    out["leg_mass_assumed"] = LEG_M

    def sh(n, c, docked, **kw):
        return share(mass_table(n, c, docked, **kw))

    def c_for(n, target, docked):
        """Sled position (bushing-base centre d) that gives the target share; may lie outside the body."""
        a, b = sh(n, 0.0, docked), sh(n, 1.0, docked)
        return (target - a) / (b - a)

    opts = {}
    def hfe_peak(T):
        m, d, z = com(T); return leg_case(m, 1 - d / L_HIP)["trot"]["hfe"][1]

    def add(key, what, n, c_d, c_a, extra_m=0.0, act="none", **kw):
        Td = mass_table(n, c_d, True, **kw); Ta = mass_table(n, c_a, False, **kw)
        md, dd, zd = com(Td); ma, da, za = com(Ta)
        opts[key] = dict(what=what, n_packs=n, c_docked=c_d, c_alone=c_a, m_horse=ma, m_centaur=md,
                         share_docked=share(Td), share_alone=share(Ta),
                         front_foot_trot=share(Td) * md * G, rear_foot_trot=(1 - share(Td)) * md * G,
                         front_hfe_peak=hfe_peak(Td), extra_mass=extra_m, actuator=act, zc_docked=zd, dc_docked=dd)

    off2 = SLED["off2"]; drive = SLED["m_tray"] + SLED["m_drive"]
    add("F1 fixed, mid body", "2 packs fixed where the horse alone balances", 2, SLED["c_fwd"], SLED["c_fwd"])
    add("F2 fixed, croup", "2 packs fixed fully aft, no mechanism", 2, SLED["c_aft"], SLED["c_aft"])
    add("S2 sled, 2 packs", "2 packs on the keel sled", 2, SLED["c_aft"], SLED["c_fwd"], drive, "STS3215 + Tr8x2")
    add("S4 sled, 4 packs", "4 packs on the same sled (2 are octopus spares)", 4, SLED["c_aft"], SLED["c_fwd"], drive + 2 * PACK["m"] + 0.08, "STS3215 + Tr8x2")
    add("T1 counterweight tail", "F2 plus 0.5 kg on a boom 250 mm behind the rear hips", 2, SLED["c_aft"], SLED["c_aft"], 0.55, tail=(0.5, L_HIP + 0.25))
    add("T2 packs in a swing tail", "2 packs on a 250 mm arm at the croup: back when docked, folded forward alone", 2, 0.744 - off2, 0.244 - off2, 0.35, "CyberGear + 3:1 belt, holds 4.2 N m")
    add("S2 + neck at 150", "S2 with the neck axis 40 mm further back (integration change)", 2, SLED["c_aft"], SLED["c_fwd"], drive, "STS3215 + Tr8x2", d_neck=0.150)
    add("S4 + neck at 150", "S4 with the neck axis 40 mm further back", 4, SLED["c_aft"], SLED["c_fwd"], drive + 2 * PACK["m"] + 0.08, "STS3215 + Tr8x2", d_neck=0.150)
    out["options"] = opts
    # geometric options (not mine alone to choose): neck setback, hips moved, stance offset
    geo = {}
    for dn in (0.110, 0.130, 0.150, 0.170):
        geo[f"neck at {dn*1e3:.0f}"] = dict(S2=sh(2, SLED["c_aft"], True, d_neck=dn), S4=sh(4, SLED["c_aft"], True, d_neck=dn),
                                            hfe_peak_S2=hfe_peak(mass_table(2, SLED["c_aft"], True, d_neck=dn)))
    out["neck_setback"] = geo
    Td = mass_table(2, SLED["c_aft"], True); md, dd, zd = com(Td)
    out["per_10mm_neck"] = OCTO_M / md * 0.010 / L_HIP
    out["hips_moved"] = {f"{int(s*1e3)}": dict(share=share(Td, L_HIP, s), wheelbase=L_HIP + s) for s in (0.0, 0.02, 0.04, 0.06)}
    # stance offset by the legs: all four feet stand `e` ahead of their hips
    so = {}
    for e in (0.0, 0.015, 0.030, 0.045):
        s_ = 1 - (dd + e) / L_HIP
        Ff = s_ * md * G / 2
        tau = Ff * e                                             # hip pitch torque held, per front leg
        so[f"{int(e*1e3)}"] = dict(share=s_, hip_torque_front=tau, copper_W_front=1.5 * CG["r_ll"] * (tau / CG["kt"]) ** 2,
                                   hfe_peak_trot=1.4 * s_ * md * G * (STRIDE / 2 + e))
    out["stance_offset"] = so
    # travel needed for the targets of the task
    need = {}
    for n in (2, 4):
        cd58, cd52, ca50 = c_for(n, 0.58, True), c_for(n, 0.52, True), c_for(n, 0.50, False)
        need[str(n)] = dict(c_docked_58=cd58, c_docked_52=cd52, c_alone_50=ca50, travel_58=cd58 - ca50, travel_52=cd52 - ca50,
                            per_100mm_docked=(sh(n, 0.4, True) - sh(n, 0.5, True)), per_100mm_alone=(sh(n, 0.4, False) - sh(n, 0.5, False)),
                            share_docked_at_stops=(sh(n, SLED["c_fwd"], True), sh(n, SLED["c_aft"], True)),
                            share_alone_at_stops=(sh(n, SLED["c_fwd"], False), sh(n, SLED["c_aft"], False)))
    out["travel_needed"] = need
    # what the sled is worth against events that move the CoM (N m of trim moment about the CoM)
    ev = dict(sled2=2 * PACK["m"] * G * SLED["travel"], sled4=4 * PACK["m"] * G * SLED["travel"],
              arms_forward=12.0, slope_10deg=md * G * zd * np.tan(np.radians(10)), octopus_lands=OCTO_M * G * (dd - D_NECK))
    out["trim_moments"] = ev
    return out


def sled_study(n_worst=4):
    s = SLED; o = {}
    lam = np.arctan(s["lead"] / (np.pi * s["d_pitch"]))                       # lead angle
    phi = np.arctan(s["mu"] / np.cos(np.radians(15)))                         # friction angle, 30 deg trapezoid
    eta = np.tan(lam) / np.tan(lam + phi)
    o.update(lead_angle=np.degrees(lam), friction_angle=np.degrees(phi), efficiency=eta, self_locking=bool(phi > lam),
             mu_min_lock=np.tan(lam) * np.cos(np.radians(15)))
    rpm = s["servo_rpm"] * s["ratio"]; v = rpm / 60 * s["lead"]
    o.update(screw_rpm=rpm, speed=v, time_full=s["travel"] / v, time_direct=s["travel"] / (s["servo_rpm"] / 60 * s["lead"]),
             turns=s["travel"] / s["lead"])
    for n in (2, 4):
        m = n * PACK["m"] + s["m_tray"] * (1 if n == 2 else 1.6)
        thrust = lambda F: F * s["lead"] / (2 * np.pi * eta)                # screw torque to push F
        F_fric = 0.25 * m * G                                                # printed shoes on carbon, mu 0.25 (est.)
        F_slope = m * G * np.sin(np.radians(15))
        F_move = F_fric + F_slope
        cases = {"2.5 g landing, level": dict(rail_z=2.5 * m * G, screw=0.0),
                 "2.5 g landing, kneeling 23 deg": dict(rail_z=2.5 * m * G * np.cos(np.radians(23)), screw=2.5 * m * G * np.sin(np.radians(23))),
                 "3 g side hit": dict(rail_y=3 * m * G, screw=0.0),
                 "1 g hard stop": dict(rail_z=m * G, screw=m * G),
                 "3 g nose-on crash (est.)": dict(rail_z=m * G, screw=3 * m * G)}
        o[f"m{n}"] = dict(m=m, F_move=F_move, T_screw_move=thrust(F_move), T_servo_move=thrust(F_move) * s["ratio"] / 0.95,
                          cases=cases, shoe_load_landing=2.5 * m * G / 4, shoe_load_side=3 * m * G / 2)
    # capacities
    I_root = np.pi * s["d_root"] ** 4 / 64
    o["buckling"] = np.pi ** 2 * 193e9 * I_root / (0.7 * s["screw_len"]) ** 2          # fixed-pinned
    thread_area = np.pi * s["d_pitch"] * 0.001 * (0.015 / 0.002)                        # 15 mm brass nut, 1 mm flank
    o["nut_pressure_limit"] = 5e6                                                         # est. for slow brass on steel
    o["nut_rating"] = o["nut_pressure_limit"] * thread_area
    o["bearing_608_C0"] = 1370.0                                                          # catalogue value (not fetched)
    o["servo_thrust_stall"] = (2.94 / s["ratio"] * 0.95) * 2 * np.pi * eta / s["lead"]
    o["servo_torque_limit"] = 0.5; o["thrust_at_limit"] = (0.5 / s["ratio"] * 0.95) * 2 * np.pi * eta / s["lead"]
    # shoes: printed split bushing 20 long on a 25 tube
    o["shoe_area"] = 0.025 * 0.020
    o["shoe_pressure_landing"] = o["m4"]["shoe_load_landing"] / o["shoe_area"]
    o["shoe_pressure_side"] = o["m4"]["shoe_load_side"] / o["shoe_area"]
    o["shoe_limit"] = 5e6                                                                 # PETG on carbon, slow (est.)
    # cable loop
    o["loop_len"] = s["travel"] / 2 + np.pi * s["loop_r"] + 0.04
    o["loop_height"] = 2 * s["loop_r"] + 0.0045
    return o


# =====================================================================================================================
# 4. 3D beam model (Euler/Timoshenko frame elements) with inertia relief
# =====================================================================================================================
class Frame:
    def __init__(self):
        self.P, self.E, self.M, self.names = [], [], [], {}

    def node(self, name, p):
        if name in self.names:
            return self.names[name]
        self.P.append(np.asarray(p, float)); self.names[name] = len(self.P) - 1
        return self.names[name]

    def beam(self, a, b, sec, E, Gm, ref=(0, 0, 1), tag="", rigid=False):
        a = self.names[a] if isinstance(a, str) else a; b = self.names[b] if isinstance(b, str) else b
        self.E.append(dict(a=a, b=b, sec=sec, E=E, G=Gm, ref=np.asarray(ref, float), tag=tag, rigid=rigid))

    def rigid(self, a, b, tag="rigid"):
        self.beam(a, b, RIGID, 200e9, 80e9, ref=(0.3, 0.5, 0.8), tag=tag, rigid=True)

    def mass(self, node, m):
        node = self.names[node] if isinstance(node, str) else node
        self.M.append((node, m))

    def _T(self, e):
        p0, p1 = self.P[e["a"]], self.P[e["b"]]; L = np.linalg.norm(p1 - p0); ex = (p1 - p0) / L
        r = e["ref"]
        if abs(ex @ r) / np.linalg.norm(r) > 0.95:
            r = np.array([0.0, 1.0, 0.0]) if abs(ex[1]) < 0.9 else np.array([1.0, 0, 0])
        ez = r - (r @ ex) * ex; ez /= np.linalg.norm(ez); ey = np.cross(ez, ex)
        Rm = np.vstack([ex, ey, ez]); T = np.zeros((12, 12))
        for i in range(4):
            T[3 * i:3 * i + 3, 3 * i:3 * i + 3] = Rm
        return T, L

    def _k(self, e, L):
        s, E, Gm = e["sec"], e["E"], e["G"]; k = np.zeros((12, 12))
        EA = E * s["A"] / L; GJ = Gm * s["J"] / L
        k[0, 0] = k[6, 6] = EA; k[0, 6] = k[6, 0] = -EA; k[3, 3] = k[9, 9] = GJ; k[3, 9] = k[9, 3] = -GJ
        As = s.get("As_y")
        phi_v = 12 * E * s["Iz"] / (Gm * As * L ** 2) if As else 0.0        # shear only where it matters (plates)
        EI = E * s["Iz"]; a = 12 * EI / L ** 3 / (1 + phi_v); b = 6 * EI / L ** 2 / (1 + phi_v)
        c = (4 + phi_v) * EI / L / (1 + phi_v); d = (2 - phi_v) * EI / L / (1 + phi_v)
        for (i, j, v) in [(1, 1, a), (1, 5, b), (1, 7, -a), (1, 11, b), (5, 5, c), (5, 7, -b), (5, 11, d), (7, 7, a), (7, 11, -b), (11, 11, c)]:
            k[i, j] = v; k[j, i] = v
        EI = E * s["Iy"]; a = 12 * EI / L ** 3; b = 6 * EI / L ** 2; c = 4 * EI / L; d = 2 * EI / L
        for (i, j, v) in [(2, 2, a), (2, 4, -b), (2, 8, -a), (2, 10, -b), (4, 4, c), (4, 8, b), (4, 10, d), (8, 8, a), (8, 10, b), (10, 10, c)]:
            k[i, j] = v; k[j, i] = v
        return k

    def solve(self, forces, grav=(0, 0, -G), pin=None):
        """forces: {node name: (Fx, Fy, Fz, Mx, My, Mz)} external.  Gravity/inertia by inertia relief: the masses get
        the rigid-body acceleration that balances the external forces, so the load set is self-equilibrated."""
        n = len(self.P); K = np.zeros((6 * n, 6 * n)); self._el = []
        for e in self.E:
            T, L = self._T(e); k = self._k(e, L); kg = T.T @ k @ T
            idx = np.r_[6 * e["a"]:6 * e["a"] + 6, 6 * e["b"]:6 * e["b"] + 6]
            K[np.ix_(idx, idx)] += kg; self._el.append((e, T, k, idx))
        f = np.zeros(6 * n)
        for nm, F in forces.items():
            i = self.names[nm]; f[6 * i:6 * i + 6] += np.asarray(F, float)
        mt = sum(m for _, m in self.M); pc = sum(m * self.P[i] for i, m in self.M) / mt
        Ft = sum(f[6 * i:6 * i + 3] for i in range(n)); Mt = np.zeros(3)
        for i in range(n):
            Mt += np.cross(self.P[i] - pc, f[6 * i:6 * i + 3]) + f[6 * i + 3:6 * i + 6]
        I = np.zeros((3, 3))
        for i, m in self.M:
            r = self.P[i] - pc; I += m * ((r @ r) * np.eye(3) - np.outer(r, r))
        I += np.eye(3) * 1e-9
        g = np.asarray(grav, float); a0 = Ft / mt + g; al = np.linalg.solve(I, Mt)
        for i, m in self.M:
            acc = a0 + np.cross(al, self.P[i] - pc)
            f[6 * i:6 * i + 3] += m * (g - acc)
        pin = self.names[pin] if isinstance(pin, str) else (pin if pin is not None else 0)
        free = np.array([j for j in range(6 * n) if j // 6 != pin])
        u = np.zeros(6 * n); u[free] = np.linalg.solve(K[np.ix_(free, free)], f[free])
        resid = np.abs(K[6 * pin:6 * pin + 6] @ u - f[6 * pin:6 * pin + 6]).max()
        self.u = u; self.resid = resid; self.acc = (a0, al)
        return u

    def end_forces(self, k_el):
        e, T, k, idx = self._el[k_el]
        return k @ (T @ self.u[idx])                      # local: [N, Vy, Vz, T, My, Mz] at a, then at b

    def stresses(self):
        out = []
        for i, (e, T, k, idx) in enumerate(self._el):
            if e["rigid"]:
                continue
            fl = self.end_forces(i); s = e["sec"]; best = dict(sig=0.0, tau=0.0)
            for o in (0, 6):
                N, Vy, Vz, Tq, My, Mz = fl[o:o + 6]
                if s["kind"] == "tube":
                    sig = abs(N) / s["A"] + np.hypot(My, Mz) * s["c"] / s["Iy"]
                    tau = abs(Tq) * s["c"] / s["J"] + 2 * np.hypot(Vy, Vz) / s["A"]
                else:
                    sig = abs(N) / s["A"] + abs(My) * s["cz"] / s["Iy"] + abs(Mz) * s["cy"] / s["Iz"]
                    tau = abs(Tq) / (2 * max(s["J"], 1e-18) / (s["cy"] + s["cz"])) * 0.5 + 1.5 * np.hypot(Vy, Vz) / s["A"]
                best["sig"] = max(best["sig"], sig); best["tau"] = max(best["tau"], tau)
            out.append(dict(tag=e["tag"], kind=s["kind"], sig=best["sig"], tau=best["tau"], f=fl))
        return out

    def relative(self, node, refs):
        """Displacement and rotation of `node` after removing the best-fit rigid motion of the `refs` nodes."""
        A, b = [], []
        for r in refs:
            i = self.names[r]; p = self.P[i]
            for ax in range(3):
                row = np.zeros(6); row[ax] = 1.0
                cr = np.zeros((3, 3)); cr[0] = [0, p[2], -p[1]]; cr[1] = [-p[2], 0, p[0]]; cr[2] = [p[1], -p[0], 0]
                row[3:] = cr[ax]; A.append(row); b.append(self.u[6 * i + ax])
        x = np.linalg.lstsq(np.array(A), np.array(b), rcond=None)[0]; t, th = x[:3], x[3:]
        i = self.names[node]; p = self.P[i]
        return self.u[6 * i:6 * i + 3] - (t + np.cross(th, p)), self.u[6 * i + 3:6 * i + 6] - th


RIGID = dict(A=3e-3, Iy=3e-6, Iz=3e-6, J=6e-6, c=0.03, kind="rigid")


def fe_selftest():
    """Cantilever tube, tip load and tip torque, against the textbook formulas (two elements, pinned at the root)."""
    fr = Frame(); sec = tube_sec(0.025, 0.022); L = 0.3
    for i, x in enumerate((0, L / 2, L)):
        fr.node(f"n{i}", (x, 0, 0))
    fr.beam("n0", "n1", sec, E_CF, G_CF); fr.beam("n1", "n2", sec, E_CF, G_CF)
    fr.mass("n0", 1e6)                                   # a huge mass at the root takes the reaction (inertia relief)
    fr.solve({"n2": (0, 0, -10.0, 2.0, 0, 0)}, grav=(0, 0, 0), pin="n0")
    w = -fr.u[6 * 2 + 2]; tw = fr.u[6 * 2 + 3]
    w0 = 10.0 * L ** 3 / (3 * E_CF * sec["Iy"]); t0 = 2.0 * L / (G_CF * sec["J"])
    assert abs(w / w0 - 1) < 1e-3 and abs(tw / t0 - 1) < 1e-3, (w, w0, tw, t0)
    return dict(tip=w, tip_formula=w0, twist=tw, twist_formula=t0)
SEC_TUBE = tube_sec(TUBE["od"], TUBE["id"])
SEC_POST = box_sec(0.040, 0.024, 0.003)        # girdle post: 40 along x, 24 along y
SEC_YOKE = box_sec(0.040, 0.030, 0.003)        # girdle yoke: 40 along x, 30 along z
SEC_CRADLE = box_sec(0.040, 0.026, 0.003)
HIPS = ["hipFL", "hipFR", "hipRL", "hipRR"]


def lumped(fr, T, where):
    """Put the mass table on the model: `where` maps an item name prefix to a list of node names (shared equally)."""
    for name, m, d, z, note in T:
        for key, nodes in where.items():
            if name.startswith(key):
                for nd in nodes:
                    fr.mass(nd, m / len(nodes))
                break
        else:
            raise KeyError(name)


def add_hips_and_octo(fr, neck_nodes):
    for nm, x, s in (("FL", 0.0, 1), ("FR", 0.0, -1), ("RL", -L_HIP, 1), ("RR", -L_HIP, -1)):
        fr.node("foot" + nm, (x, s * Y_FOOT, YOKE_Z)); fr.rigid("hip" + nm, "foot" + nm, "leg")
    fr.node("neck", (-D_NECK, 0, 0.420)); fr.node("octo", (-D_NECK, 0, OCTO_COM_Z)); fr.rigid("neck", "octo", "neck block")
    for nd in neck_nodes:
        fr.rigid(nd, "neck", "neck block")


def model_K(n_packs=2, c=None):
    """Recommended: twin keel tubes (sled rails) + two printed girdles + two withers cradles."""
    c = SLED["c_aft"] if c is None else c
    fr = Frame(); sh_ = SLED["shoe"]; xs = sorted({TUBE_X[0], 0.0, -D_CRADLE[0], -D_CRADLE[1], -(c - sh_), -(c + sh_), -L_HIP, TUBE_X[1]}, reverse=True)
    for s, sd in ((1, "L"), (-1, "R")):
        for x in xs:
            fr.node(f"t{sd}{x:+.3f}", (x, s * Y_TUBE, Z_TUBE))
        for x0, x1 in zip(xs[:-1], xs[1:]):
            fr.beam(f"t{sd}{x0:+.3f}", f"t{sd}{x1:+.3f}", SEC_TUBE, E_CF, G_CF, tag="tube")
    for g, x in (("F", 0.0), ("R", -L_HIP)):
        fr.node(f"yc{g}", (x, 0, YOKE_Z))
        for s, sd in ((1, "L"), (-1, "R")):
            fr.node(f"y{g}{sd}", (x, s * Y_TUBE, YOKE_Z)); fr.node(f"hip{g}{sd}", (x, s * Y_FACE, YOKE_Z))
            fr.beam(f"t{sd}{x:+.3f}", f"y{g}{sd}", SEC_POST, E_PA, G_PA, ref=(1, 0, 0), tag=f"post{g}")
            fr.beam(f"y{g}{sd}", f"yc{g}", SEC_YOKE, E_PA, G_PA, ref=(0, 0, 1), tag=f"yoke{g}")
            fr.beam(f"y{g}{sd}", f"hip{g}{sd}", SEC_YOKE, E_PA, G_PA, ref=(0, 0, 1), tag=f"ear{g}")
    fr.beam("tL+0.000", "tR+0.000", SEC_CRADLE, E_PA, G_PA, ref=(1, 0, 0), tag="front tie")      # the sled never reaches x = 0
    neck_nodes = []
    for d in D_CRADLE:
        neck_nodes += [f"t{sd}{-d:+.3f}" for sd in "LR"]
    d = D_CRADLE[0]; fr.node("crF", (-d, 0, Z_TUBE))                 # the tray never reaches the front cradle (2 packs)
    for sd in "LR":
        fr.beam(f"t{sd}{-d:+.3f}", "crF", SEC_CRADLE, E_PA, G_PA, ref=(1, 0, 0), tag="cradle")
    add_hips_and_octo(fr, neck_nodes)
    sled_nodes = [f"t{sd}{-(c + o):+.3f}" for sd in "LR" for o in (-sh_, sh_)]
    where = {"legs front": ["hipFL", "hipFR"], "legs rear": ["hipRL", "hipRR"], "keel tubes": [f"tL{-D_CRADLE[1]:+.3f}", f"tR{-D_CRADLE[1]:+.3f}", f"tL{-L_HIP:+.3f}", f"tR{-L_HIP:+.3f}"],
             "girdle front": ["ycF"], "girdle rear": ["ycR"], "withers": ["crF", "neck"], "neck socket": ["neck"],
             "deck": ["neck", "ycR"], "handle": ["neck", "ycR"], "fasteners": ["ycF", "ycR"], "sled tray": sled_nodes,
             "sled drive": ["ycR"], "electronics": ["neck", "ycR"], "wiring": ["ycF", "ycR"], "fairings": ["ycF", "ycR"],
             "packs": sled_nodes, "octopus": ["octo"], "tail": ["ycR"]}
    lumped(fr, mass_table(n_packs, c, True), where)
    fr.frame_mass = 2 * (TUBE_X[0] - TUBE_X[1]) * TUBE["kg_m"] + 0.30 + 0.10 + 0.08 + 0.20     # tubes, girdles, withers, deck, fairings
    return fr


def stick_where(front, rear, mid, neck="neck", octo="octo"):
    return {"legs front": ["hipFL", "hipFR"], "legs rear": ["hipRL", "hipRR"], "keel tubes": [front, rear], "girdle front": [front],
            "girdle rear": [rear], "withers": [neck], "neck socket": [neck], "deck": [mid], "handle": [mid], "fasteners": [front, rear],
            "sled tray": [mid, rear], "sled drive": [rear], "electronics": [mid], "wiring": [front, rear], "fairings": [front, rear],
            "packs": [rear, mid], "octopus": [octo], "tail": [rear]}


def model_A():
    """Printed PA-CF monocoque: one box beam, three bolted sections; openings knock the torsion down (est.)."""
    fr = Frame(); sec = box_sec(0.150, 0.100, 0.002); sec["J"] *= 0.30               # hatches and socket slots (est.)
    weak = dict(sec); weak["Iy"] *= 0.6; weak["Iz"] *= 0.6; weak["J"] *= 0.6         # four socket slots through the section
    xs = [0.03, 0.0, -0.06, -0.11, -0.16, -0.30, -L_HIP, -0.50]
    for x in xs:
        fr.node(f"s{x:+.2f}", (x, 0, 0.360))
    for x0, x1 in zip(xs[:-1], xs[1:]):
        fr.beam(f"s{x0:+.2f}", f"s{x1:+.2f}", weak if -0.17 < x1 < 0.0 else sec, E_PA, G_PA, tag="shell")
    for g, x in (("F", 0.0), ("R", -L_HIP)):
        for s, sd in ((1, "L"), (-1, "R")):
            fr.node(f"hip{g}{sd}", (x, s * Y_FACE, YOKE_Z)); fr.beam(f"s{x:+.2f}", f"hip{g}{sd}", SEC_YOKE, E_PA, G_PA, tag="yoke")
    add_hips_and_octo(fr, ["s-0.11"])
    lumped(fr, mass_table(2, SLED["c_aft"], True), stick_where("s+0.00", f"s{-L_HIP:+.2f}", "s-0.30"))
    fr.frame_mass = 2 * (0.15 + 0.10) * 0.530 * 0.002 * 1200 + 0.12 + 0.20      # shell + flanges + hip yokes (no fairings needed)
    return fr


def model_B():
    """Dorsal + keel tube on the centreline, through the middle of the neck block."""
    fr = Frame(); xs = [0.03, 0.0, -0.06, -0.16, -0.30, -L_HIP, -0.47]
    for nm, z in (("u", 0.392), ("l", 0.328)):
        for x in xs:
            fr.node(f"{nm}{x:+.2f}", (x, 0, z))
        for x0, x1 in zip(xs[:-1], xs[1:]):
            fr.beam(f"{nm}{x0:+.2f}", f"{nm}{x1:+.2f}", SEC_TUBE, E_CF, G_CF, tag="tube")
    web = box_sec(0.040, 0.030, 0.003)
    for x in (0.0, -L_HIP):
        fr.node(f"g{x:+.2f}", (x, 0, YOKE_Z))
        fr.beam(f"u{x:+.2f}", f"g{x:+.2f}", web, E_PA, G_PA, ref=(1, 0, 0), tag="girdle web"); fr.beam(f"g{x:+.2f}", f"l{x:+.2f}", web, E_PA, G_PA, ref=(1, 0, 0), tag="girdle web")
        for s, sd in ((1, "L"), (-1, "R")):
            g = "F" if x == 0 else "R"
            fr.node(f"hip{g}{sd}", (x, s * Y_FACE, YOKE_Z)); fr.beam(f"g{x:+.2f}", f"hip{g}{sd}", SEC_YOKE, E_PA, G_PA, tag="yoke")
    fr.beam("u-0.30", "l-0.30", web, E_PA, G_PA, ref=(1, 0, 0), tag="mid web")
    add_hips_and_octo(fr, ["u-0.06", "u-0.16", "l-0.06", "l-0.16"])
    lumped(fr, mass_table(2, SLED["c_aft"], True), stick_where("g+0.00", f"g{-L_HIP:+.2f}", "l-0.30"))
    fr.frame_mass = 2 * 0.50 * TUBE["kg_m"] + 0.30 + 0.06 + 0.08 + 0.20
    return fr


def model_C():
    """Plate-and-standoff sandwich: top and belly carbon plates 150 x 2, printed bulkheads between them."""
    fr = Frame(); xs = [0.03, 0.0, -0.06, -0.16, -0.30, -L_HIP, -0.50]; sec = plate_sec(0.150, 0.002)
    slot = dict(sec); slot["Iz"] *= 0.5; slot["A"] *= 0.6; slot["As_y"] = sec["As_y"] * 0.5      # socket slots through both plates
    for nm, z in (("u", 0.410), ("l", 0.310)):
        for x in xs:
            fr.node(f"{nm}{x:+.2f}", (x, 0, z))
        for x0, x1 in zip(xs[:-1], xs[1:]):
            fr.beam(f"{nm}{x0:+.2f}", f"{nm}{x1:+.2f}", slot if -0.17 < x1 < 0.0 else sec, E_PL, G_PL, ref=(0, 0, 1), tag="plate")
    bulk = box_sec(0.030, 0.120, 0.003)
    for x in xs[1:-1]:
        fr.node(f"g{x:+.2f}", (x, 0, YOKE_Z))
        fr.beam(f"u{x:+.2f}", f"g{x:+.2f}", bulk, E_PA, G_PA, ref=(1, 0, 0), tag="bulkhead"); fr.beam(f"g{x:+.2f}", f"l{x:+.2f}", bulk, E_PA, G_PA, ref=(1, 0, 0), tag="bulkhead")
    for x in (0.0, -L_HIP):
        for s, sd in ((1, "L"), (-1, "R")):
            g = "F" if x == 0 else "R"
            fr.node(f"hip{g}{sd}", (x, s * Y_FACE, YOKE_Z)); fr.beam(f"g{x:+.2f}", f"hip{g}{sd}", SEC_YOKE, E_PA, G_PA, tag="yoke")
    add_hips_and_octo(fr, ["u-0.06", "u-0.16", "l-0.06", "l-0.16"])
    lumped(fr, mass_table(2, SLED["c_aft"], True), stick_where("g+0.00", f"g{-L_HIP:+.2f}", "g-0.30"))
    fr.frame_mass = 2 * 0.530 * 0.150 * 0.002 * 1550 + 5 * 0.05 + 0.20 + 0.10       # plates + 5 bulkheads + hip yokes + side covers
    return fr


def load_cases(fr):
    m = sum(mm for _, mm in fr.M); pc = sum(mm * fr.P[i] for i, mm in fr.M) / m; W = m * G
    sh = 1 + pc[0] / L_HIP                        # front share of this model's masses
    z = lambda F: (0, 0, F, 0, 0, 0); y = lambda F: (0, F, 0, 0, 0, 0)
    return m, sh, {
        "stand x 1.4": (dict(footFL=z(0.7 * sh * W), footFR=z(0.7 * sh * W), footRL=z(0.7 * (1 - sh) * W), footRR=z(0.7 * (1 - sh) * W)), (0, 0, -1.4 * G)),
        "trot diagonal x 1.4": (dict(footFL=z(1.4 * sh * W), footRR=z(1.4 * (1 - sh) * W)), (0, 0, -1.4 * G)),
        "landing 2.5 g, four feet": (dict(footFL=z(1.25 * sh * W), footFR=z(1.25 * sh * W), footRL=z(1.25 * (1 - sh) * W), footRR=z(1.25 * (1 - sh) * W)), (0, 0, -2.5 * G)),
        "landing 2.5 g, one diagonal": (dict(footFL=z(2.5 * sh * W), footRR=z(2.5 * (1 - sh) * W)), (0, 0, -2.5 * G)),
        "side hit 3 g": (dict(hipFL=y(-3 * sh * W), hipRL=y(-3 * (1 - sh) * W)), (0, 3 * G, 0)),
    }


def frame_study():
    out = {}
    models = {"A printed monocoque": model_A, "B dorsal + keel tube": model_B, "C plate sandwich": model_C, "K twin keel tubes": model_K}
    for name, mk in models.items():
        fr = mk(); m, sh, cases = load_cases(fr); rows = {}
        for cn, (forces, grav) in cases.items():
            fr.solve(forces, grav, pin="neck")
            du, dth = fr.relative("octo", HIPS); st = fr.stresses()
            def mx(kinds, key):
                v = [s[key] for s in st if s["kind"] in kinds]
                return max(v) if v else 0.0
            shell = [s_["sig"] for s_ in st if s_["tag"] == "shell"]
            rows[cn] = dict(sag=-du[2], side=du[1], roll=np.degrees(dth[0]), pitch=np.degrees(dth[1]),
                            carbon_sig=mx(("tube", "plate"), "sig"), carbon_tau=mx(("tube", "plate"), "tau"),
                            print_sig=mx(("box",), "sig"), shell_sig=(max(shell) if shell else 0.0), resid=fr.resid)
        # twist stiffness between the girdles: equal and opposite couples on the hip pairs
        out[name] = dict(mass=m, share=sh, frame_mass=fr.frame_mass, cases=rows)
        out[name]["k_twist"] = twist_stiffness(mk)
    return out


def twist_stiffness(mk):
    fr = mk(); f = 100.0; arm = 2 * Y_FOOT
    forces = dict(footFL=(0, 0, f, 0, 0, 0), footFR=(0, 0, -f, 0, 0, 0), footRL=(0, 0, -f, 0, 0, 0), footRR=(0, 0, f, 0, 0, 0))
    fr.solve(forces, (0, 0, 0), pin="neck"); u = fr.u
    rollF = (u[6 * fr.names["footFL"] + 2] - u[6 * fr.names["footFR"] + 2]) / arm
    rollR = (u[6 * fr.names["footRL"] + 2] - u[6 * fr.names["footRR"] + 2]) / arm
    return f * arm / abs(rollF - rollR)


def joints_K():
    """Local checks on the recommended frame: tube clamps, hip faces, neck cradle bolts, girdle sections, handle."""
    o = {}; fr = model_K(); m, sh, cases = load_cases(fr); W = m * G
    worst = dict(Fz=0.0, Mb=0.0, tubeT=0.0, tube_sig=0.0, tube_tau=0.0, post_sig=0.0, yoke_sig=0.0, cradle_sig=0.0)
    per_case = {}
    for cn, (forces, grav) in cases.items():
        fr.solve(forces, grav, pin="neck"); st = fr.stresses(); c = dict(worst); c = {k: 0.0 for k in worst}
        for s in st:
            f = s["f"]
            if s["tag"].startswith("post"):
                # end a of a post is the tube clamp: local x = up the post
                c["Fz"] = max(c["Fz"], abs(f[0])); c["Mb"] = max(c["Mb"], np.hypot(f[4], f[5])); c["tubeT"] = max(c["tubeT"], abs(f[5]), abs(f[4]))
                c["post_sig"] = max(c["post_sig"], s["sig"])
            if s["tag"].startswith(("yoke", "ear")):
                c["yoke_sig"] = max(c["yoke_sig"], s["sig"])
            if s["tag"] in ("cradle", "front tie"):
                c["cradle_sig"] = max(c["cradle_sig"], s["sig"])
            if s["tag"] == "tube":
                c["tube_sig"] = max(c["tube_sig"], s["sig"]); c["tube_tau"] = max(c["tube_tau"], s["tau"])
        per_case[cn] = c
        for k in worst:
            worst[k] = max(worst[k], c[k])
    o["per_case"] = per_case; o["worst"] = worst
    # split clamp 40 long on a 25 tube, 2 x M4 through-bolts at 1.5 N m
    d, Lc = TUBE["od"], 0.040; pre = 1.5 / (0.2 * 0.004)
    p_clamp = 2 * pre / (d * Lc)
    o["clamp"] = dict(preload_per_bolt=pre, pressure=p_clamp, p_force=worst["Fz"] / (d * Lc), p_moment=6 * worst["Mb"] / (d * Lc ** 2),
                      slip_torque=0.2 * p_clamp * np.pi * d * Lc * d / 2, slip_axial=0.2 * p_clamp * np.pi * d * Lc,
                      crush_allow=15e6, head_bearing=pre / (np.pi / 4 * (0.009 ** 2 - 0.0043 ** 2)))
    o["clamp"]["p_total"] = p_clamp + o["clamp"]["p_force"] + o["clamp"]["p_moment"]
    # hip face: 4 x M5 through-bolts on a 44 x 44 square; foot 55 mm outboard of the face; worst foot = diagonal landing
    Ff = 2.5 * sh * W; Mx = Ff * (Y_FOOT - Y_FACE); My = max(12.8 * 1.0, Ff * 0.070)
    tb = Mx / (2 * 0.044) + My / (2 * 0.044)
    o["hip_face"] = dict(F=Ff, Mx=Mx, My=My, bolt_tension=tb, bolt_shear=Ff / 4, m5_proof=0.0142e-3 * 450e6 * 1e3 / 1e3 * 1e3 / 1e3 if False else 14.2e-6 * 450e6,
                         washer_bearing=tb / (np.pi / 4 * (0.010 ** 2 - 0.0053 ** 2)), insert_pullout_est=1200.0)
    # yoke ear root (hand check): cantilever from the post to the foot line
    Mroot = Ff * (Y_FOOT - Y_TUBE); o["ear_root"] = dict(M=Mroot, sig=Mroot * SEC_YOKE["cz"] / SEC_YOKE["Iy"])
    # neck block on two cradles: 8 x M5 on y = +-68, x = -60 / -160
    Wo = OCTO_M * G; h = OCTO_COM_Z - (Z_TUBE + 0.026)
    o["neck_bolts"] = dict(landing=2.5 * Wo / 8, brake_1g=Wo * h / (D_CRADLE[1] - D_CRADLE[0]) / 4, side_3g=3 * Wo * h / (2 * Y_TUBE) / 4, side_shear=3 * Wo / 8,
                           M_seat_3g=3 * Wo * 0.060, M_keel_3g=3 * Wo * h, h=h)
    # handle: 16 x 14 carbon tube, 240 span, lifted with a x2 jerk
    hs = tube_sec(0.016, 0.014)
    for nm, mm in (("horse", com(mass_table(2, docked=False))[0]), ("centaur", m)):
        F = 2 * mm * G; M = F * 0.240 / 4
        o[f"handle_{nm}"] = dict(F=F, sig=M * hs["c"] / hs["Iy"])
    return o


# =====================================================================================================================
# 5. Spine articulation
# =====================================================================================================================
def spine_study():
    o = {}; T = mass_table(2, SLED["c_aft"], True); m, d, z = com(T); W = m * G; sh = 1 - d / L_HIP
    # bending moment in the body, standing: sum over items ahead of the cut (legs hang on the hips, they do not bend the spine)
    cuts = np.linspace(0.0, L_HIP, 89); Rf = sh * W
    body = [t for t in T if not t[0].startswith("legs")]
    Rf_body = Rf - 2 * LEG_M * G
    Mx = [Rf_body * c - sum(t[1] * G * (c - t[2]) for t in body if t[2] < c) for c in cuts]
    o["moment_curve"] = dict(d=cuts.tolist(), M=Mx)
    dw = 0.250; Mw = float(np.interp(dw, cuts, Mx)); o["waist_d"] = dw; o["waist_static"] = Mw; o["M_max"] = float(max(Mx)); o["M_max_d"] = float(cuts[int(np.argmax(Mx))])
    # levade with a rigid back: pitch the body by th about the rear hips; hind feet must stand under the CoM
    lev = {}
    for th in (15, 30, 45):
        a = np.radians(th); dx = (L_HIP - d) * np.cos(a) - (z - H_HIP) * np.sin(a)          # CoM ahead of the rear hip line
        lev[str(th)] = dict(foot_ahead=dx, hip_torque=W / 2 * dx)
    o["levade"] = lev; o["levade_balance_deg"] = np.degrees(np.arctan((L_HIP - d) / (z - H_HIP)))
    # powered waist pitch joint at d = 250: lift the forehand (everything ahead of the joint) off the front feet
    fore = [t for t in T if t[2] < dw]; mf = sum(t[1] for t in fore); df = sum(t[1] * t[2] for t in fore) / mf
    o["waist_lift"] = dict(m_fore=mf, arm=dw - df, torque=mf * G * (dw - df))
    o["waist_mass"] = 0.521 + 0.25 + 0.30                                         # AK70-10 + bearing block + split frame (est.)
    o["waist_stride_gain"] = 2 * H_HIP * np.sin(np.radians(10))                   # +-10 deg flexion in a bound
    # a bound loads the front pair alone: mean pair force = share x W / duty, half-sine peak
    duty = 0.35; Fpk = sh * W / duty * (np.pi / 2) / 2
    trot_pk = 1.4 * sh * W
    o["bound"] = dict(front_foot_peak=Fpk, trot_peak=trot_pk, ratio=Fpk / trot_pk)
    # passive roll compliance: one foot on a 20 mm bump = heave + pitch + roll + warp, each a quarter of the bump.
    # Only the warp mode twists the frame: per-foot warp stiffness of the frame k_f = K_twist / Y_FOOT^2, in series with the leg.
    kt = R["frame"]["K twin keel tubes"]["k_twist"]; bump = 0.020; k_f = kt / Y_FOOT ** 2
    o["bump"] = dict(k_frame_per_foot=k_f)
    for nm, kleg in (("stiff position legs, 20 N/mm (est.)", 20e3), ("impedance legs, 3 N/mm (est.)", 3e3)):
        o["bump"][nm] = 1 / (1 / kleg + 1 / k_f) * bump / 4
    o["bump"]["mean_foot_load"] = W / 4
    return o


# =====================================================================================================================
# 6. Power and electrical
# =====================================================================================================================
def copper(tau_motor):
    """Copper loss (W) and phase current (A rms) of a CyberGear at an output torque (verified Kt and line resistance)."""
    t = abs(tau_motor); kt_pk = CG["t_peak"] / (CG["i_peak_pk"] / np.sqrt(2))
    kt = CG["kt"] if t <= CG["t_rated"] else np.interp(t, [CG["t_rated"], CG["t_peak"]], [CG["kt"], kt_pk])
    i = t / kt
    return 1.5 * CG["r_ll"] * i * i, i


def motor_torque(joint, tau):
    return tau / (KNEE_RATIO * BELT_EFF) if joint == "kfe" else tau


def overload_time(t):
    tq = [a for a, b in CG["overload"]][::-1]; tm = [b for a, b in CG["overload"]][::-1]
    if t <= CG["t_rated"]:
        return float("inf")
    if t > CG["t_peak"]:
        return 0.0
    return float(np.exp(np.interp(t, tq, np.log(tm)))) if t >= 4.5 else float("inf")


ELEC_IDLE = dict(actuators=12 * (CG["standby_A"] * 24 + 1.0), teensy=0.5, sensors_radio=1.2, bucks=1.3, sled_servo=0.1)     # W (1.0 W enabled loss est.)
GAIT = {"stand": dict(v=0.0, cot=0.0), "walk 0.5 m/s": dict(v=0.5, cot=0.25), "trot 1.2 m/s": dict(v=1.2, cot=0.35)}
DRIVE_EFF = 0.85


def power_study(n_packs=2, c=None, tag="S2"):
    o = {}; T = mass_table(n_packs, c, True); m, d, z = com(T); sh = 1 - d / L_HIP; W = m * G
    front = leg_case(m, sh); rear = leg_case(m, 1 - sh)
    o.update(m=m, share=sh, W=W)
    idle = sum(ELEC_IDLE.values()); o["idle_W"] = idle; o["idle_items"] = ELEC_IDLE
    r_src = PACK["r"] / n_packs + 0.005                               # packs in parallel + loop, key, fuse (est. 5 mOhm)
    o["r_source"] = r_src
    joints = {}
    def leg_power(lc, gait, kind):
        """Copper W of one leg at its rms or peak torques."""
        return sum(copper(motor_torque(j, lc[gait][j][0 if kind == "rms" else 1]))[0] for j in ("haa", "hfe", "kfe"))
    gaits = {}
    for gname, gp in GAIT.items():
        key = gname.split()[0]
        cu_f, cu_r = leg_power(front, key, "rms"), leg_power(rear, key, "rms")
        mech = gp["cot"] * W * gp["v"] / DRIVE_EFF
        P = 2 * cu_f + 2 * cu_r + mech + idle
        # peak: trot = one diagonal at its peak torques; walk = one front and one rear leg at peak; others at rms
        if key == "stand":
            Ppk = P; leg_pk_f = cu_f + idle / 12 * 3; leg_pk_r = cu_r + idle / 12 * 3
        else:
            pk_f, pk_r = leg_power(front, key, "peak"), leg_power(rear, key, "peak")
            Ppk = pk_f + pk_r + cu_f + cu_r + 2.5 * mech + idle
            leg_pk_f = pk_f + 2.5 * mech * sh / 2 + 4.3; leg_pk_r = pk_r + 2.5 * mech * (1 - sh) / 2 + 4.3
        v_pk = V_MIN - Ppk / V_MIN * r_src
        Wh = n_packs * PACK["Wh"] * 0.8
        gaits[gname] = dict(copper=2 * cu_f + 2 * cu_r, mech=mech, idle=idle, P=P, I_avg=P / V_NOM, P_peak=Ppk, I_peak=Ppk / v_pk, v_at_peak=v_pk,
                            leg_front_rms_A=(cu_f + mech * sh / 2 + 4.3) / V_NOM * (1.0 if key == "stand" else 1.25),
                            leg_rear_rms_A=(cu_r + mech * (1 - sh) / 2 + 4.3) / V_NOM * (1.0 if key == "stand" else 1.25),
                            leg_front_peak_A=leg_pk_f / v_pk, leg_rear_peak_A=leg_pk_r / v_pk,
                            pack_rms_A=P / V_NOM / n_packs * (1.0 if key == "stand" else 1.25), pack_peak_A=Ppk / v_pk / n_packs,
                            minutes=Wh / P * 60, km=Wh / P * gp["v"] * 3.6, cot_total=(P / (W * gp["v"]) if gp["v"] else None))
    o["gaits"] = gaits; o["usable_Wh"] = n_packs * PACK["Wh"] * 0.8
    # get up from the kneel: four knees, 1.5 s
    cu = 2 * leg_power(front, "get up", "peak") + 2 * leg_power(rear, "get up", "peak")
    mech = W * (H_HIP - 0.45 * (L1 + L2)) / 1.5 / DRIVE_EFF
    o["get_up"] = dict(P=cu + mech + idle, I=(cu + mech + idle) / V_MIN, copper=cu, mech=mech)
    # joint table: torque rms/peak, motor torque, copper, time allowed at the peak
    for gname in ("stand", "walk", "trot", "get up"):
        joints[gname] = {}
        for end, lc in (("front", front), ("rear", rear)):
            for j in ("haa", "hfe", "kfe"):
                rms, pk = lc[gname][j]; tm_r, tm_p = motor_torque(j, rms), motor_torque(j, pk)
                joints[gname][f"{end} {j}"] = dict(rms=rms, peak=pk, motor_rms=tm_r, motor_peak=tm_p, copper_rms=copper(tm_r)[0],
                                                   i_rms=copper(tm_r)[1], i_peak=copper(min(tm_p, 12.0))[1], t_allowed_at_peak=overload_time(tm_p),
                                                   rated_frac=tm_r / CG["t_rated"], peak_frac=tm_p / CG["t_peak"])
    o["joints"] = joints
    # stall and fault currents
    p12 = copper(12.0)[0]
    o["stall"] = dict(P_one=p12, I_one=p12 / V_MIN, I_leg=3 * p12 / V_MIN, I_all=12 * p12 / V_MIN)
    # wires (copper, 20 C): AWG -> mOhm/m
    awg = {10: 3.28, 12: 5.21, 14: 8.29, 16: 13.2, 22: 53.0}
    o["wires"] = dict(leg_trunk=dict(awg=14, len=0.60, r=2 * 0.60 * awg[14] * 1e-3), pack_loop=dict(awg=12, len=0.35, r=2 * 0.35 * awg[12] * 1e-3))
    g = gaits["trot 1.2 m/s"]
    o["wires"]["leg_trunk"].update(drop_peak=g["leg_front_peak_A"] * o["wires"]["leg_trunk"]["r"], loss_rms=g["leg_front_rms_A"] ** 2 * o["wires"]["leg_trunk"]["r"])
    o["wires"]["pack_loop"].update(drop_peak=g["I_peak"] * o["wires"]["pack_loop"]["r"], loss_rms=(g["I_avg"] * 1.25) ** 2 * o["wires"]["pack_loop"]["r"])
    # regeneration and pre-charge
    o["regen"] = dict(I=10.0, rise=10.0 * PACK["r"] / n_packs, v_full=V_MAX + 10.0 * PACK["r"] / n_packs, limit=CG["v_hi"],
                      collapse_J=m * G * 0.11, cap_mF=12 * 0.15, v_if_open=np.sqrt(V_MAX ** 2 + 2 * m * G * 0.11 / (12 * 0.15e-3)))
    o["precharge"] = dict(R=5.6, I0=V_MAX / 5.6, tau_ms=5.6 * 12 * 0.15e-3 * 1e3)
    # actuator cooling: bare can.  Still air: h = 10 W/m2K (free convection + radiation, est.).  Moving leg: cross-flow
    # at 1.5 m/s over a dia 80 cylinder (Hilpert: Nu = 0.193 Re^0.618 Pr^0.33) + 5 W/m2K radiation.
    area = 2 * np.pi * 0.04025 ** 2 + np.pi * 0.0805 * 0.0365
    Re = 1.5 * 0.0805 / 1.5e-5; h_mov = 0.193 * Re ** 0.618 * 0.71 ** (1 / 3) * 0.026 / 0.0805 + 5.0
    pr = copper(CG["t_rated"])[0]; ptrot = joints["trot"]["front hfe"]["copper_rms"]; dT_ok = CG["warn_C"] - 25.0
    p_still = dT_ok * 10 * area
    o["cooling"] = dict(area=area, h_still=10.0, h_moving=h_mov, P_rated=pr, dT_rated_still=pr / (10 * area), dT_rated_moving=pr / (h_mov * area),
                        P_trot_hfe=ptrot, dT_trot_still=ptrot / (10 * area), dT_trot_moving=ptrot / (h_mov * area),
                        P_ok_still=p_still, torque_ok_still=CG["kt"] * np.sqrt(p_still / (1.5 * CG["r_ll"])), tau_thermal_s=0.317 * 500 / (10 * area))
    return o


def can_study():
    bits_typ, bits_worst = 131 + 15, 131 + 29        # 29-bit ID, 8 data bytes, with typical / worst-case stuff bits
    o = dict(bits_typ=bits_typ, bits_worst=bits_worst, rows={})
    for buses, nodes in ((1, 12), (2, 6), (3, 4), (4, 3)):
        for f in (200, 250, 500, 1000):
            o["rows"][f"{buses} bus x {nodes} nodes @ {f} Hz"] = dict(buses=buses, nodes=nodes, f=f, load_typ=2 * nodes * f * bits_typ / 1e6, load_worst=2 * nodes * f * bits_worst / 1e6)
    o["chosen"] = "2 bus x 6 nodes @ 250 Hz"; o["bus_len"] = 2 * (0.35 + 0.30)
    return o


# =====================================================================================================================
# 7. Mass, CoM, stability
# =====================================================================================================================
def stability():
    o = {}
    for nm, n, c, dk in (("docked, sled aft", 2, SLED["c_aft"], True), ("docked, sled forward", 2, SLED["c_fwd"], True),
                         ("alone, sled forward", 2, SLED["c_fwd"], False), ("alone, sled aft", 2, SLED["c_aft"], False),
                         ("docked, 4 packs aft", 4, SLED["c_aft"], True), ("alone, 4 packs forward", 4, SLED["c_fwd"], False)):
        T = mass_table(n, c, dk); m, d, z = com(T); sh = 1 - d / L_HIP
        diag = np.hypot(L_HIP, 2 * Y_FOOT); k = 2 * Y_FOOT / diag
        marg = (sh - 0.5) * L_HIP * k                    # + : inside the triangle when a rear foot lifts
        o[nm] = dict(m=m, d=d, z=z, share=sh, tip_side=np.degrees(np.arctan(Y_FOOT / z)), tip_fwd=np.degrees(np.arctan(d / z)),
                     tip_back=np.degrees(np.arctan((L_HIP - d) / z)), brake_g=d / z, margin_rear_lift=marg, sway_front_lift=marg + 0.020,
                     front_foot_stand=sh * m * G / 2, rear_foot_stand=(1 - sh) * m * G / 2)
    return o


def tail_study():
    o = {}; T = mass_table(2, SLED["c_aft"], True); m, d, z = com(T)
    Izz = sum(t[1] * (t[2] - d) ** 2 for t in T) + 4 * LEG_M * 0.14 ** 2 + OCTO_M * 0.15 ** 2        # yaw inertia, est.
    mt, Lt = 0.20, 0.30; It = mt * Lt ** 2
    o.update(Izz=Izz, m_tail=mt, L_tail=Lt, I_tail=It, yaw_per_180=180 * It / (Izz + It), share_shift=mt * 2 * Lt / m / L_HIP,
             pitch_moment=mt * G * Lt, octo_moment=OCTO_M * G * (L_HIP - D_NECK), mass_total=mt + 0.0745 + 0.06,
             friction_yaw=0.6 * m * G * 0.25)          # yaw moment the feet can make (mu 0.6, 0.25 m arm), est.
    o["kickstand"] = "no: in a rear-up the centre of mass is ahead of the hind feet, a prop behind them carries nothing"
    return o


def interfaces():
    """Envelope and bolt-face numbers the other subsystems need (all follow from the constants above)."""
    half2 = (PACK["L"] + 0.006) / 2; half4 = (2 * PACK["L"] + 0.006) / 2; sh = SLED["base"] / 2
    J = R["joints_K"]
    return dict(tray2=(SLED["c_fwd"] + SLED["off2"] - half2, SLED["c_aft"] + SLED["off2"] + half2),
                tray4=(SLED["c_fwd"] + SLED["off4"] - half4, SLED["c_aft"] + SLED["off4"] + half4),
                tray_z=(0.254, SLED["z_pack"] + PACK["h"] / 2), tray_half_width=0.053, socket_floor_z=0.306, skid_z=0.252,
                shoes_fwd=(SLED["c_fwd"] - sh, SLED["c_fwd"] + sh), shoes_aft=(SLED["c_aft"] - sh, SLED["c_aft"] + sh),
                saddle_rear=(D_CRADLE[1] - 0.016, D_CRADLE[1] + 0.016), clamp_rear=(L_HIP - 0.020, L_HIP + 0.020),
                screw=dict(z=0.318, d0=0.190, d1=0.452), deck_z=0.349, handle_top=0.440, tube_half_width=Y_TUBE + TUBE["od"] / 2 + 0.005,
                yoke_half_width=Y_FACE, hip_face=dict(y=Y_FACE, z=YOKE_Z, square=0.044, bolts="4 x M5 through"),
                neck_saddles=dict(d=D_CRADLE, y=Y_TUBE, z_top=0.306, bolts="8 x M5"), neck_couple_3g=J["neck_bolts"]["M_keel_3g"] / (2 * Y_TUBE),
                kneel_clearance=0.45 * (L1 + L2) - (H_HIP - 0.252), tube_len=TUBE_X[0] - TUBE_X[1], tube_x=TUBE_X)


# =====================================================================================================================
# 8. Ratings table for the overload monitor
# =====================================================================================================================
def ratings():
    P = R["power"]; J = R["joints_K"]; S = R["sled"]; F = R["frame"]["K twin keel tubes"]["cases"]; g = P["gaits"]
    st, wk, tr = g["stand"], g["walk 0.5 m/s"], g["trot 1.2 m/s"]
    jt = P["joints"]
    rows = []
    def add(ch, unit, rating, stand, walk, trot, other, src):
        rows.append(dict(channel=ch, unit=unit, rating=rating, stand=stand, walk=walk, trot=trot, other=other, source=src))
    add("bus voltage", "V", "16 to 28 (CyberGear range)", f"{V_MIN:.1f} to {V_MAX:.1f}", f"sag {wk['I_peak']*P['r_source']:.2f}", f"sag {tr['I_peak']*P['r_source']:.2f}",
        f"regen +{P['regen']['rise']:.2f} at 10 A", "CyberGear manual (verified)")
    add("pack current, each (rms / peak)", "A", "45 cont / 90 burst (XT90); 30 fuse", f"{st['pack_rms_A']:.1f}", f"{wk['pack_rms_A']:.1f} / {wk['pack_peak_A']:.1f}",
        f"{tr['pack_rms_A']:.1f} / {tr['pack_peak_A']:.1f}", f"get up {P['get_up']['I']/2:.1f}", "Holybro connector table (verified); fuse chosen here")
    add("main loop: XT90-S key, 40 A fuse, 12 AWG", "A", "40 fuse; 45 cont (XT90)", f"{st['I_avg']:.1f}", f"{wk['I_avg']*1.25:.1f} / {wk['I_peak']:.1f}",
        f"{tr['I_avg']*1.25:.1f} / {tr['I_peak']:.1f}", f"get up {P['get_up']['I']:.1f}; all stalled {P['stall']['I_all']:.0f}", "computed here; XT90 verified")
    add("leg trunk, front (rms / peak)", "A", "20 fuse; 15 cont / 30 peak (XT30, not verified)", f"{st['leg_front_rms_A']:.1f}", f"{wk['leg_front_rms_A']:.1f} / {wk['leg_front_peak_A']:.1f}",
        f"{tr['leg_front_rms_A']:.1f} / {tr['leg_front_peak_A']:.1f}", f"3 stalled {P['stall']['I_leg']:.0f}", "computed here")
    add("leg trunk, rear (rms / peak)", "A", "20 fuse; 15 cont / 30 peak (XT30, not verified)", f"{st['leg_rear_rms_A']:.1f}", f"{wk['leg_rear_rms_A']:.1f} / {wk['leg_rear_peak_A']:.1f}",
        f"{tr['leg_rear_rms_A']:.1f} / {tr['leg_rear_peak_A']:.1f}", "", "computed here")
    for end in ("front", "rear"):
        for j, lab in (("haa", "abduction"), ("hfe", "hip pitch"), ("kfe", "knee (motor side of 2:1 belt)")):
            k = f"{end} {j}"; f = lambda gn: f"{jt[gn][k]['motor_rms']:.1f} / {jt[gn][k]['motor_peak']:.1f}"
            add(f"{end} {lab} torque (rms / peak)", "N m", "4 rated / 12 peak", f"{jt['stand'][k]['motor_rms']:.1f}", f("walk"), f("trot"),
                f"get up {jt['get up'][k]['motor_peak']:.1f}", "CyberGear manual (verified); loads from the first-pass leg model")
    for end in ("front", "rear"):
        for j, lab in (("haa", "abduction"), ("hfe", "hip pitch"), ("kfe", "knee")):
            k = f"{end} {j}"
            ta = jt["trot"][k]["t_allowed_at_peak"]
            add(f"{end} {lab} winding heat (copper W at rms)", "W", f"{copper(4.0)[0]:.1f} at rated torque", f"{jt['stand'][k]['copper_rms']:.1f}",
                f"{jt['walk'][k]['copper_rms']:.1f}", f"{jt['trot'][k]['copper_rms']:.1f}",
                "trot peak allowed " + ("0 s (over 12 N m)" if ta == 0 else ("no limit" if ta == float("inf") else f"{ta:.0f} s")), "Kt 0.87, 0.45 ohm line (verified); overload curve (verified)")
    add("actuator temperature (front hip pitch, rise over air)", "C", "75 warn / 80 fault", "", "", f"+{P['cooling']['dT_trot_moving']:.0f} K, leg moving (est.)", f"still air +{P['cooling']['dT_trot_still']:.0f} K (est.)", "CyberGear manual (verified); film coefficients est.")
    c = R["can"]["rows"][R["can"]["chosen"]]
    add("CAN bus load, each of 2 buses", "%", "60 (rule of thumb); 1 Mbit/s", f"{c['load_typ']*100:.0f}", f"{c['load_typ']*100:.0f}", f"{c['load_typ']*100:.0f}", f"worst stuffing {c['load_worst']*100:.0f}", "computed here")
    add("12 V rail (sled servo, neck spare)", "A", "5 (buck, not verified)", "0.1", "0.1", "0.1", "sled moving 0.3; servo stall 2.7 (est.)", "est.")
    m4 = S["m4"]["cases"]; m2 = S["m2"]["cases"]
    add("sled screw, axial", "N", f"{S['nut_rating']:.0f} nut (est.); {S['buckling']:.0f} buckling", "0", f"{S['m2']['F_move']:.0f} moving", "0",
        f"kneel landing {m2['2.5 g landing, kneeling 23 deg']['screw']:.0f} (4 packs {m4['2.5 g landing, kneeling 23 deg']['screw']:.0f}); 3 g crash {m2['3 g nose-on crash (est.)']['screw']:.0f} ({m4['3 g nose-on crash (est.)']['screw']:.0f})", "computed here")
    add("sled screw thrust bearing 608", "N", f"{S['bearing_608_C0']:.0f} static (catalogue)", "0", "", "", f"3 g crash {m4['3 g nose-on crash (est.)']['screw']:.0f} (4 packs)", "catalogue C0, not fetched")
    add("sled shoe pressure (4 shoes)", "MPa", f"{S['shoe_limit']/1e6:.0f} (est.)", f"{S['m2']['m']*G/4/S['shoe_area']/1e6:.2f}", "", "",
        f"landing {S['shoe_pressure_landing']/1e6:.2f}; side hit {S['shoe_pressure_side']/1e6:.2f} (4 packs)", "computed here")
    fmt = lambda k: f"{F[k]['carbon_sig']/1e6:.0f}"
    add("keel tube bending stress", "MPa", f"{S_CF/1e6:.0f} (est.)", fmt("stand x 1.4"), "", fmt("trot diagonal x 1.4"),
        f"landing {fmt('landing 2.5 g, four feet')}; diagonal landing {fmt('landing 2.5 g, one diagonal')}; side hit {fmt('side hit 3 g')}", "beam model here")
    fmt = lambda k: f"{F[k]['carbon_tau']/1e6:.1f}"
    add("keel tube shear (torsion + shear)", "MPa", f"{TAU_CF/1e6:.0f} (est.)", fmt("stand x 1.4"), "", fmt("trot diagonal x 1.4"),
        f"diagonal landing {fmt('landing 2.5 g, one diagonal')}; side hit {fmt('side hit 3 g')}", "beam model here; seller: tube is not made for torsion")
    fmt = lambda k: f"{F[k]['print_sig']/1e6:.0f}"
    add("girdle and cradle stress (PA-CF, in the layer plane)", "MPa", "80", fmt("stand x 1.4"), "", fmt("trot diagonal x 1.4"),
        f"diagonal landing {fmt('landing 2.5 g, one diagonal')}; side hit {fmt('side hit 3 g')}", "beam model here; project strength value")
    cl = J["clamp"]
    add("tube clamp pressure on the tube", "MPa", f"{cl['crush_allow']/1e6:.0f} (est. crush limit)", f"{cl['pressure']/1e6:.1f} preload", "", "", f"worst case {cl['p_total']/1e6:.1f}", "computed here")
    hf = J["hip_face"]
    add("hip face bolt tension (4 x M5 through)", "N", f"{hf['m5_proof']:.0f} proof (A2-70)", "", "", "", f"diagonal landing {hf['bolt_tension']:.0f}", "computed here")
    nb = J["neck_bolts"]
    add("neck block bolts (8 x M5)", "N", f"{hf['m5_proof']:.0f} proof (A2-70)", f"{OCTO_M*G/8:.0f}", "", "", f"landing {nb['landing']:.0f}; 1 g stop {nb['brake_1g']:.0f}; 3 g side {nb['side_3g']:.0f}", "computed here")
    add("carry handle", "N", "450 (est.)", "", "", "", f"horse alone {J['handle_horse']['F']:.0f}; whole centaur {J['handle_centaur']['F']:.0f}", "computed here")
    add("pack temperature", "C", "60 (est.)", "", "", "", f"pack heat in trot {tr['pack_rms_A']**2*PACK['r']:.1f} W each", "est.")
    return rows


# =====================================================================================================================
# 9. Print layout and BOM
# =====================================================================================================================
PRINTS = [
    ("Girdle (x 2: shoulder, croup)", "PA-CF", (240, 132, 40), "flat, x up: yoke and posts load in the layer plane", 150),
    ("Withers cradle, front", "PA-CF", (176, 46, 36), "flat, x up", 50),
    ("Withers saddles, rear (x 2)", "PA-CF", (46, 40, 32), "flat", 25),
    ("Tube clamp caps (x 12)", "PA-CF", (46, 40, 16), "flat", 6),
    ("Sled tray, 2 packs", "PETG", (164, 110, 52), "floor down", 90),
    ("Sled shoes, split (x 4)", "PETG", (36, 36, 20), "bore vertical", 5),
    ("Nut bracket + loop arm", "PA-CF", (60, 40, 50), "flat", 15),
    ("Screw bearing block + servo mount", "PA-CF", (90, 60, 50), "flat", 30),
    ("Deck (electronics tray)", "PETG", (236, 124, 30), "floor down", 60),
    ("Deck lid", "PETG", (236, 124, 12), "top down", 20),
    ("Chest fairing", "PETG", (200, 130, 90), "nose up", 50),
    ("Barrel side (x 2)", "PETG", (240, 115, 30), "outside down", 40),
    ("Croup fairing + tail door", "PETG", (200, 130, 80), "tail up", 40),
    ("Sternum skids (x 2)", "TPU 95A", (150, 30, 18), "flat", 15),
    ("Handle mounts (x 2)", "PA-CF", (50, 30, 30), "flat", 10),
]
BOM = [
    ("Carbon tube 25 x 22 x 1000, roll wrapped (Easy Composites)", 1, 37, "verified: 178 g/m, 0/90, GBP 29.20; both keel rails from one tube"),
    ("Carbon tube 16 x 14 x 300 (handle)", 1, 12, "not verified"),
    ("Tr8x2 lead screw 300 + brass nut (VXB pack of 2)", 1, 50, "verified: 1 start, 2 mm lead, SUS304; cut to 250"),
    ("608 bearing", 2, 4, "catalogue part"),
    ("Feetech STS3215 (sled)", 1, 25, "project standard servo; price est."),
    ("GT2 pulleys 60T + 20T, 6 mm belt loop 200", 1, 12, "est."),
    ("6S 5000 mAh LiPo (same as the octopus)", 2, 140, "brief; price est. for two"),
    ("PJRC Teensy 4.1 (Adafruit 4622)", 1, 32, "verified: 3 CAN (1 FD), no transceivers on board; price est."),
    ("Adafruit CAN Pal TJA1051T/3 (5708)", 3, 12, "verified: 3.3 V supply, switchable 120 ohm; price est."),
    ("Adafruit BNO085 IMU (4754)", 1, 25, "not verified"),
    ("Adafruit INA228 power monitor (5832) + 1 mOhm shunt", 1, 20, "verified: 85 V, 20 bit, 15 mOhm on board (10 A); external shunt est."),
    ("Adafruit INA260 (4226) on the 12 V rail", 1, 10, "not verified"),
    ("XT90-S anti-spark loop key + XT90 pack leads", 1, 15, "XT90 45 A cont / 90 A burst verified; resistor value est."),
    ("Fuses: 2 x 30 A pack, 1 x 40 A main, 4 x 20 A leg, holders", 1, 25, "sizes chosen here"),
    ("Buck 24 to 12 V 5 A, buck 24 to 5 V 3 A", 1, 30, "not verified"),
    ("ESP32-S3 board for the radio link (ESP-NOW)", 1, 18, "not verified"),
    ("E-stop: latching mushroom button + lanyard", 1, 12, "est."),
    ("Silicone wire 12 / 14 AWG, XT30(2+2) leads, twisted pair", 1, 35, "est."),
    ("M4 / M5 A2 bolts, nyloc nuts, washers, M3 inserts", 1, 20, "est."),
    ("Filament: PA-CF 0.6 kg, PETG 0.5 kg, TPU 0.05 kg", 1, 55, "est."),
]


# =====================================================================================================================
# run the numbers
# =====================================================================================================================
def compute():
    R["given"] = dict(octo_m=OCTO_M, d_neck=D_NECK, L_hip=L_HIP, H_hip=H_HIP, leg_m=LEG_M, tube=TUBE, sled=SLED,
                      y_tube=Y_TUBE, z_tube=Z_TUBE, tube_x=TUBE_X, y_face=Y_FACE, cg=CG,
                      mat=dict(E_cf=E_CF, G_cf=G_CF, S_cf=S_CF, tau_cf=TAU_CF, E_pa=E_PA, S_pa=S_PA, S_pa_z=S_PA_Z, S_bear=S_BEAR))
    for nm, n, c, dk in (("docked_aft", 2, SLED["c_aft"], True), ("alone_fwd", 2, SLED["c_fwd"], False), ("docked_aft_4", 4, SLED["c_aft"], True)):
        T = mass_table(n, c, dk); m, d, z = com(T)
        R["mass_" + nm] = dict(rows=[dict(item=t[0], m=t[1], d=t[2], z=t[3], note=t[4]) for t in T], m=m, d=d, z=z, share=1 - d / L_HIP)
    R["trim"] = trim_study()
    R["sled"] = sled_study()
    R["fe_selftest"] = fe_selftest()
    R["frame"] = frame_study()
    R["joints_K"] = joints_K()
    R["spine"] = spine_study()
    R["power"] = power_study(2)
    R["power4"] = power_study(4)
    R["power_F1"] = power_study(2, SLED["c_fwd"])
    R["can"] = can_study()
    R["stability"] = stability()
    R["tail"] = tail_study()
    R["ratings"] = ratings()
    R["iface"] = interfaces()
    R["prints"] = [dict(part=p[0], material=p[1], box=p[2], orient=p[3], grams=p[4]) for p in PRINTS]
    R["bom"] = [dict(part=b[0], qty=b[1], usd=b[2], note=b[3]) for b in BOM]
    R["bom_total"] = sum(b[2] for b in BOM)
    return R


def report():
    P = print
    P("MASS (docked, sled aft)")
    for r in R["mass_docked_aft"]["rows"]:
        P(f"  {r['item']:24s} {r['m']:6.3f} kg  d {r['d']*1e3:5.0f}  z {r['z']*1e3:4.0f}   {r['note']}")
    for k in ("mass_docked_aft", "mass_alone_fwd", "mass_docked_aft_4"):
        m = R[k]; P(f"  {k:18s} total {m['m']:.2f} kg  CoM d {m['d']*1e3:.0f}  z {m['z']*1e3:.0f}  front share {m['share']*100:.1f} %")
    t = R["trim"]; P("TRIM"); P(f"  horse without packs: {t['horse_no_packs']['m']:.2f} kg at d {t['horse_no_packs']['d']*1e3:.0f}")
    for k, o in t["options"].items():
        P(f"  {k:26s} docked {o['share_docked']*100:5.1f} %  alone {o['share_alone']*100:5.1f} %  trot foot F/R {o['front_foot_trot']:.0f}/{o['rear_foot_trot']:.0f} N  centaur {o['m_centaur']:.2f} kg  +{o['extra_mass']:.2f} kg  {o['actuator']}")
    for n, o in t["travel_needed"].items():
        P(f"  {n} packs: c for 58 % docked {o['c_docked_58']*1e3:.0f}, 52 % {o['c_docked_52']*1e3:.0f}, 50 % alone {o['c_alone_50']*1e3:.0f}; travel {o['travel_58']*1e3:.0f} / {o['travel_52']*1e3:.0f};"
          f" per 100 mm: docked {o['per_100mm_docked']*100:.2f} pts, alone {o['per_100mm_alone']*100:.2f} pts; at stops docked {o['share_docked_at_stops'][0]*100:.1f}-{o['share_docked_at_stops'][1]*100:.1f}, alone {o['share_alone_at_stops'][0]*100:.1f}-{o['share_alone_at_stops'][1]*100:.1f}")
    P("  neck setback:", {k: (round(v['S2'] * 100, 1), round(v['S4'] * 100, 1)) for k, v in t["neck_setback"].items()}, f"  per 10 mm {t['per_10mm_neck']*100:.2f} pts")
    P("  hips moved:", {k: round(v['share'] * 100, 1) for k, v in t["hips_moved"].items()})
    P("  stance offset:", {k: (round(v['share'] * 100, 1), round(v['hip_torque_front'], 2), round(v['copper_W_front'], 1)) for k, v in t["stance_offset"].items()})
    P("  trim moments N m:", {k: round(v, 1) for k, v in t["trim_moments"].items()})
    s = R["sled"]; P("SLED"); P(f"  lead angle {s['lead_angle']:.1f} deg, friction angle {s['friction_angle']:.1f} deg, eff {s['efficiency']:.2f}, locks {s['self_locking']} (needs mu > {s['mu_min_lock']:.3f})")
    P(f"  screw {s['screw_rpm']:.0f} rpm, {s['speed']*1e3:.1f} mm/s, full travel {s['time_full']:.0f} s (direct drive {s['time_direct']:.0f} s), {s['turns']:.0f} turns")
    for n in (2, 4):
        o = s[f"m{n}"]; P(f"  {n} packs: {o['m']:.2f} kg, move force {o['F_move']:.1f} N, servo {o['T_servo_move']*1e3:.0f} mN m; " + "; ".join(f"{k}: " + ", ".join(f"{a} {b:.0f} N" for a, b in v.items()) for k, v in o["cases"].items()))
    P(f"  nut rating {s['nut_rating']:.0f} N (est.), buckling {s['buckling']:.0f} N, servo thrust at 0.5 N m {s['thrust_at_limit']:.0f} N, stall {s['servo_thrust_stall']:.0f} N; shoe p landing {s['shoe_pressure_landing']/1e6:.2f} MPa, side {s['shoe_pressure_side']/1e6:.2f}; loop {s['loop_len']*1e3:.0f} long, {s['loop_height']*1e3:.0f} high")
    P("FRAME")
    for k, o in R["frame"].items():
        P(f"  {k:22s} frame {o['frame_mass']:.2f} kg  twist stiffness {o['k_twist']:.0f} N m/rad  (model mass {o['mass']:.2f} kg, share {o['share']*100:.1f} %)")
        for c, r in o["cases"].items():
            P(f"      {c:28s} sag {r['sag']*1e3:6.2f} mm  side {r['side']*1e3:6.2f} mm  roll {r['roll']:6.2f} deg  pitch {r['pitch']:6.2f} deg  carbon {r['carbon_sig']/1e6:6.1f} MPa (shear {r['carbon_tau']/1e6:5.1f})  print {r['print_sig']/1e6:5.1f} MPa  resid {r['resid']:.1e}")
    j = R["joints_K"]; P("JOINTS (K)")
    for c, r in j["per_case"].items():
        P(f"  {c:28s} " + "  ".join(f"{k} {v/1e6:.1f}MPa" if k.endswith(("sig", "tau")) else f"{k} {v:.1f}" for k, v in r.items()))
    P("  clamp:", {k: (round(v / 1e6, 2) if v > 1e4 else round(v, 1)) for k, v in j["clamp"].items()})
    P("  hip face:", {k: round(v, 1) for k, v in j["hip_face"].items()}, " ear root:", {k: round(v, 1) for k, v in j["ear_root"].items()})
    P("  neck bolts:", {k: round(v, 2) for k, v in j["neck_bolts"].items()}, " handle:", round(j["handle_horse"]["sig"] / 1e6), round(j["handle_centaur"]["sig"] / 1e6), "MPa")
    sp = R["spine"]; P("SPINE"); P(f"  body bending moment standing: max {sp['M_max']:.1f} N m at d {sp['M_max_d']*1e3:.0f}; at a waist at d 250: {sp['waist_static']:.1f} N m")
    P("  levade:", {k: (round(v['foot_ahead'] * 1e3), round(v['hip_torque'], 1)) for k, v in sp["levade"].items()}, f"balance at {sp['levade_balance_deg']:.0f} deg")
    P(f"  waist lift: {sp['waist_lift']['m_fore']:.1f} kg x {sp['waist_lift']['arm']*1e3:.0f} mm = {sp['waist_lift']['torque']:.1f} N m; joint mass {sp['waist_mass']:.2f} kg; stride gain {sp['waist_stride_gain']*1e3:.0f} mm")
    P(f"  bound: front foot peak {sp['bound']['front_foot_peak']:.0f} N vs trot {sp['bound']['trot_peak']:.0f} N (x{sp['bound']['ratio']:.2f}); bump: ", {k: round(v, 1) for k, v in sp["bump"].items()})
    for tag in ("power", "power4"):
        p = R[tag]; P(f"POWER ({tag}: {p['m']:.2f} kg, front {p['share']*100:.1f} %, idle {p['idle_W']:.1f} W, source {p['r_source']*1e3:.1f} mOhm, usable {p['usable_Wh']:.0f} Wh)")
        for gname, g in p["gaits"].items():
            P(f"  {gname:13s} copper {g['copper']:5.1f} + mech {g['mech']:5.1f} + idle {g['idle']:.1f} = {g['P']:5.1f} W  I {g['I_avg']:.1f} A  peak {g['P_peak']:.0f} W / {g['I_peak']:.1f} A at {g['v_at_peak']:.2f} V"
              f"  leg F {g['leg_front_rms_A']:.1f}/{g['leg_front_peak_A']:.1f} A  R {g['leg_rear_rms_A']:.1f}/{g['leg_rear_peak_A']:.1f} A  pack {g['pack_rms_A']:.1f}/{g['pack_peak_A']:.1f} A  {g['minutes']:.0f} min  {g['km']:.1f} km" + (f"  CoT {g['cot_total']:.2f}" if g["cot_total"] else ""))
        P(f"  get up {p['get_up']['P']:.0f} W, {p['get_up']['I']:.1f} A; stall one {p['stall']['P_one']:.0f} W / {p['stall']['I_one']:.1f} A, leg {p['stall']['I_leg']:.0f} A, all {p['stall']['I_all']:.0f} A")
    p = R["power"]
    for gname, js in p["joints"].items():
        P(f"  {gname:7s} " + "  ".join(f"{k} {v['motor_rms']:.1f}/{v['motor_peak']:.1f} ({v['copper_rms']:.1f} W, {v['t_allowed_at_peak']:.0f} s)" for k, v in js.items()))
    P("  wires:", {k: {a: round(b, 4) for a, b in v.items()} for k, v in p["wires"].items()})
    P("  regen:", {k: round(v, 2) for k, v in p["regen"].items()}, " precharge:", {k: round(v, 2) for k, v in p["precharge"].items()})
    P("  cooling:", {k: round(v, 3) for k, v in p["cooling"].items()})
    P("  F1 (packs mid) trot front hfe peak:", round(R["power_F1"]["joints"]["trot"]["front hfe"]["peak"], 2), " S2:", round(p["joints"]["trot"]["front hfe"]["peak"], 2), " S4:", round(R["power4"]["joints"]["trot"]["front hfe"]["peak"], 2))
    c = R["can"]; P("CAN", c["bits_typ"], c["bits_worst"])
    for k, v in c["rows"].items():
        P(f"  {k:28s} {v['load_typ']*100:5.0f} %  worst {v['load_worst']*100:5.0f} %")
    P("STABILITY")
    for k, v in R["stability"].items():
        P(f"  {k:24s} {v['m']:.2f} kg  d {v['d']*1e3:.0f} z {v['z']*1e3:.0f}  front {v['share']*100:.1f} %  tip side {v['tip_side']:.1f} fwd {v['tip_fwd']:.1f} back {v['tip_back']:.1f} deg  brake {v['brake_g']:.2f} g  rear-lift margin {v['margin_rear_lift']*1e3:.0f} mm, front-lift sway {v['sway_front_lift']*1e3:.0f} mm  foot F/R {v['front_foot_stand']:.0f}/{v['rear_foot_stand']:.0f} N")
    P("TAIL", {k: (round(v, 3) if not isinstance(v, str) else v) for k, v in R["tail"].items()})
    P("RATINGS")
    for r in R["ratings"]:
        P(f"  {r['channel']:48s} | {r['rating']:44s} | {r['stand']:14s} | {r['walk']:12s} | {r['trot']:12s} | {r['other']}")
    i = R["iface"]; mmf = lambda t: tuple(round(v * 1e3) for v in t)
    P("INTERFACES (mm)  tray 2 packs d", mmf(i["tray2"]), " 4 packs d", mmf(i["tray4"]), " tray z", mmf(i["tray_z"]), " half width", round(i["tray_half_width"] * 1e3),
      " socket floors above z", round(i["socket_floor_z"] * 1e3), " skids z", round(i["skid_z"] * 1e3))
    P("  shoes forward d", mmf(i["shoes_fwd"]), " aft d", mmf(i["shoes_aft"]), " rear saddle d", mmf(i["saddle_rear"]), " croup clamp d", mmf(i["clamp_rear"]),
      " screw z", round(i["screw"]["z"] * 1e3), "d", round(i["screw"]["d0"] * 1e3), "to", round(i["screw"]["d1"] * 1e3), " deck z", round(i["deck_z"] * 1e3), " handle top", round(i["handle_top"] * 1e3))
    P("  half width at the tubes", round(i["tube_half_width"] * 1e3, 1), " at the yokes", round(i["yoke_half_width"] * 1e3), " neck couple per side at 3 g", round(i["neck_couple_3g"]), "N",
      " kneel clearance", round(i["kneel_clearance"] * 1e3), " tubes", round(i["tube_len"] * 1e3), "long, x", mmf(i["tube_x"]))
    P("PRINTS", sum(p[4] * (2 if "x 2" in p[0] else 12 if "x 12" in p[0] else 4 if "x 4" in p[0] else 1) for p in PRINTS), "g;  BOM $", R["bom_total"])



# =====================================================================================================================
# 10. Sketches
# =====================================================================================================================
C = sk3d.COL
CARBON, PRINT, PRINT2, STEEL, ELEC, BRASS, DECK = "#2b2f36", C["horse"], "#8fb0d0", "#b8bec6", "#2e9e5b", "#c9a227", "#d9dde2"
RED = C["hi"]; FS = 11.5


def draw_sockets(sc, alpha=0.5):
    for (x, y), a in zip(SOCK_XY, (45, 135, 225, 315)):
        sc.box((x, y, (Z_BELLY + Z_PLATE) / 2), (0.016, 0.042, Z_PLATE - Z_BELLY), sk3d.rot("z", a), C["octo"], alpha, sub=1)
    sc.ring((-D_NECK, 0), 0.100, 0.118, Z_PLATE - 0.030, Z_PLATE, C["ghost"], alpha)


def draw_hips(sc, alpha=1.0):
    for x in (0.0, -L_HIP):
        for s in (1, -1):
            sc.cyl((x, s * (Y_FACE + 0.004), YOKE_Z), (x, s * (Y_FACE + 0.040), YOKE_Z), 0.040, C["act"], alpha, n=16)


def draw_legs(sc, alpha=1.0):
    for x, kx in ((0.0, 0.05), (-L_HIP, -0.05)):
        for s in (1, -1):
            hip = np.array([x, s * (Y_FACE + 0.045), YOKE_Z]); foot = np.array([x, s * Y_FOOT, 0.02]); knee = np.array([x + kx, s * 0.165, 0.19])
            sc.tube([hip, knee, foot], 0.013, PRINT, alpha); sc.sphere(foot, 0.022, C["tpu"], alpha)


def draw_girdles(sc, front_tie=True):
    for x in (0.0, -L_HIP):
        for s in (1, -1):
            sc.box((x, s * Y_TUBE, 0.310), (0.040, 0.026, 0.085), fc=PRINT)
            sc.box((x, s * (Y_FACE + 0.002), YOKE_Z), (0.060, 0.004, 0.060), fc=PRINT2)
        sc.box((x, 0, YOKE_Z), (0.040, 2 * Y_FACE, 0.030), fc=PRINT)
    if front_tie:
        sc.box((0, 0, Z_TUBE), (0.034, 2 * Y_TUBE - 0.026, 0.022), fc=PRINT)


def draw_K(sc, c=None, n=2, deck=True, extras=True):
    c = SLED["c_aft"] if c is None else c
    for s in (1, -1):
        sc.cyl((TUBE_X[0], s * Y_TUBE, Z_TUBE), (TUBE_X[1], s * Y_TUBE, Z_TUBE), TUBE["od"] / 2, CARBON, n=14)
    draw_girdles(sc)
    sc.box((-D_CRADLE[0], 0, Z_TUBE + 0.002), (0.032, 2 * Y_TUBE - 0.026, 0.026), fc=PRINT)
    for d in D_CRADLE:
        for s in (1, -1):
            sc.box((-d, s * Y_TUBE, 0.287), (0.032, 0.034, 0.038), fc=PRINT)
    # sled
    dp = c + (SLED["off2"] if n <= 2 else SLED["off4"]); Lp = PACK["L"] * (1 if n <= 2 else 2)
    sc.box((-dp, 0, 0.2555), (Lp + 0.006, 0.106, 0.003), fc=DECK)
    for k in range(1 if n <= 2 else 2):
        xk = -dp + (0 if n <= 2 else (k - 0.5) * PACK["L"])
        for y in (0.0255, -0.0255):
            sc.box((xk, y, SLED["z_pack"]), (PACK["L"] - 0.003, PACK["w"], PACK["h"]), fc=C["pack"])
    for s in (1, -1):
        for o in (-SLED["shoe"], SLED["shoe"]):
            sc.cyl((-(c + o) - 0.010, s * Y_TUBE, Z_TUBE), (-(c + o) + 0.010, s * Y_TUBE, Z_TUBE), 0.0175, C["tpu"], n=14)
    sc.box((-c, 0, 0.3105), (0.018, 0.112, 0.008), fc=PRINT2)
    sc.cyl((-c - 0.009, 0, 0.318), (-c + 0.009, 0, 0.318), 0.011, BRASS, n=12)
    sc.cyl((-0.190, 0, 0.318), (-0.452, 0, 0.318), 0.004, STEEL, n=8)
    sc.box((-0.440, 0, 0.326), (0.022, 0.040, 0.034), fc=PRINT2)
    sc.box((-0.484, 0, 0.352), (0.045, 0.025, 0.035), fc=C["act"])
    sc.cyl((-0.455, 0, 0.352), (-0.461, 0, 0.352), 0.019, C["belt"], n=16); sc.cyl((-0.455, 0, 0.318), (-0.461, 0, 0.318), 0.0065, C["belt"], n=10)
    if extras:   # pack leads: rolling loop from the sled to the deck
        x0 = -c - 0.03; xr = x0 - SLED["travel"] / 2 - 0.02 + (c - SLED["c_fwd"]) / 2
        sc.tube([(x0, 0.030, 0.306), (xr, 0.030, 0.306), (xr - 0.020, 0.030, 0.326), (xr, 0.030, 0.346), (-0.300, 0.030, 0.346)], 0.003, "#c9661f", n=6, balls=False)
    if deck:
        sc.box((-0.292, 0, 0.349), (0.236, 0.124, 0.003), fc=DECK)
        sc.box((-0.335, 0.0, 0.358), (0.085, 0.075, 0.014), fc="#c9862b")          # power board: fuses, shunt, bus
        sc.box((-0.235, 0.028, 0.355), (0.061, 0.018, 0.008), fc=ELEC)            # Teensy 4.1
        sc.box((-0.235, -0.025, 0.355), (0.050, 0.040, 0.008), fc=ELEC)           # CAN Pals + IMU
        sc.box((-0.395, 0.035, 0.357), (0.030, 0.030, 0.012), fc="#444a52"); sc.box((-0.395, -0.035, 0.357), (0.030, 0.030, 0.012), fc="#444a52")   # bucks
    if extras:
        sc.tube([(-0.203, 0, 0.400), (-0.212, 0, 0.432), (-0.428, 0, 0.432), (-0.440, 0, 0.378)], 0.008, CARBON, n=8)     # handle
        sc.cyl((-0.508, 0.0, 0.352), (-0.530, 0.0, 0.352), 0.013, RED, n=12)                                               # loop key
        sc.tube([(-0.530, 0, 0.352), (-0.575, 0, 0.335), (-0.600, 0, 0.270)], 0.006, C["tpu"], n=6)                        # lanyard tail
        sc.cyl((-0.470, 0.030, 0.372), (-0.470, 0.030, 0.392), 0.014, RED, n=12)                                           # e-stop
        for x in (0.0, -L_HIP):
            for s in (1, -1):
                sc.box((x, s * Y_TUBE, 0.259), (0.110, 0.022, 0.014), fc=C["tpu"])


def ell_tube(sc, x0, x1, ry, rz, zc, fc, alpha=1.0, n=18, a0=-200, a1=20):
    """Open elliptical shell along x (a fairing): angles in the y-z plane, measured from +y."""
    th = np.radians(np.linspace(a0, a1, n + 1)); xs = np.linspace(x0, x1, 5)
    for i in range(4):
        for j in range(n):
            sc.poly([(xs[i], ry * np.cos(th[j]), zc + rz * np.sin(th[j])), (xs[i + 1], ry * np.cos(th[j]), zc + rz * np.sin(th[j])),
                     (xs[i + 1], ry * np.cos(th[j + 1]), zc + rz * np.sin(th[j + 1])), (xs[i], ry * np.cos(th[j + 1]), zc + rz * np.sin(th[j + 1]))], fc, alpha)


def draw_fairings(sc, alpha=1.0):
    col, col2 = "#6f8fb3", "#557aa3"
    ell_tube(sc, -0.185, -0.425, 0.092, 0.078, 0.335, col, alpha, a0=0, a1=360)                 # barrel
    ell_tube(sc, 0.030, -0.030, 0.105, 0.085, 0.335, col2, alpha, a0=0, a1=360)                 # chest ring
    sc.dome((0.030, 0, 0.335), 0.085, 0.085, col2, alpha, n=7)                                  # placeholder, replaced below
    ell_tube(sc, -0.425, -0.500, 0.098, 0.082, 0.335, col2, alpha, a0=0, a1=360)                # croup ring


def scene(fig, pos, **kw):
    sc = sk3d.Scene(fig, pos, **kw); sc.ax.patch.set_visible(False)        # overlapping axes must not hide their neighbours
    return sc


def callout(sc, p, frac, s, ha="center", va="center"):
    """Label at an axes-fraction position with a leader to the 3D point p.  Call after sc.done()."""
    from mpl_toolkits.mplot3d import proj3d
    x2, y2, _ = proj3d.proj_transform(p[0], p[1], p[2], sc.ax.get_proj())
    sc.ax.annotate(s, xy=(x2, y2), xycoords="data", xytext=frac, textcoords="axes fraction", fontsize=FS, ha=ha, va=va, zorder=1e6,
                   arrowprops=dict(arrowstyle="-", color="#444a52", lw=0.9, shrinkA=2, shrinkB=0),
                   bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85))


def txt(fig, x, y, s, fs=FS, weight="normal", color="k", ha="left", va="top"):
    fig.text(x, y, s, fontsize=fs, fontweight=weight, color=color, ha=ha, va=va, linespacing=1.3)


def table(fig, x, y, cols, rows, fs=FS, dy=0.031, head=True, hi=None):
    """cols: list of (title, x offset, ha).  rows: list of lists of strings.  hi: index of a row to highlight."""
    if head:
        for (t, dx, ha) in cols:
            txt(fig, x + dx, y, t, fs, "bold", ha=ha)
        y -= dy * 1.05
    for i, r in enumerate(rows):
        col = RED if (hi is not None and i in (hi if isinstance(hi, (list, tuple)) else [hi])) else "k"
        for (t, dx, ha), v in zip(cols, r):
            txt(fig, x + dx, y, v, fs, "bold" if col != "k" else "normal", col, ha)
        y -= dy
    return y


# ---------------------------------------------------------------------------------------------------------------- sheet 1
def sheet_frame():
    F = R["frame"]; sp = R["spine"]
    fig = sk3d.figure(16, 9, "Equo-1 body frame: four ways to build the spine (loads: octopus 126 N at the withers, trot diagonal, 2.5 g landing, 3 g side hit)")
    names = list(F.keys()); lo, hi = (-0.56, -0.20, 0.235), (0.09, 0.20, 0.545)
    titles = ["A  Printed monocoque", "B  Dorsal + keel tube", "C  Plate sandwich", "K  Twin keel tubes  << recommended"]
    notes = [["3 bolted PA-CF box sections", "sockets cut through the shell", "no room for a sled; heavy"],
             ["2 carbon tubes on the centreline", "run through the middle of the neck", "tubes carry the twist in shear"],
             ["2 mm carbon plates top and belly", "needs CNC-cut plate, 530 long", "stiff in twist, soft between bulkheads"],
             ["2 carbon tubes under everything", "they are also the sled rails", "both cut from one 1 m tube"]]
    for k, nm in enumerate(names):
        sc = scene(fig, [0.005 + 0.248 * k, 0.52, 0.245, 0.41], elev=20, azim=-62)
        col = RED if k == 3 else "k"
        txt(fig, 0.015 + 0.248 * k, 0.925, titles[k], 13, "bold", col)
        if k == 0:
            for (x0, x1, cc) in ((0.03, -0.15, PRINT), (-0.15, -0.33, PRINT2), (-0.33, -0.50, PRINT)):
                sc.box(((x0 + x1) / 2, 0, 0.36), (x0 - x1, 0.150, 0.100), fc=cc)
            for x in (-0.15, -0.33):
                sc.box((x, 0, 0.36), (0.006, 0.164, 0.114), fc="#33506f")
            for x in (0.0, -L_HIP):
                for s in (1, -1):
                    sc.box((x, s * 0.095, YOKE_Z), (0.040, 0.040, 0.030), fc=PRINT)
        elif k == 1:
            for z in (0.392, 0.328):
                sc.cyl((0.03, 0, z), (-0.47, 0, z), 0.0125, CARBON, n=14)
            for x in (0.0, -L_HIP):
                sc.box((x, 0, 0.36), (0.030, 2 * Y_FACE, 0.100), fc=PRINT)
            sc.box((-0.30, 0, 0.36), (0.020, 0.050, 0.090), fc=PRINT)
            for y in (0.040, -0.040):
                sc.box((-0.345, y, 0.360), (PACK["L"], PACK["h"], PACK["w"]), fc=C["pack"])
        elif k == 2:
            for x in (0.0, -0.055, -0.150, -0.30, -L_HIP):
                sc.box((x, 0, 0.36), (0.020, 0.140, 0.094), fc=PRINT)
            for x in (0.0, -L_HIP):
                for s in (1, -1):
                    sc.box((x, s * 0.095, YOKE_Z), (0.040, 0.040, 0.030), fc=PRINT)
            for y in (0.0255, -0.0255):
                sc.box((-0.37, y, 0.340), (PACK["L"], PACK["w"], PACK["h"]), fc=C["pack"])
            for z in (0.4105, 0.3095):
                sc.box((-0.235, 0, z), (0.530, 0.150, 0.003), fc=CARBON, alpha=0.92)
        else:
            draw_K(sc, extras=False, deck=False)
        draw_sockets(sc); draw_hips(sc)
        sc.done(lo, hi)
        o = F[nm]; c = o["cases"]; x = 0.015 + 0.248 * k
        land, trot, diag = c["landing 2.5 g, four feet"], c["trot diagonal x 1.4"], c["landing 2.5 g, one diagonal"]
        if k == 0:
            stress = [f"worst stress: shell {diag['shell_sig']/1e6:.1f} of {S_PA_Z/1e6:.0f} MPa", "(across the print layers)"]
        else:
            stress = [f"worst stress: carbon {diag['carbon_sig']/1e6:.0f} of {S_CF/1e6:.0f} MPa", f"carbon shear {diag['carbon_tau']/1e6:.0f} of {TAU_CF/1e6:.0f} MPa (est. limits)"]
        lines = [f"frame {o['frame_mass']*1e3:.0f} g (est.)", f"neck sag, 2.5 g landing: {land['sag']*1e3:.1f} mm",
                 f"neck roll in a trot: {abs(trot['roll']):.2f} deg", f"twist stiffness {o['k_twist']:.0f} N m/rad"] + stress
        txt(fig, x, 0.535, "\n".join(lines), FS, color=col)
        txt(fig, x, 0.360, "\n".join(notes[k]), FS, color="#444a52")
    # bottom strip: spine articulation
    fig.add_artist(plt.Line2D([0.015, 0.985], [0.255, 0.255], color="#9aa7b4", lw=1))
    txt(fig, 0.015, 0.245, "Should the spine bend?", 13, "bold")
    cols = [("", 0.0, "left"), ("what it buys", 0.150, "left"), ("what it costs", 0.455, "left")]
    lev = sp["levade"]["30"]; bp = sp["bump"]
    rows = [["Rigid  << recommended", "nothing lost: kneel, walk and trot need no joint", f"0 g.  A 30 deg rear-up needs {lev['hip_torque']:.0f} N m at each hind hip (CyberGear peak 12 N m)"],
            ["Powered waist pitch", f"+{sp['waist_stride_gain']*1e3:.0f} mm stride in a bound; lifts the forehand", f"+{sp['waist_mass']:.1f} kg; holds {sp['waist_static']:.1f} N m just standing, {sp['waist_lift']['torque']:.0f} N m to lift; blocks the sled rail; bound peaks x{sp['bound']['ratio']:.1f}"],
            ["Passive roll joint", f"a 20 mm bump swings {bp['stiff position legs, 20 N/mm (est.)']:.0f} N per foot on stiff legs", f"not needed: impedance legs cut that to {bp['impedance legs, 3 N/mm (est.)']:.0f} N (mean foot load {bp['mean_foot_load']:.0f} N)"]]
    table(fig, 0.015, 0.205, cols, rows, FS, dy=0.037, hi=0)
    txt(fig, 0.015, 0.045, "Beam model with inertia relief (est. stiffness values). All four are stiff and strong enough; the choice is packaging: only K leaves a straight rail for the ballast sled and keeps the neck sockets clear.", FS, color="#444a52")
    sk3d.save(fig, os.path.join(HERE, "body_frame.png"))


# ---------------------------------------------------------------------------------------------------------------- 2D side view
def side_view(ax, c_list=((SLED["c_aft"], "solid"),), n=2, octo=True, dims=True, com_marks=True, fs=FS):
    mm = 1e3
    ax.plot([-640, 140], [0, 0], color="#9aa7b4", lw=2)
    for x, kx in ((0, 45), (-440, -45)):
        ax.plot([x, x + kx, x], [361, 190, 12], color=PRINT, lw=5, solid_capstyle="round", zorder=2)
        ax.add_patch(Circle((x, 361), 40, fc=C["act"], ec="none", zorder=3)); ax.add_patch(Circle((x, 12), 14, fc=C["tpu"], ec="none", zorder=3))
    ax.add_patch(Rectangle((TUBE_X[1] * mm, (Z_TUBE - 0.0125) * mm), (TUBE_X[0] - TUBE_X[1]) * mm, 25, fc=CARBON, ec="none", zorder=4))
    for x in (0, -440):
        ax.add_patch(Rectangle((x - 20, 268), 40, 108, fc=PRINT, ec="none", alpha=0.85, zorder=3.5))
    for d in D_CRADLE:
        ax.add_patch(Rectangle((-d * mm - 16, 268), 32, 38, fc=PRINT, ec="none", zorder=4.5))
    for xs in (-D_NECK * mm + 49.5, -D_NECK * mm - 49.5):
        ax.add_patch(Rectangle((xs - 20.5, 310), 41, 224, fc=C["octo"], ec="none", alpha=0.45, zorder=1))
    ax.add_patch(Rectangle((-D_NECK * mm - 118, 504), 236, 30, fc=C["ghost"], ec="none", zorder=1))
    if octo:
        th = np.linspace(0, np.pi, 40)
        ax.add_patch(Polygon(np.c_[-D_NECK * mm + 125 * np.cos(th), 540 + 150 * np.sin(th)], fc=C["octo"], ec="none", alpha=0.30, zorder=0))
        ax.add_patch(Rectangle((-D_NECK * mm - 90, 634), 180, 124, fc=C["octo2"], ec="none", alpha=0.30, zorder=0))
    ax.add_patch(Rectangle((-410, 347), 236, 4, fc="#8a939c", ec="none", zorder=4))                    # deck
    ax.add_patch(Rectangle((-378, 351), 85, 16, fc="#c9862b", ec="none", zorder=4)); ax.add_patch(Rectangle((-266, 351), 61, 9, fc=ELEC, ec="none", zorder=4))
    ax.plot([-452, -190], [318, 318], color=STEEL, lw=2.5, zorder=5)
    ax.add_patch(Rectangle((-506, 334), 45, 35, fc=C["act"], ec="none", zorder=4))
    ax.plot([-203, -212, -428, -440], [400, 432, 432, 378], color=CARBON, lw=3.5, zorder=3)
    ax.plot([-506, -535, -580, -605], [352, 352, 335, 270], color=C["tpu"], lw=4, zorder=3); ax.add_patch(Circle((-520, 352), 10, fc=RED, ec="none", zorder=5))
    for c, style in c_list:
        dp = c + (SLED["off2"] if n <= 2 else SLED["off4"]); Lp = 155 * (1 if n <= 2 else 2)
        if style == "solid":
            ax.add_patch(Rectangle((-dp * mm - Lp / 2, 257.5), Lp, 45, fc=C["pack"], ec="k", lw=0.8, zorder=6))
            ax.add_patch(Rectangle((-c * mm - 35, 263), 70, 34, fc="none", ec=C["tpu"], lw=2, zorder=7))
        else:
            ax.add_patch(Rectangle((-dp * mm - Lp / 2, 257.5), Lp, 45, fc="none", ec=C["pack"], lw=2, ls="--", zorder=6))
    ax.set_aspect("equal"); ax.axis("off")


def com_mark(ax, d, z, color, label, dx=12, dy=10, fs=FS, ha="left"):
    ax.add_patch(Circle((-d * 1e3, z * 1e3), 11, fc="white", ec=color, lw=2.2, zorder=9))
    ax.plot([-d * 1e3 - 11, -d * 1e3 + 11], [z * 1e3, z * 1e3], color=color, lw=1.6, zorder=10); ax.plot([-d * 1e3, -d * 1e3], [z * 1e3 - 11, z * 1e3 + 11], color=color, lw=1.6, zorder=10)
    ax.text(-d * 1e3 + dx, z * 1e3 + dy, label, color=color, fontsize=fs, fontweight="bold", ha=ha, va="bottom", zorder=11,
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.8))


def dim(ax, x0, x1, y, label, fs=FS, color="k", up=True, tick=14):
    ax.annotate("", xy=(x1, y), xytext=(x0, y), arrowprops=dict(arrowstyle="<->", color=color, lw=1.3))
    for x in (x0, x1):
        ax.plot([x, x], [y - tick, y + tick], color=color, lw=1.0)
    ax.text((x0 + x1) / 2, y + (8 if up else -8), label, fontsize=fs, ha="center", va="bottom" if up else "top", color=color)


# ---------------------------------------------------------------------------------------------------------------- sheet 2
def sheet_trim():
    T = R["trim"]; S = R["sled"]; O = T["options"]
    fig = sk3d.figure(16, 9, "Equo-1 balance trim: the packs ride a sled on the keel tubes")
    # side view with both sled positions
    ax = fig.add_axes([0.005, 0.50, 0.50, 0.43]); side_view(ax, ((SLED["c_fwd"], "dashed"), (SLED["c_aft"], "solid")))
    md, ma = R["mass_docked_aft"], R["mass_alone_fwd"]
    com_mark(ax, md["d"], md["z"], RED, f"docked, sled aft: front legs carry {md['share']*100:.0f} %", dx=-18, dy=14, ha="right")
    ax.plot([-ma["d"] * 1e3, 92], [ma["z"] * 1e3, 292], color="#1f7a44", lw=1.0, zorder=8)
    com_mark(ax, ma["d"], ma["z"], "#1f7a44", f"alone, sled forward: {ma['share']*100:.0f} %", dx=315, dy=-36)
    dim(ax, -(SLED["c_fwd"] + SLED["off2"]) * 1e3, -(SLED["c_aft"] + SLED["off2"]) * 1e3, 222, f"sled travel {SLED['travel']*1e3:.0f} mm, {S['time_full']:.0f} s", up=False)
    ax.text(-640, 268, "2 packs, 1.62 kg", fontsize=FS, color=C["pack"], ha="right", va="center", fontweight="bold")
    o = O["S2 sled, 2 packs"]
    for x, F in ((0, o["front_foot_trot"]), (-440, o["rear_foot_trot"])):
        ax.annotate("", xy=(x + 70, 95), xytext=(x + 70, 5), arrowprops=dict(arrowstyle="-|>", color=RED, lw=2))
        ax.text(x + 80, 50, f"{F:.0f} N in a trot", fontsize=FS, color=RED, va="center")
    ax.set_xlim(-650, 240); ax.set_ylim(-10, 780)
    # mechanism close-up
    sc = scene(fig, [0.0, 0.115, 0.50, 0.375], elev=24, azim=-118)
    draw_K(sc, c=0.300, deck=False, extras=True)
    sc.done((-0.60, -0.17, 0.235), (-0.10, 0.17, 0.40))
    callout(sc, (-0.380, 0.030, 0.326), (-0.12, 0.84), "pack leads:\nrolling loop")
    callout(sc, (-0.484, -0.012, 0.365), (-0.12, 0.52), "STS3215\n+ 3:1 belt")
    callout(sc, (-0.235, 0, 0.318), (0.50, 0.97), "Tr8x2 screw, self-locking")
    callout(sc, (-0.300, -0.010, 0.322), (0.84, 0.90), "brass nut on a bridge")
    callout(sc, (-0.270, -0.050, 0.285), (0.88, 0.30), "2 packs abreast\nbetween the rails")
    callout(sc, (-0.325, -Y_TUBE, Z_TUBE - 0.015), (0.50, 0.05), "4 split shoes (PETG on carbon)")
    m2, m4 = S["m2"], S["m4"]
    lines = [f"Screw: lead angle {S['lead_angle']:.1f} deg, friction angle {S['friction_angle']:.1f} deg, so it holds with no power.",
             f"Screw load (2 / 4 packs): moving {m2['F_move']:.0f} / {m4['F_move']:.0f} N, 3 g crash {m2['cases']['3 g nose-on crash (est.)']['screw']:.0f} / {m4['cases']['3 g nose-on crash (est.)']['screw']:.0f} N; nut good for {S['nut_rating']:.0f} N (est.).",
             f"Rail load: 2.5 g landing {m2['cases']['2.5 g landing, level']['rail_z']:.0f} / {m4['cases']['2.5 g landing, level']['rail_z']:.0f} N, 3 g side hit {m2['cases']['3 g side hit']['rail_y']:.0f} / {m4['cases']['3 g side hit']['rail_y']:.0f} N."]
    txt(fig, 0.015, 0.105, "\n".join(lines), FS)
    # chart: share against pack position
    ax = fig.add_axes([0.555, 0.565, 0.425, 0.34])
    dps = np.linspace(0.10, 0.75, 60)
    ax.axhspan(52, 58, color="#f3c9c5", alpha=0.6, lw=0); ax.axhline(50, color="#1f7a44", lw=1.2, ls=":")
    ax.axvspan((SLED["c_fwd"] + SLED["off2"]) * 1e3, (SLED["c_aft"] + SLED["off2"]) * 1e3, color="#d8d2ee", alpha=0.7, lw=0)
    for n, ls in ((2, "-"), (4, "--")):
        off = SLED["off2"] if n == 2 else SLED["off4"]
        ax.plot(dps * 1e3, [share(mass_table(n, d - off, True)) * 100 for d in dps], color=RED, ls=ls, lw=2.2, label=f"docked, {n} packs")
        ax.plot(dps * 1e3, [share(mass_table(n, d - off, False)) * 100 for d in dps], color="#1f7a44", ls=ls, lw=2.2, label=f"alone, {n} packs")
    ax.axvline(440, color="#444a52", lw=1, ls=":"); ax.text(444, 31.5, "rear hips", fontsize=FS, color="#444a52", rotation=90, va="bottom")
    ax.text(640, 56.6, "docked target", fontsize=FS, color=RED, ha="center", va="top"); ax.text(293, 31.5, "sled travel", fontsize=FS, color="#5b3fa8", ha="center")
    ax.set_xlim(100, 750); ax.set_ylim(30, 68); ax.set_xlabel("pack centre behind the front hips, mm", fontsize=FS); ax.set_ylabel("front legs carry, %", fontsize=FS)
    ax.tick_params(labelsize=FS); ax.legend(fontsize=11, ncol=2, loc="lower left", bbox_to_anchor=(0.0, 1.0), frameon=False, columnspacing=1.2, handlelength=2.2)
    for sp_ in ("top", "right"):
        ax.spines[sp_].set_visible(False)
    # options table
    cols = [("Trim option", 0.0, "left"), ("docked", 0.228, "right"), ("alone", 0.283, "right"), ("front foot", 0.358, "right"), ("adds", 0.425, "right")]
    keys = ["F1 fixed, mid body", "F2 fixed, croup", "S2 sled, 2 packs", "S4 sled, 4 packs", "T1 counterweight tail", "T2 packs in a swing tail", "S2 + neck at 150"]
    rows = [[k, f"{O[k]['share_docked']*100:.0f} %", f"{O[k]['share_alone']*100:.0f} %", f"{O[k]['front_foot_trot']:.0f} N", f"{O[k]['extra_mass']:.2f} kg"] for k in keys]
    y = table(fig, 0.555, 0.455, cols, rows, FS, dy=0.0335, hi=[2])
    n2, n4 = T["travel_needed"]["2"], T["travel_needed"]["4"]
    lines = [f"Two packs move the docked share only {n2['per_100mm_docked']*100:.1f} points per 100 mm: 58 % would need the packs",
             f"{(n2['c_docked_58']-L_HIP)*1e3:.0f} mm behind the rear hips. Four packs reach it at the aft stop ({n4['per_100mm_docked']*100:.1f} points per 100 mm).",
             f"Each 10 mm of neck setback is worth {T['per_10mm_neck']*100:.1f} points. Verdict: build S2, keep bays for 4 packs."]
    txt(fig, 0.555, y - 0.012, "\n".join(lines), FS, color="#444a52")
    sk3d.save(fig, os.path.join(HERE, "body_trim.png"))


# ---------------------------------------------------------------------------------------------------------------- sheet 3
def sheet_power():
    P = R["power"]; P4 = R["power4"]; g = P["gaits"]; tr = g["trot 1.2 m/s"]; wk = g["walk 0.5 m/s"]; st = g["stand"]; can = R["can"]
    fig = sk3d.figure(16, 9, "Equo-1 power and wiring: 6S direct bus, 19.8 to 25.2 V (CyberGear allows 16 to 28 V)")
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 160); ax.set_ylim(0, 90); ax.axis("off")

    def box(x, y, w, h, s, fc="#eef1f4", ec="#444a52", fs=FS, tc="k", weight="normal"):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.0,rounding_size=0.8", fc=fc, ec=ec, lw=1.2, zorder=3))
        ax.text(x + w / 2, y + h / 2, s, fontsize=fs, ha="center", va="center", color=tc, fontweight=weight, zorder=4, linespacing=1.15)

    def wire(pts, color="#c0392b", lw=2.6, ls="-"):
        xs, ys = zip(*pts); ax.plot(xs, ys, color=color, lw=lw, ls=ls, zorder=2, solid_capstyle="round")

    PW, SIG = "#c0392b", "#2e6fb3"
    # packs on the sled
    ax.add_patch(Rectangle((1.5, 55.5), 33.5, 26.5, fc="#f4f1fb", ec=C["pack"], lw=1.5, ls="--", zorder=1))
    ax.text(2.5, 80.6, "on the sled (moves 180 mm)", fontsize=FS, color=C["pack"], va="top", fontweight="bold")
    for i, y in enumerate((69.5, 58.5)):
        box(3, y, 15.5, 7, f"Pack {i+1}\n6S 5 Ah, XT90", fc="#e3dcf5", ec=C["pack"])
        box(22, y + 0.5, 10, 6, "30 A\nfuse"); wire([(18.5, y + 3.5), (22, y + 3.5)]); wire([(32, y + 3.5), (37, y + 3.5)])
    wire([(37, 73), (37, 62)]); wire([(37, 67.5), (41, 67.5)])
    box(41, 63.5, 14, 8, "rolling loop\n2 x 12 AWG", fc="#fdf3e3", ec="#c9862b")
    wire([(55, 67.5), (58, 67.5)]); box(58, 63.5, 14.5, 8, "XT90-S key\n(tail plug)", fc="#fbe3e0", ec=RED)
    wire([(72.5, 67.5), (75, 67.5)]); box(75, 63.5, 10.5, 8, "40 A\nmain fuse")
    wire([(85.5, 67.5), (88, 67.5)]); box(88, 63.5, 13, 8, "1 mOhm shunt\nINA228", fc="#e4f3ea", ec=ELEC)
    wire([(101, 67.5), (105, 67.5)])
    ax.add_patch(Rectangle((105, 13.5), 2.2, 68.5, fc=PW, ec="none", zorder=3)); ax.text(106.1, 83.2, "bus bar", fontsize=FS, ha="center", color=PW, fontweight="bold")
    ax.text(70, 74.6, f"main loop: walk {wk['I_avg']*1.25:.0f} A rms / {wk['I_peak']:.0f} A peak;  trot {tr['I_avg']*1.25:.0f} / {tr['I_peak']:.0f} A;  all 12 stalled {P['stall']['I_all']:.0f} A", fontsize=FS, ha="center", color=PW)
    ax.text(1.5, 52.6, f"each pack in a trot: {tr['pack_rms_A']:.0f} A rms, {tr['pack_peak_A']:.0f} A peak (XT90: 45 A)", fontsize=FS, ha="left", color=PW)
    # legs
    legs = [("front left", 76, "CAN1", tr["leg_front_rms_A"], tr["leg_front_peak_A"]), ("front right", 66.5, "CAN1", tr["leg_front_rms_A"], tr["leg_front_peak_A"]),
            ("rear left", 57, "CAN2", tr["leg_rear_rms_A"], tr["leg_rear_peak_A"]), ("rear right", 47.5, "CAN2", tr["leg_rear_rms_A"], tr["leg_rear_peak_A"])]
    for nm, y, bus, rms, pk in legs:
        wire([(107.2, y), (110, y)]); box(110, y - 2.7, 8, 5.4, "20 A"); wire([(118, y), (121.5, y)])
        for j, lab in enumerate(("abd", "hip", "knee")):
            box(121.5 + j * 9.2, y - 2.7, 7.6, 5.4, lab, fc="#3a3d44", ec="#15171a", tc="white")
            if j < 2:
                wire([(129.1 + j * 9.2, y), (130.7 + j * 9.2, y)])
        ax.text(149.6, y + 1.4, nm, fontsize=FS, va="center", fontweight="bold"); ax.text(149.6, y - 1.6, f"{rms:.1f} / {pk:.0f} A", fontsize=FS, va="center", color=PW)
    ax.text(133, 81.5, "14 AWG trunk, then XT30(2+2) chain: power + CAN", fontsize=FS, ha="center")
    ax.text(133, 42.2, "leg current in a trot: rms / peak.  CyberGear x 12", fontsize=FS, ha="center", color=PW)
    # low-voltage side
    wire([(107.2, 33), (111, 33)]); box(111, 29.5, 13, 7, "buck\n12 V 5 A"); wire([(124, 33), (127, 33)], "#d98a1f")
    box(127, 29.5, 14.5, 7, "sled servo\nSTS3215"); wire([(141.5, 33), (143.5, 33)], "#d98a1f"); box(143.5, 29.5, 14.5, 7, "neck latch\n(3 A spare)", fc="white", ec="#9aa7b4")
    wire([(107.2, 20), (111, 20)]); box(111, 16.5, 13, 7, "buck\n5 V 3 A"); wire([(124, 20), (127, 20)], "#d98a1f")
    box(127, 14.5, 14.5, 11, "Teensy 4.1\n3 x CAN Pal", fc="#e4f3ea", ec=ELEC, weight="bold")
    box(143.5, 20.3, 14.5, 5.2, "BNO085 IMU", fc="#e4f3ea", ec=ELEC); box(143.5, 14.5, 14.5, 5.2, "ESP32 radio", fc="#e4f3ea", ec=ELEC)
    wire([(141.5, 22.9), (143.5, 22.9)], SIG, 1.8); wire([(141.5, 17.1), (143.5, 17.1)], SIG, 1.8)
    # CAN lines
    wire([(134.2, 25.5), (134.2, 27.6), (159.0, 27.6), (159.0, 71.2), (157.5, 71.2)], SIG, 1.8)
    c = can["rows"][can["chosen"]]
    # power table
    ax.add_patch(Rectangle((1.5, 1.5), 99, 47.5, fc="#f7f8fa", ec="#9aa7b4", lw=1, zorder=0))
    cols = [("Gait (21.97 kg)", 0.0, "left"), ("copper", 0.185, "right"), ("work", 0.245, "right"), ("idle", 0.295, "right"), ("total", 0.355, "right"), ("bus", 0.405, "right"), ("2 packs", 0.495, "right"), ("4 packs", 0.585, "right")]
    rows = []
    for gn in ("stand", "walk 0.5 m/s", "trot 1.2 m/s"):
        a, b = g[gn], P4["gaits"][gn]
        rows.append([gn, f"{a['copper']:.0f} W", f"{a['mech']:.0f} W", f"{a['idle']:.0f} W", f"{a['P']:.0f} W", f"{a['I_avg']:.1f} A",
                     f"{a['minutes']:.0f} min" + (f", {a['km']:.1f} km" if a["km"] else ""), f"{b['minutes']:.0f} min" + (f", {b['km']:.1f} km" if b["km"] else "")])
    y = table(fig, 0.02, 0.515, cols, rows, FS, dy=0.034)
    jt = P["joints"]["trot"]; co = P["cooling"]
    lines = [f"Get up from a kneel: {P['get_up']['P']:.0f} W, {P['get_up']['I']:.0f} A for 1.5 s.   Usable energy {P['usable_Wh']:.0f} Wh (80 % of 2 packs).",
             f"Front hip pitch in a trot: {jt['front hfe']['rms']:.1f} N m rms (rated 4), {jt['front hfe']['peak']:.1f} N m peak (limit 12): over.",
             f"Its winding makes {jt['front hfe']['copper_rms']:.0f} W: +{co['dT_trot_moving']:.0f} K on a moving leg, +{co['dT_trot_still']:.0f} K in still air (est.).",
             f"Regen: 10 A back into the packs lifts the bus {P['regen']['rise']:.2f} V.  Sag at the trot peak {tr['I_peak']*P['r_source']:.2f} V.",
             "Assumed: first-pass leg torques, Kt 0.87 N m/A, 0.45 ohm line, work = 0.25 / 0.35 x m g v, 85 % drive."]
    txt(fig, 0.02, y - 0.012, "\n".join(lines), FS)
    y2 = y - 0.012 - 5 * 0.0278 - 0.02
    txt(fig, 0.02, y2, "CAN1: front legs, 6 nodes.  CAN2: rear legs, 6 nodes.  CAN3: dock link, spare.\n"
        f"1 Mbit/s, 29-bit frames, 250 Hz: bus load {c['load_typ']*100:.0f} % ({c['load_worst']*100:.0f} % worst).  120 ohm at each knee, Teensy mid-bus.", FS, color=SIG)
    txt(fig, 0.02, y2 - 2 * 0.0278 - 0.008, "E-stop: button or lost radio = damped crouch, then motors off.  Pulling the tail plug = hard cut.", FS, color=RED)
    sk3d.save(fig, os.path.join(HERE, "body_power.png"))


# ---------------------------------------------------------------------------------------------------------------- sheet 4
def sheet_layout():
    S = R["stability"]; md, ma = R["mass_docked_aft"], R["mass_alone_fwd"]; J = R["joints_K"]
    fig = sk3d.figure(16, 9, "Equo-1 recommended body: keel ladder, ballast sled, everything placed")
    sc = scene(fig, [0.0, 0.06, 0.60, 0.86], elev=22, azim=-118)
    sc.ground((-0.75, -0.42), (0.25, 0.42)); draw_legs(sc); draw_hips(sc); draw_K(sc); draw_sockets(sc, 0.45)
    sc.done((-0.74, -0.40, 0.0), (0.22, 0.40, 0.66))
    callout(sc, (-0.110, 0, 0.534), (0.62, 0.93), "neck socket block (neck agent):\n4 sockets, collar")
    callout(sc, (0.0, -Y_FACE, 0.376), (0.90, 0.74), "shoulder girdle\n(PA-CF, 2 clamps)")
    callout(sc, (-L_HIP, -0.05, 0.376), (0.30, 0.86), "croup girdle")
    callout(sc, (-0.30, 0, 0.432), (0.45, 0.79), "carry handle")
    callout(sc, (-0.335, 0, 0.365), (0.13, 0.80), "deck: power board,\nTeensy 4.1, IMU, bucks")
    callout(sc, (-0.530, 0, 0.352), (0.09, 0.66), "tail plug\n(XT90-S key)")
    callout(sc, (-0.470, 0.030, 0.392), (0.07, 0.53), "e-stop")
    callout(sc, (-0.383, -0.0255, 0.300), (0.50, 0.33), "sled: 2 packs")
    callout(sc, (0.02, -Y_TUBE, Z_TUBE), (0.92, 0.52), "keel tubes 25 x 22\n= sled rails")
    callout(sc, (-0.150, -Y_TUBE, 0.300), (0.70, 0.22), "withers saddles")
    callout(sc, (0.0, -Y_TUBE, 0.257), (0.90, 0.36), "TPU skids")
    # side view with dimensions
    ax = fig.add_axes([0.575, 0.455, 0.42, 0.475]); side_view(ax)
    com_mark(ax, md["d"], md["z"], RED, "CoM docked", dx=16, dy=6); com_mark(ax, ma["d"], ma["z"], "#1f7a44", "alone", dx=-16, dy=8, ha="right")
    dim(ax, -440, 0, -62, "hips 440", up=False); dim(ax, -110, 0, 800, "neck 110"); dim(ax, TUBE_X[1] * 1e3, TUBE_X[0] * 1e3, 205, "tubes 490", up=False)
    for z, lab in ((255, "belly 255"), (361, "hips 361"), (534, "plate 534")):
        ax.plot([60, 105], [z, z], color="#444a52", lw=1.0); ax.text(110, z, lab, fontsize=FS, va="center")
    ax.set_xlim(-650, 260); ax.set_ylim(-110, 860)
    # the look, with fairings and the octopus
    sc2 = scene(fig, [0.555, 0.0, 0.215, 0.44], elev=14, azim=-58)
    sc2.ground((-0.70, -0.40), (0.30, 0.40)); draw_legs(sc2); draw_hips(sc2)
    col, col2 = "#6f8fb3", "#557aa3"
    ell_tube(sc2, -0.165, -0.425, 0.092, 0.080, 0.335, col, a0=0, a1=360)
    ell_tube(sc2, 0.045, -0.165, 0.100, 0.088, 0.335, col2, a0=0, a1=360)
    ell_tube(sc2, -0.425, -0.505, 0.096, 0.084, 0.335, col2, a0=0, a1=360)
    for x, ry, rz in ((0.045, 0.100, 0.088), (-0.505, 0.096, 0.084)):
        th = np.linspace(0, 2 * np.pi, 19); sc2.poly([(x, ry * np.cos(t), 0.335 + rz * np.sin(t)) for t in th], col2)
    sc2.ring((-D_NECK, 0), 0.085, 0.118, 0.415, Z_PLATE, C["frame"])
    sc2.tube([(-0.505, 0, 0.36), (-0.56, 0, 0.345), (-0.60, 0, 0.26)], 0.008, C["tpu"], n=6)
    sc2.octopus(base=(-D_NECK, 0, Z_PLATE), yaw=45, bars=None, arms="centaur")
    sc2.done((-0.70, -0.42, 0.0), (0.42, 0.42, 0.92))
    txt(fig, 0.565, 0.445, "With chest, barrel and croup shells", FS, "bold")
    a, b = S["docked, sled aft"], S["alone, sled forward"]
    lines = [f"Horse {ma['m']:.2f} kg, centaur {md['m']:.2f} kg (est.)",
             f"  legs 4 x {LEG_M:.2f} kg (assumed, baseline G)",
             f"  frame, deck, shells (200 g) {R['frame']['K twin keel tubes']['frame_mass']*1e3:.0f} g",
             f"CoM docked: {md['d']*1e3:.0f} back, {md['z']*1e3:.0f} up (mm)",
             f"Tips at: side {a['tip_side']:.0f}, forward {a['tip_fwd']:.0f}, back {a['tip_back']:.0f} deg",
             f"Alone: side {b['tip_side']:.0f}, forward {b['tip_fwd']:.0f}, back {b['tip_back']:.0f} deg",
             f"Walk: sway {a['sway_front_lift']*1e3:.0f} mm before a front foot lifts",
             f"Hip face: 4 x M5, {J['hip_face']['bolt_tension']:.0f} N per bolt worst",
             f"Neck block: 8 x M5, {J['neck_bolts']['side_3g']:.0f} N per bolt at 3 g",
             f"Tube clamps: {J['clamp']['p_total']/1e6:.1f} of {J['clamp']['crush_allow']/1e6:.0f} MPa (est. limit)",
             "Packs slide out through the tail door"]
    txt(fig, 0.775, 0.425, "\n".join(lines), FS)
    sk3d.save(fig, os.path.join(HERE, "body_layout.png"))


if __name__ == "__main__":
    compute()
    report()
    json.dump(R, open(os.path.join(HERE, "body.json"), "w"), indent=1, default=float)
    sheet_frame(); sheet_trim(); sheet_power(); sheet_layout()
