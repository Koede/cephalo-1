"""Trivet rotor: the belly propeller of Cephalo-1 whose three blades fold down into a tripod (single source of truth).

A 22 in, 3-blade rotor under the mantle plate replaces the 90 mm EDF.  Each blade has a flap hinge at r 34 mm and an
upright horn; a short link joins every horn to one runner that slides on a STATIONARY threaded mast (Tr32x6).  The drive
shaft runs down inside the mast.  The runner spins with the rotor:
  * flight   - centrifugal force and thrust hold the blades on their up-stops; the runner floats 1 mm above the thread.
  * fold     - the motor stops, the blades droop until the runner's thread meets the mast thread, and the motor then turns
               BACKWARD ~5.6 turns: the runner screws itself down the mast and the links push the horns out, so the blades
               swing down 38 deg into legs.  At the end the links lie flat (toggle), 1.2 mm over centre, runner seated on
               the hub boss: leg loads go radially into the runner and cancel.  No actuator is added; nothing powered
               sits on the rotor.
  * unfold   - the motor turns forward: the runner climbs, runs off the thread, and spin-up seats the blades again.
Frames: rotor frame = hinge plane z 0 on the spin axis, z up, mm in the CAD functions; body frame z = Z_HINGE.
Blade frame: origin on the hinge axis, x along the span, y toward the leading edge, z up (suction side).
Everything marked (est.) is an estimate; thrust and power are scaled from T-Motor's published P22x6.6 test table.
"""
import numpy as np
import manifold3d as m3
import cephalo4 as C

G = 9.81; DEG = np.pi / 180; RHO = 1.2
# ------------------------------------------------------------------ geometry (mm)
R_H = 34.0            # flap hinge radius
L_BLADE = 245.0       # hinge -> tip (fits a 256 mm print bed)
R_TIP = R_H + L_BLADE  # 279 mm = 22.0 in diameter
Q_HORN = 36.0         # horn length (hinge -> link pin), perpendicular to the span
L_LINK = 26.0         # link pin to pin
BETA_F = 1.0          # deg droop at the up-stop (flight position; CF and thrust both push the blade onto it)
BETA_L = 38.0         # deg leg angle below the rotor plane (toggle)
OVER = 1.2            # runner travel past the toggle onto the hub boss
THREAD_CLR = 1.0      # flight clearance between the runner thread and the mast thread start
LEAD = 6.0            # Tr32x6 single start
D_THREAD = 32.0
Z_HINGE = -142.0      # hinge plane in the body frame (plate underside = 0)
R_RUN = R_H + Q_HORN * np.sin(BETA_L * DEG) - L_LINK       # runner pin radius: link horizontal at the toggle
X_AIR = 95.0          # airfoil starts here (r 129: just outside the plate shadow, r 125); inboard is a leg shank
CHORD = (50.0, 28.0); THICK = (0.15, 0.10); PITCH_IN = 6.6    # 22 x 6.6
TOE = 4.0             # TPU toe pad at the tip
SHANK = (18.0, 12.0)  # shank width x thickness at the hinge
RUN_H = (-6.0, 24.0)  # runner sleeve bottom / top relative to its pin height
RUN_R = (17.0, 23.0)
MAST_R = 14.5; RIDGE_R = 16.0
RPM_MAX = 4700.0; PROOF = 1.15

# ------------------------------------------------------------------ real parts and materials
MOTOR = {"MN605-S KV320": dict(m=0.350, P=1400.0, I=55.0, d=70.0, h=34.0),     # T-Motor; 6S, 20-22 in props (dims est.)
         "MN6007 KV320": dict(m=0.180, P=936.0, I=39.0, d=67.0, h=30.1)}       # T-Motor; 6S, 22 in recommended
MOTOR_SEL = "MN605-S KV320"
KV = 320.0
RHO_M = dict(pacf=1150.0, petg=1250.0, alu=2700.0, steel=7850.0, tpu=1200.0, cf=1550.0)   # kg/m^3
S_PACF = 80.0         # MPa, printed PA-CF along the span (est.)
S_BEAR_PACF = 60.0    # MPa bearing (est.)
MU_THREAD = 0.20      # printed PETG on PETG (est.)
# thrust / power basis: T-Motor P22x6.6 CF (2 blades) on an MN605-S KV320, 40 % throttle: 1502 g, 0.34 N m, 2832 rpm
T_REF, Q_REF, RPM_REF = 1.502 * G, 0.34, 2832.0
K_SOLIDITY = 1.45     # 3 wide printed blades vs the 2-blade basis, inner 45 % of the span not lifting (est.)
FM = 0.55             # figure of merit on the unshadowed annulus r 125-279 (printed blades, horns, body above; est.)
ETA = 0.85            # motor + controller (est.)
P_CONT = 0.70         # share of the 180 s power rating used for continuous hover (est.)
A_EFF = np.pi * ((R_TIP * 1e-3) ** 2 - 0.125 ** 2)
EDF_MASS = 0.450
K_EDF_P = 11.2        # W per N^1.5 (power4.py, JP Hobby datasheet fit)
K_CLAW_P = 1.0 / np.sqrt(2 * RHO * np.pi * C.CLAW_R ** 2) / 0.55 / 0.85   # 6 in claw-prop, same FM/eta assumption (est.)


# ------------------------------------------------------------------ kinematics (mm, deg)
def horn_pin(beta):
    b = beta * DEG
    return np.array([R_H + Q_HORN * np.sin(b), Q_HORN * np.cos(b)])          # (r, z) of the horn pin


def runner_h(beta, branch=1):
    """Runner pin height above the hinge plane for blade droop beta (branch -1 = past the toggle)."""
    x, z = horn_pin(beta)
    return z + branch * np.sqrt(max(L_LINK ** 2 - (x - R_RUN) ** 2, 0.0))


H_F = runner_h(BETA_F); H_T = runner_h(BETA_L); TRAVEL = H_F - H_T + OVER


def beta_of_drop(s):
    """Blade droop (deg) and runner pin height for a runner drop s (mm) below the flight position."""
    h = H_F - np.clip(s, 0.0, TRAVEL)
    if h >= H_T:
        lo, hi = BETA_F, BETA_L
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if runner_h(mid) > h else (lo, mid)
    else:
        lo, hi = BETA_L - 3.0, BETA_L
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if runner_h(mid, -1) < h else (lo, mid)
    return 0.5 * (lo + hi), h


def drop_of_beta(beta):
    return H_F - runner_h(beta)


TURNS = (TRAVEL - THREAD_CLR) / LEAD
BETA_ENG = None        # droop at which the runner thread reaches the mast thread (set below)
_lo, _hi = BETA_F, BETA_L
for _ in range(60):
    _m = 0.5 * (_lo + _hi)
    _lo, _hi = (_m, _hi) if drop_of_beta(_m) < THREAD_CLR else (_lo, _m)
BETA_ENG = 0.5 * (_lo + _hi)
FOOT_R = R_H + (L_BLADE + TOE) * np.cos(BETA_L * DEG)
FOOT_Z = -(L_BLADE + TOE) * np.sin(BETA_L * DEG)               # below the hinge plane
PLATE_H = -Z_HINGE - FOOT_Z                                    # plate underside above the floor on the tripod


# ------------------------------------------------------------------ CAD helpers (mm)
def ycyl(r, y0, y1, x=0.0, z=0.0, n=28):
    return m3.Manifold.cylinder(y1 - y0, r, r, n).rotate([-90, 0, 0]).translate([x, y0, z])


def zcyl(r, z0, z1, n=48):
    return m3.Manifold.cylinder(z1 - z0, r, r, n).translate([0, 0, z0])


def ring(r0, r1, z0, z1, n=48):
    return zcyl(r1, z0, z1, n) - zcyl(r0, z0 - 1, z1 + 1, n)


def bx(x0, x1, y0, y1, z0, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def hull(*parts):
    return m3.Manifold.batch_hull(list(parts))


def station(x):
    """Chord (mm), thickness ratio and pitch (rad) at span station x from the hinge."""
    u = (x - X_AIR) / (L_BLADE - X_AIR)
    c = CHORD[0] + (CHORD[1] - CHORD[0]) * u
    t = THICK[0] + (THICK[1] - THICK[0]) * u
    return c, t, np.arctan(PITCH_IN * 25.4 / (2 * np.pi * (R_H + x)))


def section(x, n=20, pitched=True):
    """NACA 44xx section at station x as (y, z) points; leading edge toward +y, pitch axis at 30 % chord."""
    c, t, th = station(x)
    xi = 0.5 * (1 - np.cos(np.linspace(0, np.pi, n)))
    yt = 5 * t * (0.2969 * np.sqrt(xi) - 0.126 * xi - 0.3516 * xi ** 2 + 0.2843 * xi ** 3 - 0.1036 * xi ** 4)
    m, p = 0.04, 0.4
    yc = np.where(xi < p, m / p ** 2 * (2 * p * xi - xi ** 2), m / (1 - p) ** 2 * (1 - 2 * p + 2 * p * xi - xi ** 2))
    up = np.stack([(0.3 - xi) * c, (yc + yt) * c], 1); lo = np.stack([(0.3 - xi) * c, (yc - yt) * c], 1)[::-1][1:-1]
    P = np.concatenate([up, lo])
    if pitched:
        P = P @ np.array([[np.cos(th), np.sin(th)], [-np.sin(th), np.cos(th)]])
    return P


def section_props(x):
    """Area (mm^2), flap-wise second moment (mm^4) and section modulus (mm^3) of the solid airfoil at station x."""
    P = section(x, n=60, pitched=False)
    y, z = P[:, 0], P[:, 1]; y2, z2 = np.roll(y, -1), np.roll(z, -1)
    cr = y * z2 - y2 * z
    A = cr.sum() / 2; zc = ((z + z2) * cr).sum() / (6 * A)
    I = abs(((z ** 2 + z * z2 + z2 ** 2) * cr).sum() / 12) - abs(A) * zc ** 2
    return abs(A), I, I / np.abs(z - zc).max()


def blade_solids():
    """(blade body incl. root lug, horn and shank; TPU toe) in the blade frame."""
    xs = np.linspace(X_AIR, L_BLADE, 13)
    secs = [np.column_stack([np.full(len(section(x)), x), section(x)]) for x in xs]
    air = [m3.Manifold.hull_points(np.vstack([a, b])) for a, b in zip(secs[:-1], secs[1:])]
    w, t = SHANK
    root = bx(10.5, 20, -w / 2, w / 2, -t / 2, t / 2)                 # starts outboard of the hub clevises (r 41)
    shank = hull(root, m3.Manifold.hull_points(np.vstack([secs[0], secs[0] + [0.5, 0, 0]]))) + bx(0, 11, -7, 7, -t / 2, t / 2)
    lug = ycyl(7.0, -7, 7)
    horn = hull(ycyl(6.5, -4, 4), ycyl(5.0, -4, 4, z=Q_HORN), bx(16, 26, -4, 4, -3, 3))
    body = m3.Manifold.batch_boolean(air + [shank, lug, horn], m3.OpType.Add)
    body = body - ycyl(2.5, -9, 9) - ycyl(1.5, -6, 6, z=Q_HORN)                     # M5 hinge bolt, M3 link pin
    tip = secs[-1]
    toe = m3.Manifold.hull_points(np.vstack([tip, tip * [1, 1.06, 1.25] + [TOE, 0, -0.3]]))
    return body, toe


def link_solid(A, B):
    """Two 2.5 mm side plates between pin A (runner) and pin B (horn), given as (r, z) in the radial plane."""
    out = []
    for y0 in (4.3, -6.8):
        out.append(hull(ycyl(4.0, y0, y0 + 2.5, A[0], A[1], 16), ycyl(4.0, y0, y0 + 2.5, B[0], B[1], 16)))
    return out[0] + out[1]


def runner_solids(h):
    """(sleeve, lugs) with the pins at height h."""
    sleeve = ring(RUN_R[0], RUN_R[1], h + RUN_H[0], h + RUN_H[1])
    lugs = []
    for k in range(3):
        lugs.append((bx(RUN_R[1] - 1.5, R_RUN, -4, 4, h - 4.5, h + 4.5) + ycyl(4.5, -4, 4, R_RUN, h, 16)).rotate([0, 0, 120 * k]))
    return sleeve, lugs[0] + lugs[1] + lugs[2]


Z_BOSS = H_T - OVER + RUN_H[0]          # hub boss top = runner seat past the toggle


def hub_solids():
    """(core: disc + boss + spider plate; cheeks: 3 hinge clevises)."""
    plate = zcyl(R_H + 4, -10.5, -8)
    for k in range(3):                                   # notches so the blade roots can swing down through the plate
        plate = plate - bx(24.5, R_H + 12, -7.6, 7.6, -12, -6).rotate([0, 0, 120 * k])
    core = zcyl(24, -8, 6) + ring(17.5, 22.5, 5, Z_BOSS) + plate - zcyl(4.0, -12, 30)
    ch = []
    for k in range(3):
        one = bx(20, R_H, 7.3, 11.3, -8, 7) + ycyl(7.0, 7.3, 11.3, R_H) + bx(20, R_H, -11.3, -7.3, -8, 7) + ycyl(7.0, -11.3, -7.3, R_H)
        ch.append(one.rotate([0, 0, 120 * k]))
    return core, ch[0] + ch[1] + ch[2]


Z_THR = (H_T - OVER + RUN_H[1] - 8.0 - 1.0, H_F + RUN_H[1] - 8.0 - THREAD_CLR)   # mast thread zone (runner thread = its top 8 mm)
Z_MAST_TOP = H_F + RUN_H[1] + 7.0
Z_CAGE = (Z_MAST_TOP, -Z_HINGE)


def static_solids():
    """Stationary parts: (mast with thread ridges and flange, cage, motor) in the rotor frame."""
    mast = ring(5.0, MAST_R, 9.0, Z_MAST_TOP) + ring(MAST_R - 1, 27.0, Z_MAST_TOP - 4, Z_MAST_TOP)
    for z in np.arange(Z_THR[0], Z_THR[1] - 2.9, LEAD):
        mast = mast + ring(MAST_R - 1, RIDGE_R, z, z + 3.0)
    z0, z1 = Z_CAGE
    cage = ring(8.0, 50.0, z0, z0 + 5) + ring(36.0, 52.0, z1 - 3, z1)
    for k in range(3):
        cage = cage + zcyl(4.0, z0 + 5, z1 - 3, 16).translate([44, 0, 0]).rotate([0, 0, 60 + 120 * k])
    mo = MOTOR[MOTOR_SEL]
    motor = zcyl(mo["d"] / 2, z1 - 4 - mo["h"], z1 - 4, 40) + zcyl(20, z1 - 4, z1 - 3) + zcyl(13, z1 - 10 - mo["h"], z1 - 4 - mo["h"])
    return mast, cage, motor


def shaft_solid():
    return zcyl(4.0, -10.5, Z_CAGE[1] - 10 - MOTOR[MOTOR_SEL]["h"])


def place_blade(man, k, beta, psi=0.0):
    return man.rotate([0, beta, 0]).translate([R_H, 0, 0]).rotate([0, 0, psi + 120 * k])


def assembly(s=0.0, psi=0.0):
    """All solids in the rotor frame (mm) for runner drop s and rotor azimuth psi (deg).  dict name -> Manifold."""
    beta, h = beta_of_drop(s)
    body, toe = blade_solids()
    A = np.array([R_RUN, h]); B = horn_pin(beta)
    sleeve, lugs = runner_solids(h)
    core, cheeks = hub_solids()
    mast, cage, motor = static_solids()
    out = {"mast": mast, "cage": cage, "motor": motor, "shaft": shaft_solid().rotate([0, 0, psi]),
           "hub_core": core.rotate([0, 0, psi]), "hub_cheeks": cheeks.rotate([0, 0, psi]),
           "runner_sleeve": sleeve.rotate([0, 0, psi]), "runner_lugs": lugs.rotate([0, 0, psi])}
    lk = link_solid(A, B)
    for k in range(3):
        out[f"blade{k}"] = place_blade(body, k, beta, psi)
        out[f"toe{k}"] = place_blade(toe, k, beta, psi)
        out[f"link{k}"] = lk.rotate([0, 0, psi + 120 * k])
    return out, beta, h


def mass_props(man, rho):
    import trimesh
    me = man.to_mesh()
    tm = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)
    return tm.volume * 1e-9 * rho, tm.center_mass


def masses():
    """Itemised mass (kg) of the Trivet rotor from the CAD volumes + bought parts (est. where marked)."""
    body, toe = blade_solids()
    mb, cb = mass_props(body, RHO_M["pacf"]); mt, ct = mass_props(toe, RHO_M["tpu"])
    spar = np.pi * (2.5e-3 ** 2 - 1.5e-3 ** 2) * 0.150 * RHO_M["cf"]          # 5x3 carbon tube spar, 150 mm
    sleeve, lugs = runner_solids(0.0); core, cheeks = hub_solids(); mast, cage, motor = static_solids()
    link = link_solid(np.array([R_RUN, 30.0]), np.array([R_RUN + L_LINK, 30.0]))
    rows = [("blade (PA-CF, solid) x3", 3 * mb), ("TPU toe x3", 3 * mt), ("carbon spar 5x3 x 150 mm x3", 3 * spar),
            ("links (aluminium plates) x3", 3 * mass_props(link, RHO_M["alu"])[0]),
            ("runner (PETG)", mass_props(sleeve + lugs, RHO_M["petg"])[0]),
            ("hub core + boss (PA-CF)", mass_props(core - zcyl(R_H + 10, -11, -8.001), RHO_M["pacf"])[0]),
            ("hub spider plate 2.5 mm + clevises (aluminium)", mass_props((core ^ zcyl(R_H + 10, -11, -8.001)) + cheeks, RHO_M["alu"])[0]),
            ("mast (PETG)", mass_props(mast, RHO_M["petg"])[0]), ("cage (PETG)", mass_props(cage, RHO_M["petg"])[0]),
            ("shaft 8 mm steel", mass_props(shaft_solid(), RHO_M["steel"])[0]),
            (f"motor {MOTOR_SEL}", MOTOR[MOTOR_SEL]["m"]),
            ("bolts, pins, bushings, 2 x 688ZZ, clamping hub (est.)", 0.045)]
    x_cg = (mb * cb[0] + mt * ct[0] + spar * 0.075) / (mb + mt + spar)
    return rows, dict(blade=mb + mt + spar, x_cg=x_cg)


# ------------------------------------------------------------------ thrust and power
def thrust_at(rpm):
    return K_SOLIDITY * T_REF * (rpm / RPM_REF) ** 2


def rpm_for(T):
    return RPM_REF * np.sqrt(T / (K_SOLIDITY * T_REF))


def power(T):
    """(mechanical W, electrical W, shaft torque N m) at thrust T."""
    pm = T ** 1.5 / np.sqrt(2 * RHO * A_EFF) / FM
    return pm, pm / ETA, pm / (rpm_for(T) * 2 * np.pi / 60)


def t_max(name=MOTOR_SEL):
    """Thrust at the motor's 180 s power rating, capped by the blade speed limit RPM_MAX."""
    T = (MOTOR[name]["P"] * ETA * FM * np.sqrt(2 * RHO * A_EFF)) ** (2 / 3)
    return min(T, thrust_at(RPM_MAX))


# ------------------------------------------------------------------ loads
def loads():
    rows, mp = masses()
    m_tri = sum(v for _, v in rows)
    m_rob = C.M_ROBOT - EDF_MASS + m_tri
    W = m_rob * G
    bl = BETA_L * DEG
    out = dict(m_trivet=m_tri, m_robot=m_rob, W=W, blade_mass=mp["blade"], x_cg=mp["x_cg"])
    # ---- leg mode
    arm = (FOOT_R - R_H) * 1e-3                                     # horizontal lever foot -> hinge
    A = np.array([R_RUN, H_T - OVER]); B = horn_pin(beta_of_drop(TRAVEL)[0]); d = (B - A) / np.linalg.norm(B - A)
    _v = B - np.array([R_H, 0.0]); lever = abs(_v[0] * d[1] - _v[1] * d[0]) * 1e-3        # link line to hinge
    sink = d[1]                                                     # past the toggle the link slopes down toward the runner
    c0, t0, _ = station(X_AIR); A0, I0, Z0 = section_props(X_AIR)
    Zr = SHANK[0] * SHANK[1] ** 2 / 6
    cases = {}
    for name, f in (("static, 3 legs", 1 / 3), ("landing 2.5 g, 3 legs (est.)", 2.5 / 3), ("all weight on one leg", 1.0)):
        F = W * f; M = F * arm; Fl = M / lever
        cases[name] = dict(foot=F, hinge_moment=M, link=Fl, runner_down=Fl * sink,
                           pin_shear=Fl / (2 * np.pi * 1.5 ** 2), pin_bearing=Fl / (3.0 * 8.0),
                           hinge_reaction=np.hypot(Fl * d[0], F + Fl * d[1]),
                           root_stress=M * 1e3 / Zr, air_stress=F * np.cos(bl) * (L_BLADE + TOE - X_AIR) / Z0)
    out["leg"] = cases; out["link_lever"] = lever * 1e3; out["airfoil_Z"] = Z0; out["over_centre_deg"] = np.degrees(np.arcsin(sink))
    # ---- flight
    Tm = t_max(); rpm = rpm_for(Tm); om = rpm * 2 * np.pi / 60 * PROOF
    r_cg = (R_H + mp["x_cg"]) * 1e-3
    cf = mp["blade"] * om ** 2 * r_cg
    cA, _, _ = section_props(X_AIR)
    out["flight"] = dict(T_max=Tm, rpm=rpm, tip_speed=rpm * 2 * np.pi / 60 * R_TIP * 1e-3, cf_proof=cf,
                         hinge_shear=cf / (2 * np.pi * 2.5 ** 2), lug_bearing=cf / (7.0 * 14.0),
                         shank_tension=cf / (SHANK[0] * SHANK[1] - 5 * 14),
                         seat_cf=mp["blade"] * (om / PROOF) ** 2 * r_cg * mp["x_cg"] * 1e-3 * np.sin(BETA_F * DEG),
                         seat_thrust=Tm / 3 * 0.70 * L_BLADE * 1e-3)
    # ---- thread and engagement
    lam = np.arctan(LEAD / (np.pi * (D_THREAD - LEAD / 2)))
    be = BETA_ENG * DEG; x = mp["x_cg"] * 1e-3
    om_eng = np.sqrt(G * np.cos(be) / ((R_H * 1e-3 + x * np.cos(be)) * np.sin(be)))
    out["thread"] = dict(lead_angle=np.degrees(lam), friction_angle=np.degrees(np.arctan(MU_THREAD)), turns=TURNS, travel=TRAVEL,
                         beta_engage=BETA_ENG, rpm_engage=om_eng * 60 / (2 * np.pi))
    # ---- tripod
    com = C.robot_com([np.radians([-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0])] * 8, np.array([0, 0, PLATE_H * 1e-3]))
    inr = FOOT_R * 1e-3 / 2
    out["tripod"] = dict(foot_r=FOOT_R, plate_h=PLATE_H, inradius=inr * 1e3, com_h=com[2] * 1e3, tip_angle=np.degrees(np.arctan(inr / com[2])),
                         tip_moment=W * inr)
    return out, rows


def robot_numbers():
    """Robot-level thrust and hover power: EDF (rev 4) vs Trivet rotor, ideal supply, 6 in claw-props (mid)."""
    L, _ = loads()
    W0, W1 = C.W_ROBOT, L["W"]; fan = C.FAN_MAX["mid"]; Tm = t_max()
    hov_edf = K_EDF_P * 33.8 ** 1.5 + 8 * K_CLAW_P * ((W0 - 33.8) / 8) ** 1.5
    best = None
    for Tb in np.arange(20.0, Tm * P_CONT ** (2 / 3) + 0.01, 0.5):
        p = power(Tb)[1] + 8 * K_CLAW_P * ((W1 - Tb) / 8) ** 1.5
        if best is None or p < best[1]:
            best = (Tb, p)
    Tb = best[0]; pm, pe, q = power(Tb)
    lean = np.degrees(np.arcsin(q / (0.36 * (W1 - Tb))))
    return dict(W_edf=W0, W_trivet=W1, tw_edf=(C.EDF_MAX + 8 * fan) / W0, tw_trivet=(Tm + 8 * fan) / W1,
                tw6_edf=(C.EDF_MAX + 6 * fan) / W0, tw6_trivet=(Tm + 6 * fan) / W1,
                hover_edf_W=hov_edf, hover_trivet_W=best[1], hover_split=(Tb, (W1 - Tb) / 8), p_edf_max=K_EDF_P * C.EDF_MAX ** 1.5,
                p_trivet_max=power(Tm)[1], torque_hover=q, torque_max=power(Tm)[2], claw_lean_deg=lean,
                t_max_light=t_max("MN6007 KV320"))


def export_stls(folder="trivet_stl"):
    import os, trimesh
    os.makedirs(folder, exist_ok=True)
    body, toe = blade_solids(); sleeve, lugs = runner_solids(0.0); core, cheeks = hub_solids(); mast, cage, _ = static_solids()
    link = link_solid(np.array([0.0, 0.0]), np.array([L_LINK, 0.0]))
    for name, man in (("trivet_blade", body), ("trivet_toe", toe), ("trivet_runner", sleeve + lugs), ("trivet_hub", core + cheeks),
                      ("trivet_mast", mast), ("trivet_cage", cage), ("trivet_link", link)):
        me = man.to_mesh()
        tm = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)
        tm.export(f"{folder}/{name}.stl")
        print(f"  {name:16s} watertight {tm.is_watertight}  volume {tm.volume/1000:6.1f} cm^3  bbox {np.round(tm.extents, 1)}")


if __name__ == "__main__":
    L, rows = loads()
    print(f"Trivet rotor: r_tip {R_TIP:.0f} mm ({2*R_TIP/25.4:.1f} in), runner pin r {R_RUN:.1f}, travel {TRAVEL:.1f} mm, "
          f"{TURNS:.1f} turns, thread engages at {BETA_ENG:.1f} deg droop (< {L['thread']['rpm_engage']:.0f} rpm)")
    print(f"tripod: feet r {FOOT_R:.0f} mm, plate {PLATE_H:.0f} mm above the floor")
    for k, v in rows:
        print(f"   {k:52s} {v*1000:7.1f} g")
    print(f"   {'TOTAL':52s} {L['m_trivet']*1000:7.1f} g   (EDF it replaces: {EDF_MASS*1000:.0f} g) -> robot {L['m_robot']:.2f} kg")
    import json
    print(json.dumps({k: v for k, v in L.items() if isinstance(v, dict)}, indent=1, default=float))
    print(json.dumps(robot_numbers(), indent=1, default=float))
    export_stls()
