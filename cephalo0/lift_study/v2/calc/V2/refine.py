#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUND 2 REFINEMENT of variant V2:
Feather-yoke quad (tapered hybrid arms, root roll = blade feather = leg ab/ad, pogo power, Hirth park).

Run:  python3 -I refine.py      (numpy only; imports ../legs/legs_sweep.py read-only, no bytecode written)
Writes refine_out.txt and refine.json next to this file.  Reads rough.json for the "changed from rough" table.

Tags:
  [calc]           computed here, formula and inputs in the line
  [repo]           project or repo file
  [repo-web]       a spec or price a repo/project file quotes from search-result text (URL as that file gives it)
  [search-summary] web search result text read in THIS session; the page itself was NOT opened
                   (www.feetechrc.com and sites.utexas.edu fail DNS from this session), so nothing is [looked-up]
  [guessed]        no source
Nothing is measured.
"""
import importlib.util, json, math, os, sys
sys.dont_write_bytecode = True
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = []
def P(*a):
    s = " ".join(str(x) for x in a); OUT.append(s); print(s)

# =============================================================== 0. constants and sources
G, RHO, RS, NU = 9.81, 1.2, 0.150, 1.5e-5        # task; nu air [guessed textbook]
ETA, P_FIX, E_WH = 0.83, 30.0, 60.0               # task
K_COAX = 1.28                                     # coax induced factor [criteria]
KAPPA = 1.15                                      # single-rotor induced factor [guessed textbook value]
CL_REF = 0.538                                    # [repo v2 arm_form_sweep, calibrated on rev6 rotor A]
FM_REF = 0.40                                     # study rule for t/c 0.24-0.30 [repo v2 scoring, guessed rule]
FM_CITED = 0.42   # best measured micro-rotor FM, curved/flat plate blades, Re ~3e4 [search-summary: Bohorquez et al. 2003,
                  # https://sites.utexas.edu/sirohi/files/2017/07/004_bohorquez_03_jimss.pdf ; also "6-inch rotor, 8 % cambered
                  # curved plate, FM 42 %" in the same search; optimised plates reach 0.65 (Bohorquez 2007,
                  # https://drum.lib.umd.edu/items/54a6568f-e284-4425-b099-ebc02a2d0ae2/full)]
CL_HOVER_MAX = 0.65   # hover Cl cap: 15 % margin to CL_MAX for gusts and manoeuvres [guessed]
CL_MAX = 0.75     # usable section Cl of a thick cambered plate at Re 1-3e5 [guessed; Pelletier and Mueller 2000 measured
                  # 1.93 % plates at Re 6e4-2e5 (search-summary, no Cl number read)]
PETG, SKIN, RIB = 1.27e3, 1.2e-3, 1.45            # [repo rev6], [criteria rule], [criteria rule]
HW_KN, WIRE, TOGGLE, L0 = 4.0e-3, 1.5e-3, 8.0e-3, 0.015   # [criteria rule/guessed], [repo v2 locks O7 guessed], [repo v2 arm_form]
CORE_REPO = 3.50 * 1.05                           # kg body without arms incl. 2 RO80 [repo, criteria C1 rule]

SRC = {
 "STS3215": "[search-summary: 30 kg cm stall and 10 kg cm rated at 12 V, 55 g, 45.2 x 24.7 x 35 mm, 2.7 A stall; "
            "https://robotshop.com/products/feetech-12v-30kgcm-magnetic-encoding-servo-sts3215 , "
            "https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html ; USD 22.00 repo-web buy-sheet]",
 "STS3032": "[search-summary: 4.5 kg cm stall, 1.5 kg cm rated at 6 V, 1.2 A stall, 20 g, 23.2 x 12.1 x 28.5 mm; "
            "https://aifitlab.com/products/feetech-sts3032-servo-motor ; USD 41.66 repo-web RobotShop]",
 "RO80": "[search-summary: RO80 KV105 continuous 1.3 N m, peak 4 N m, 50 A peak, Kt 0.087, 352 g Hall version; "
         "https://www.cubemars.com/goods-1158-RO80+KV105-Standard-with-hall.html]",
 "MN6007II_320": "[search-summary: T-Motor MN6007II KV320, 6S rated, peak current 44.2 A and 1040 W for 180 s, 161 g; "
                 "https://store.tmotor.com/goods.php?id=1113 (listings disagree, see report)]",
 "MN6007II_160": "[search-summary: T-Motor MN6007II KV160, 12S, 23.7 A and 1120 W for 180 s, 159 g; "
                 "https://vegadrones.in/?p=2429]",
}
MOT = {
 "STS3215": dict(m=0.055, stall=2.94, rated=0.98, I_stall=2.7, V=12.0, dims=(45.2, 24.7, 35.0), usd=22.00),
 "STS3032": dict(m=0.020, stall=0.441, rated=0.147, I_stall=1.2, V=6.0, dims=(23.2, 12.1, 28.5), usd=41.66),
}
for v in MOT.values():
    v["cont"] = v["stall"] / 3.0          # [repo v2 convention]; equals the vendor rated torque (10 of 30 kg cm, 1.5 of 4.5)
S_PER_60 = 0.222                          # s per 60 deg no load, STS3215 12 V [repo v2 legs_sweep, search summary]
SPEED_DERATE = 0.7                        # loaded speed / no-load speed [guessed]

# =============================================================== 1. geometry and arms
POLAR = {"A": 54.0, "B": 66.0}            # hinge polars from the bottom pole [repo legs_up]; G1 of the rough
MAST_KEEP = 25.0                          # deg from the top pole kept for the mast and eye [repo v2 arm_form, guessed]
SEG1 = (0.066, 0.078, 0.028, "STS3215")   # pitch, chord (width), edge thickness, motor. Refined: 58 -> 66 mm so a 2:1 knee gear fits
SEGT = (0.040, 0.065, 0.0155, "STS3032")
SEGE = (0.040, 0.065, 0.0155, None)
SEGE25 = (0.025, 0.065, 0.0155, None)
ARMSETS = {
 "B4 (rough: B drops one segment)": {"A": [SEG1, SEGT, SEGT, SEGT, SEGE], "B": [SEG1, SEGT, SEGT, SEGE]},
 "B5 (B keeps 5 segments, 25 mm tip)": {"A": [SEG1, SEGT, SEGT, SEGT, SEGE], "B": [SEG1, SEGT, SEGT, SEGT, SEGE25]},
}

def seg_mass(s, c, t, mot, knuckle_out, extra=0.0):
    frame = (2 * c * s + 2 * s * t + c * t) * SKIN * PETG * RIB
    return frame + HW_KN + WIRE + (MOT[mot]["m"] if mot else 0.0) + (TOGGLE if knuckle_out else 0.0) + extra

KNEE_GEAR_M = 0.012       # printed knee spur pair (15T/30T module 1) + shaft + 2 MR bearings in seg 1 [guessed]
HIP_GEAR = 2.5            # hip pitch printed reduction (rough 2:1) [design]
BUCK6_M = 0.003           # 6 V 3 A buck board for the STS3032 rail, in seg 2 [guessed]

def arm_masses(segs, knee_gear):
    ms = []
    for i, sg in enumerate(segs):
        extra = (KNEE_GEAR_M if (i == 0 and knee_gear > 1.0) else 0.0) + (BUCK6_M if i == 1 else 0.0)
        ms.append(seg_mass(*sg, knuckle_out=i < len(segs) - 1, extra=extra))
    return ms

ROOT = {  # kg per arm, rides on the rotor at about the hinge radius [repo rough.py ROOT, guessed items]
 "hip pitch STS3215": 0.055, "hip roll / feather STS3215": 0.055,
 "root fitting + lock bolt hw": 0.035, "roll yoke: 51100 + 2 radial bearings + housing": 0.045,
 "printed 2.5:1 (pitch) + 3:1 (feather) gear pairs": 0.030, "root over-centre toggle": 0.008,
 "centrifugal min-pitch pawl (flyweight + spring)": 0.006,
}
M_ROOT = sum(ROOT.values())

# drive options per rotor (kg).  D0 = rough (RO80 is inside CORE_REPO).
DRIVE = {
 "D0 RO80 KV105 hub, direct, 8S": dict(m=0.352, KV=105, I=None, Qlim=3.6, ratio=1.0, cells=8, eta=1.0,
     note="Q limit 3.6 N m = ESC limit [repo rev6]; continuous 1.3 N m " + SRC["RO80"]),
 "D1 MN6007II KV320 + HTD3M belt, 8S": dict(m=0.161 + 0.012 + 0.030 + 0.006 + 0.025 + 0.006, KV=320, I=44.2, ratio=None,
     cells=8, eta=0.96, note=SRC["MN6007II_320"] + "; belt eta 0.96, pulleys/mount/encoder 79 g [guessed]; 8S is above its 6S rating"),
 "D2 MN6007II KV160 + HTD3M belt, 12S": dict(m=0.159 + 0.079, KV=160, I=23.7, ratio=None, cells=12, eta=0.96,
     note=SRC["MN6007II_160"] + "; same belt parts [guessed]"),
}
V_CELL_LOAD = 3.5         # V per cell under hover load near the end of the flight [guessed]
MOD = 0.95                # usable modulation [guessed]
RPM_USE = 0.75            # hover rpm / loaded no-load rpm, leaves +14 % rpm for +30 % thrust [calc 1.3**0.5 = 1.14 -> 0.855]

SHELL = {  # kg, shell-side and body additions beyond the repo core (rough list, pawl backup dropped)
 "rotor packs 2 x 2S 300 mAh LiPo": 0.040, "rotor 12 V boost + ORing, 2 rotors": 0.024,
 "rotor ESP32 + half-duplex bus adapter, 2 rotors": 0.016, "rotor balance masses opposite the packs": 0.020,
 "pogo blocks on the Hirth collars, 2 interfaces": 0.040, "body 12 V 20 A buck feeding the pogo rail": 0.030,
 "Hirth: 2 sliding collars + 2 hub tooth rings [repo v2 locks O2 19.2 g each]": 4 * 0.0192,
 "Hirth engage: 1 STS3215 + over-centre cam + push rod in the mast + springs": 0.055 + 0.020,
 "fixed pole foot ring on the mast end (TPU pad) [new]": 0.025,
 "Cardan gimbal: 2 STS3215 + ring + 4 bearings": 0.110 + 0.070,
}
M_SHELL = sum(SHELL.values())

# =============================================================== 2. rotor model (BEM-lite, calibrated to the study method)
def rotor_geom(segs, polar):
    r0 = RS * math.sin(math.radians(polar)) + L0
    st, r = [], r0
    for s, c, t, mot in segs:
        st.append((r, r + s, c, t)); r += s
    R = r
    S3 = sum(c * (b ** 3 - a ** 3) / 3 for a, b, c, t in st)
    S4 = sum(c * (b ** 4 - a ** 4) / 4 for a, b, c, t in st)
    cbar = sum(c * (b - a) for a, b, c, t in st) / (R - r0)
    # thrust-weighted t/c using the CENTRE thickness (edge + sagitta of the spherical outer face over half the servo width)
    tc = sum(((b ** 3 - a ** 3)) * (t + sag(c, 0.0) - sag(c, c / 2)) / c for a, b, c, t in st) / sum(b ** 3 - a ** 3 for a, b, c, t in st)
    return dict(r0=r0, R=R, S3=S3, S4=S4, cbar=cbar, st=st, A=math.pi * R ** 2, tc=tc,
                sigma=2 * cbar * (R - r0) / (math.pi * R ** 2))

def sag(chord, x):
    """height of the spherical outer face above its chord-edge line at chordwise offset x from centre [calc]"""
    return math.sqrt(RS ** 2 - x ** 2) - math.sqrt(RS ** 2 - (chord / 2) ** 2)

NB = 2
def cd_of(cl, cd_ref):
    return cd_ref * (0.65 + 0.35 * (cl / CL_REF) ** 2)      # profile split 65 % constant, 35 % ~Cl^2 [guessed]

def rotor_perf(g, T, cl, cd_ref):
    om = math.sqrt(T / (NB * 0.5 * RHO * cl * g["S3"]))
    Pi = math.sqrt(2) * K_COAX * KAPPA * T ** 1.5 / math.sqrt(2 * RHO * g["A"])
    P0 = NB * 0.5 * RHO * cd_of(cl, cd_ref) * om ** 3 * g["S4"]
    return dict(om=om, rpm=om * 60 / 2 / math.pi, Pi=Pi, P0=P0, P=Pi + P0, Q=(Pi + P0) / om, T=T, cl=cl)

def calibrate(gA, gB, M):
    """Cd_ref so that equal split, Cl_REF on both rotors reproduces the study method at FM_REF [calc]."""
    T = M * G
    A_mean = (gA["A"] + gB["A"]) / 2
    target = T ** 1.5 / math.sqrt(2 * RHO * A_mean) * K_COAX / FM_REF
    lo, hi = 1e-4, 1.0
    for _ in range(80):
        mid = (lo + hi) / 2
        p = rotor_perf(gA, T / 2, CL_REF, mid)["P"] + rotor_perf(gB, T / 2, CL_REF, mid)["P"]
        lo, hi = (mid, hi) if p < target else (lo, mid)
    return (lo + hi) / 2

def trim(gA, gB, M, cd_ref, objective="power", q_cap=None):
    """coax trim: T_A + T_B = Mg and Q_A = Q_B (yaw balance), per-rotor collective (Cl) free, Cl <= CL_MAX [calc]."""
    T = M * G; best = None
    grid = np.arange(0.30, CL_HOVER_MAX + 1e-9, 0.01)
    for clA in grid:
        for clB in grid:
            lo, hi = 0.25, 0.75
            def dq(s):
                return rotor_perf(gA, s * T, clA, cd_ref)["Q"] - rotor_perf(gB, (1 - s) * T, clB, cd_ref)["Q"]
            if dq(lo) * dq(hi) > 0:
                continue
            for _ in range(50):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if dq(lo) * dq(mid) > 0 else (lo, mid)
            s = (lo + hi) / 2
            a = rotor_perf(gA, s * T, clA, cd_ref); b = rotor_perf(gB, (1 - s) * T, clB, cd_ref)
            Ptot = a["P"] + b["P"]
            if q_cap is not None and a["Q"] > q_cap:
                continue
            key = Ptot if objective == "power" else a["Q"]
            if best is None or key < best[0]:
                best = (key, s, a, b, Ptot)
    if best is None:
        return None
    _, s, a, b, Ptot = best
    return dict(sA=s, A=a, B=b, P=Ptot, Q=a["Q"])

def drive_limits(dk, rpm_hover):
    d = DRIVE[dk]
    v_load = d["cells"] * V_CELL_LOAD * MOD
    if d["I"] is None:
        nl = d["KV"] * v_load
        return dict(ratio=1.0, Qlim=d["Qlim"], rpm_nl_rotor=nl, use=rpm_hover / nl, I_hover=None)
    kt = 9.549 / d["KV"] * 0.96           # 0.96 = RO80 listed Kt 0.087 / ideal 9.549/105 [calc from search-summary]
    nl_motor = d["KV"] * v_load
    ratio = math.floor(RPM_USE * nl_motor / rpm_hover * 10) / 10
    return dict(ratio=ratio, Qlim=d["I"] * kt * ratio * d["eta"], rpm_nl_rotor=nl_motor / ratio, use=rpm_hover * ratio / nl_motor,
                kt=kt, v_load=v_load)

# =============================================================== 3. leg model (legs_sweep, read-only)
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
LS = importlib.util.module_from_spec(spec); spec.loader.exec_module(LS)
LS.HIPS = {"A": LS.hip(POLAR["A"]), "B": LS.hip(POLAR["B"])}

def leg_detail(samples, az_deg, g, W, a, b, clear):
    """roll-yoke leg (kind 'roll' of legs_sweep) with lever arms, joint angles and the back-stop sense check [calc]."""
    hr, hz = LS.HIPS[g]
    zf = -(RS + clear)
    u = np.array([math.cos(math.radians(az_deg)), math.sin(math.radians(az_deg))]); v = np.array([-u[1], u[0]])
    dz_pin = zf + LS.BARREL - hz
    o = dict(hip=(0, None), knee=(0, None), lat=(0, None), q1=[999, -999], q2=[999, -999], roll=[999, -999],
             tib=[999, -999], reach=True, cos_tib_min=9.0)
    for (x, y, f) in samples:
        p = np.array([x, y]) - hr * u
        rad, tan = float(p @ u), float(p @ v)
        F = f * W
        lat_ang = math.degrees(math.atan2(tan, -dz_pin)); dzz = -math.hypot(tan, dz_pin)
        s = LS.ik2(rad, dzz, a, b)
        if s is None:
            o["reach"] = False; continue
        q1, q2, kx = s
        hip_t = F * rad * math.cos(math.radians(lat_ang))
        knee_t = F * (rad - kx)
        lat_t = F * abs(tan) + LS.LAT_MU * F * abs(dz_pin)
        tib = math.degrees(q1 + q2)
        for key, val, lev in (("hip", abs(hip_t), rad), ("knee", abs(knee_t), rad - kx), ("lat", lat_t, abs(tan))):
            if val > o[key][0]:
                o[key] = (val, dict(F=F, lever=lev, q1=math.degrees(q1), q2=math.degrees(q2), roll=lat_ang))
        o["q1"] = [min(o["q1"][0], math.degrees(q1)), max(o["q1"][1], math.degrees(q1))]
        o["q2"] = [min(o["q2"][0], math.degrees(q2)), max(o["q2"][1], math.degrees(q2))]
        o["roll"] = [min(o["roll"][0], lat_ang), max(o["roll"][1], lat_ang)]
        o["tib"] = [min(o["tib"][0], tib), max(o["tib"][1], tib)]
        o["cos_tib_min"] = min(o["cos_tib_min"], math.cos(q1 + q2))
    return o

def legs_eval(W, rf, clear, S, beta, bA, bB, a=0.066, knee_gear=1.0, sway=0.045):
    LS.Z_FLOOR = -(RS + clear)
    cr = LS.crawl_quad(rf, S, beta=beta, sway=True, sway_max=sway)
    legs = {}
    for leg, az in cr["az"].items():
        g = cr["grp"][leg]
        legs[leg] = leg_detail(cr["samples"][leg], az, g, W, a, bA if g == "A" else bB, clear)
    worst = {k: max((l[k] for l in legs.values()), key=lambda x: x[0]) for k in ("hip", "knee", "lat")}
    srv = {"hip pitch (2.5:1)": worst["hip"][0] / HIP_GEAR / 0.95, "hip roll (3:1)": worst["lat"][0] / 3 / 0.95,
           f"knee ({knee_gear}:1)": worst["knee"][0] / knee_gear / (0.95 if knee_gear > 1 else 1.0)}
    ratio = {k: x / MOT["STS3215"]["cont"] for k, x in srv.items()}
    return dict(cr=cr, legs=legs, worst=worst, srv=srv, ratio=ratio, margin=cr["margin"] - 0.0015,
                reach=all(l["reach"] for l in legs.values()), cos_tib=min(l["cos_tib_min"] for l in legs.values()))

# =============================================================== 4. build one configuration
def build(armset_key, drive_key, knee_gear, verbose=False):
    arms = ARMSETS[armset_key]
    ms = {g: arm_masses(arms[g], knee_gear) for g in arms}
    m_arm = {g: sum(ms[g]) + M_ROOT for g in arms}
    core = CORE_REPO - 2 * DRIVE["D0 RO80 KV105 hub, direct, 8S"]["m"] + 2 * DRIVE[drive_key]["m"]
    M = core + 2 * m_arm["A"] + 2 * m_arm["B"] + M_SHELL
    gA, gB = rotor_geom(arms["A"], POLAR["A"]), rotor_geom(arms["B"], POLAR["B"])
    return dict(arms=arms, ms=ms, m_arm=m_arm, core=core, M=M, gA=gA, gB=gB)

# calibration on the rough reference (rough geometry B4 and the rough mass 6.134 kg) -> Cd_ref
ROUGH = json.load(open(os.path.join(HERE, "rough.json")))
ref = build("B4 (rough: B drops one segment)", "D0 RO80 KV105 hub, direct, 8S", 1.0)
CD_REF = calibrate(ref["gA"], ref["gB"], ROUGH["M"])
P("== CALIBRATION")
P(f"Cd_ref {CD_REF:.4f}: equal split, Cl {CL_REF} on both rotors, M {ROUGH['M']:.3f} kg reproduces the study method at FM {FM_REF} [calc]")
chk = rotor_perf(ref["gA"], ROUGH["M"] * G / 2, CL_REF, CD_REF)
P(f"check rotor A rpm {chk['rpm']:.0f} (rough 2107), profile share {chk['P0']/chk['P']*100:.0f} % of rotor power [calc]")

def hover_numbers(cfg, tr, hold_W):
    T = cfg["M"] * G
    A_mean = (cfg["gA"]["A"] + cfg["gB"]["A"]) / 2
    Pideal = T ** 1.5 / math.sqrt(2 * RHO * A_mean)
    FM_eff = K_COAX * Pideal / tr["P"]
    bus = tr["P"] / ETA + P_FIX + hold_W
    bus_main = tr["P"] / ETA + P_FIX
    return dict(FM_eff=FM_eff, bus=bus, t=E_WH * 60 / bus, t_main=E_WH * 60 / bus_main, Pideal=Pideal)

def rotor_hold_W(n_idle_15, n_idle_32, n_feather, tau_feather_servo):
    """rotor-side servo power in flight [calc]: idle STS3215 0.08 A x 12 V [repo v2 guessed], idle STS3032 0.05 A x 6 V [guessed],
    feather servo current = 0.1 A + 2.6 A x tau/stall [guessed linear on the 2.7 A stall]"""
    i_f = 0.1 + 2.6 * tau_feather_servo / MOT["STS3215"]["stall"]
    return n_idle_15 * 0.08 * 12 + n_idle_32 * 0.05 * 6 + n_feather * i_f * 12

# =============================================================== 5. option sweep: arm set x drive x knee gear
P("\n== OPTION SWEEP (trimmed coax: T_A + T_B = Mg, Q_A = Q_B, per-rotor collective free, min power)")
rows = []
for ak in ARMSETS:
    for dk in DRIVE:
        for kg in (1.0, 2.0):
            cfg = build(ak, dk, kg)
            tr = trim(cfg["gA"], cfg["gB"], cfg["M"], CD_REF, "power")
            lim = drive_limits(dk, max(tr["A"]["rpm"], tr["B"]["rpm"]))
            limA = drive_limits(dk, tr["A"]["rpm"]); limB = drive_limits(dk, tr["B"]["rpm"])
            qlim = min(limA["Qlim"], limB["Qlim"])
            nA15, nB15 = 4, 4                                   # hip pitch + knee per rotor (2 arms)
            nA32, nB32 = 2 * (len(cfg["arms"]["A"]) - 2), 2 * (len(cfg["arms"]["B"]) - 2)
            hold = rotor_hold_W(nA15 + nB15, nA32 + nB32, 4, 0.60)
            h = hover_numbers(cfg, tr, hold)
            rows.append(dict(arms=ak, drive=dk, knee=kg, M=cfg["M"], t=h["t"], t_main=h["t_main"], FM=h["FM_eff"], Q=tr["Q"],
                             qlim=qlim, qr=tr["Q"] / qlim, rpmA=tr["A"]["rpm"], rpmB=tr["B"]["rpm"], ratioA=limA["ratio"],
                             ratioB=limB["ratio"], clA=tr["A"]["cl"], clB=tr["B"]["cl"], sA=tr["sA"], hold=hold))
            r = rows[-1]
            P(f"{ak[:2]} | {dk[:2]} | knee {kg}:1 | M {r['M']:.3f} kg | Cl A {r['clA']:.2f} B {r['clB']:.2f} | T share A {r['sA']:.3f} | "
              f"rpm A {r['rpmA']:.0f} B {r['rpmB']:.0f} | Q {r['Q']:.2f} / lim {r['qlim']:.2f} = {r['qr']:.3f} (belt A {r['ratioA']} B {r['ratioB']}) | "
              f"FM_eff {r['FM']:.3f} | hover {r['t']:.2f} min (main pack only {r['t_main']:.2f}) [calc]")

# --------------------------------------------------------------- C1 score of each row (criteria rule)
def c1_score(t, qr):
    s = 10 * min(1, max(0, (t - 1.5) / 2.0))
    return 0.0 if qr > 1.0 else (min(s, 3.0) if qr > 0.9 else s)
for r in rows:
    r["C1"] = c1_score(r["t"], r["qr"])

# =============================================================== 6. pick the refined configuration
# legs decide the knee gear; arm set and drive by C1 then mass.  Evaluate legs on each candidate mass.
RF, S_STRIDE, BETA, CLEAR = 0.185, 0.060, 0.85, 0.040
def legs_for(armset_key, M, kg, rf=RF, clear=CLEAR, S=S_STRIDE, beta=BETA):
    bB = 0.112 if armset_key.startswith("B4") else 0.120 - 0.0
    return legs_eval(M * G, rf, clear, S, beta, 0.120, bB, knee_gear=kg)

P("\n== LEG CHECK PER CANDIDATE (crawl duty 0.85, sway 45 mm, rf 185, belly 40, stride 60)")
for r in rows:
    L = legs_for(r["arms"], r["M"], r["knee"])
    r["leg_worst_ratio"] = max(L["ratio"].values()); r["leg_margin"] = L["margin"]; r["leg_reach"] = L["reach"]
    P(f"{r['arms'][:2]} {r['drive'][:2]} knee {r['knee']}:1: servo/rated {{{', '.join(f'{k} {v:.2f}' for k, v in L['ratio'].items())}}}, "
      f"margin {L['margin']*1e3:.1f} mm, reach {L['reach']}, min cos(tibia) {L['cos_tib']:.2f} [calc]")

def pick(rows):
    ok = [r for r in rows if r["leg_reach"] and r["leg_worst_ratio"] <= 0.85]
    return max(ok, key=lambda r: (round(r["C1"], 2), -r["M"]))
best = pick(rows)
P(f"\nPICK: {best['arms']} | {best['drive']} | knee {best['knee']}:1 -> C1 {best['C1']:.2f}, M {best['M']:.3f} kg, hover {best['t']:.2f} min, "
  f"Q ratio {best['qr']:.3f} [calc: highest C1 among rows with all stance servos <= 0.85 x rated, then lowest mass]")

AK, DK, KG = best["arms"], best["drive"], best["knee"]
cfg = build(AK, DK, KG)
M, T = cfg["M"], cfg["M"] * G
tr = trim(cfg["gA"], cfg["gB"], M, CD_REF, "power")
trQ = trim(cfg["gA"], cfg["gB"], M, CD_REF, "torque")
limA = drive_limits(DK, tr["A"]["rpm"]); limB = drive_limits(DK, tr["B"]["rpm"])
QLIM = min(limA["Qlim"], limB["Qlim"])

# =============================================================== 7. mass budget
P("\n== MASS BUDGET (refined)")
P(f"core: repo 3.50 x 1.05 = {CORE_REPO:.3f} kg [repo] - 2 x RO80 0.352 [search-summary] + 2 x drive {DRIVE[DK]['m']:.3f} = {cfg['core']:.3f} kg [calc]")
for g in ("A", "B"):
    P(f"arm {g}: segments {[round(x*1e3,1) for x in cfg['ms'][g]]} g + root group {M_ROOT*1e3:.0f} g = {cfg['m_arm'][g]*1e3:.0f} g "
      f"[calc: skin 1.2 mm x 1.45 PETG + 4 g hw + 1.5 g wire + motor + 8 g toggle per knuckle; knee gear {KNEE_GEAR_M*1e3:.0f} g if 1.5:1; 6 V buck 3 g]")
P("root group per arm:", {k: round(v * 1e3) for k, v in ROOT.items()}, "[repo rough list, guessed items; + 6 g CF pawl]")
P("shell/body additions:", {k: round(v * 1e3, 1) for k, v in SHELL.items()}, f"sum {M_SHELL*1e3:.0f} g [guessed items unless tagged]")
P(f"M = {M:.3f} kg, W = {T:.1f} N [calc]  (rough {ROUGH['M']:.3f} kg)")

# =============================================================== 8. blade sizing and hover
P("\n== BLADE AND ROTOR (refined, trimmed)")
for g, gg, rr in (("A", cfg["gA"], tr["A"]), ("B", cfg["gB"], tr["B"])):
    vt = rr["om"] * gg["R"]
    re75 = 0.75 * vt * gg["cbar"] / NU
    P(f"rotor {g}: r_root {gg['r0']*1e3:.1f} mm, R {gg['R']*1e3:.1f} mm, blade {1e3*(gg['R']-gg['r0']):.0f} mm, chord 78 -> 65 mm "
      f"(mean {gg['cbar']*1e3:.1f}), solidity {gg['sigma']:.3f}, t/c (centre) {gg['tc']:.3f}; thrust {rr['T']:.1f} N; Cl {rr['cl']:.2f} "
      f"(CT/sigma {rr['cl']/6:.3f}); {rr['rpm']:.0f} rpm, tip {vt:.1f} m/s (M {vt/343:.2f}), Re(0.75R) {re75/1e3:.0f}k; "
      f"P {rr['P']:.0f} W (profile {rr['P0']/rr['P']*100:.0f} %); Q {rr['Q']:.2f} N m [calc]")
hold_W = best["hold"]
hv = hover_numbers(cfg, tr, hold_W)
P(f"total shaft {tr['P']:.0f} W, FM_eff {hv['FM_eff']:.3f} (study anchor {FM_REF}, cited low-Re plate value {FM_CITED}); "
  f"rotor hold {hold_W:.1f} W; bus {hv['bus']:.0f} W; hover {hv['t']:.2f} min on 60 Wh (main pack only: {hv['t_main']:.2f}) [calc]")
P(f"min-torque trim instead: Cl A {trQ['A']['cl']:.2f} B {trQ['B']['cl']:.2f}, Q {trQ['Q']:.2f} N m, shaft {trQ['P']:.0f} W [calc]")
# fixed equal pitch (what a canted hinge would give): yaw imbalance
eqA = rotor_perf(cfg["gA"], T / 2, CL_REF, CD_REF); eqB = rotor_perf(cfg["gB"], T / 2, CL_REF, CD_REF)
P(f"untrimmed equal Cl {CL_REF}, equal split: Q A {eqA['Q']:.2f} vs B {eqB['Q']:.2f} N m -> yaw imbalance {eqA['Q']-eqB['Q']:.2f} N m [calc]")
rA = rotor_perf(ref["gA"], ROUGH["M"] * G / 2, CL_REF, CD_REF); rB = rotor_perf(ref["gB"], ROUGH["M"] * G / 2, CL_REF, CD_REF)
P(f"rough geometry (B4) untrimmed: Q A {rA['Q']:.2f} vs B {rB['Q']:.2f} N m -> {rA['Q']-rB['Q']:.2f} N m unbalanced yaw; the rough scored A alone."
  f" B5 equalises the two rotors, so trim is small [calc]")
# FM sensitivity (cited value and a pessimistic box-section value)
for fmx in (FM_CITED, 0.33, 0.45):
    cd2 = CD_REF * ((1 / fmx - KAPPA) / (1 / FM_REF - KAPPA))
    t2 = trim(cfg["gA"], cfg["gB"], M, cd2, "power")
    h2 = hover_numbers(cfg, t2, hold_W)
    P(f"  FM anchor {fmx}: hover {h2['t']:.2f} min, Q {t2['Q']:.2f} N m ({t2['Q']/QLIM:.2f} of limit), rpm A {t2['A']['rpm']:.0f} B {t2['B']['rpm']:.0f} [calc, Cd scaled]")
# drive table
P("\n== DRIVE (what replaces the RO80 direct hub; no slip ring)")
for dk in DRIVE:
    la = drive_limits(dk, tr["A"]["rpm"]); lb = drive_limits(dk, tr["B"]["rpm"])
    q = min(la["Qlim"], lb["Qlim"])
    extra = ""
    if DRIVE[dk]["I"] is not None:
        Im = tr["Q"] / (la["kt"] * la["ratio"] * DRIVE[dk]["eta"])
        extra = (f"; motor current at hover {Im:.1f} A of {DRIVE[dk]['I']} A (180 s), motor power {tr['A']['P']:.0f} W of "
                 f"{1040 if '320' in dk else 1120} W (180 s, with prop airflow; enclosed here)")
    P(f"{dk}: ratio A {la['ratio']} B {lb['ratio']}, rotor Q limit {q:.2f} N m, hover Q/limit {tr['Q']/q:.3f}, hover rpm / loaded no-load "
      f"A {la['use']:.2f} B {lb['use']:.2f}{extra}. {DRIVE[dk]['note']} [calc]")
Q13 = tr["Q"] * 1.3     # +30 % thrust at the same Cl: P x 1.3^1.5, Omega x 1.3^0.5 -> Q x 1.3 [calc]
P(f"+30 % thrust (climb/gust): Q {Q13:.2f} N m vs limit {QLIM:.2f} -> {Q13/QLIM:.2f} [calc]")
belt_F = tr["Q"] / (DRIVE[DK]["eta"] * limA["ratio"]) / 0.0095 if DRIVE[DK]["I"] else 0
P(f"belt: HTD 3M, 15 mm, motor pulley 20T (pitch r 9.5 mm), rotor pulley {20*limA['ratio']:.0f}T printed on the hub; "
  f"tight-side pull {belt_F:.0f} N at hover, belt speed {tr['A']['rpm']*limA['ratio']*2*math.pi/60*0.0095:.1f} m/s [calc, belt rating not looked up]")

# =============================================================== 9. structure in flight
P("\n== CENTRIFUGAL AND BLADE LOADS (hover; x1.30 at +30 % thrust)")
struct = {}
for g, rr in (("A", tr["A"]), ("B", tr["B"])):
    gg = cfg["gA"] if g == "A" else cfg["gB"]; om = rr["om"]
    F, F1, gout, mot_g = 0.0, 0.0, 0.0, []
    for i, ((a, b, c, t), m, sg) in enumerate(zip(gg["st"], cfg["ms"][g], cfg["arms"][g])):
        rm = (a + b) / 2; f = m * om ** 2 * rm
        F += f; F1 += f if i >= 1 else 0.0
        if sg[3]:
            mot_g.append((sg[3], round(om ** 2 * rm / G)))
    rr_h = RS * math.sin(math.radians(POLAR[g]))
    F_feather = F + (MOT["STS3215"]["m"] + 0.030 + 0.035) * om ** 2 * rr_h
    # propeller moment about the feather axis (per blade) and the aero pitching moment
    I_ch = sum(m * (c ** 2 - t ** 2) / 12 for (a, b, c, t), m in zip(gg["st"], cfg["ms"][g]))
    th = math.radians(14.0)
    Mprop = om ** 2 * I_ch * math.sin(th) * math.cos(th)
    CM = 0.10        # |Cm c/4| nose-down of the thick cambered box [guessed; thin-airfoil value for 6.8 % camber is about 0.2]
    Maero = sum(0.5 * RHO * om ** 2 * CM * c ** 2 * (b ** 3 - a ** 3) / 3 for a, b, c, t in gg["st"])
    L_blade = rr["T"] / 2
    r_cp = (gg["S4"] / gg["S3"])            # lift centroid radius with constant Cl [calc]
    M_flap = L_blade * (r_cp - gg["r0"])
    struct[g] = dict(F=F, F1=F1, F_feather=F_feather, mot_g=mot_g, Mprop=Mprop, Maero=Maero, M_flap=M_flap, I_ch=I_ch)
    P(f"rotor {g}: root pull {F:.0f} N (x1.3 {1.3*F:.0f}), knuckle-1 pull {F1:.0f} N, feather thrust bearing {F_feather:.0f} N vs 51100 C0 14 kN "
      f"[repo v2 pitch_mech] SF {14000/F_feather:.1f}; motor g-levels {mot_g}; flap moment at the root {M_flap:.2f} N m per blade "
      f"(into the over-centre toggle); propeller moment at 14 deg {Mprop:.2f} N m + aero {Maero:.2f} N m per blade [calc]")
Fmax = max(s["F"] for s in struct.values()); F1max = max(s["F1"] for s in struct.values())
for nm, F_, d, tl in (("root pin d5 (304 dowel), lugs 2 x 10 mm", Fmax, 5.0, 20.0), ("knuckle-1 pin d4, lugs 2 x 8 mm", F1max, 4.0, 16.0),
                      ("root pin d6, lugs 2 x 12 mm (refined)", Fmax, 6.0, 24.0)):
    tau = F_ / (2 * math.pi * d ** 2 / 4); sb = F_ / (d * tl)
    P(f"  {nm}: shear {tau:.0f} MPa vs 0.6 x 205 = 123 [guessed 304 yield]; lug bearing {sb:.1f} MPa vs PETG 39 [repo v2 locks] [calc]")
P("  lift on a blade acts anti-curl (tips up): it loads the hand3 back stops, not the knuckle servos; before spin-up gravity curls the"
  " tips down and the straight-end toggles hold it [calc sign, repo cephalo2 hand3e/hand3_finger.py stop tooth]")

# =============================================================== 10. feather / collective
P("\n== FEATHER (root roll STS3215 through a printed 3:1, 51100 + 2 radial bearings)")
GF, ETAG = 3.0, 0.90
for g in ("A", "B"):
    s = struct[g]
    tau = (s["Mprop"] + s["Maero"]) / GF / ETAG
    s["tau_feather"] = tau
    P(f"rotor {g}: hold {s['Mprop']+s['Maero']:.2f} N m per blade -> servo {tau:.2f} N m = {tau/MOT['STS3215']['cont']:.2f} x rated, "
      f"{tau/MOT['STS3215']['stall']:.2f} x stall [calc]")
P("the propeller and Cm moments both push toward flat pitch at every pitch above zero, so the 3:1 backlash is always taken up on the"
  " same flank: it becomes a fixed offset trimmed on the bench, not a scatter [calc sign]")
err = dict(encoder=0.088 / GF, deadband=2 * 0.088 / GF, servo_comp=0.3 / GF, gear_flex=0.10, bench_trim=0.15)
err_rss = math.sqrt(sum(x ** 2 for x in err.values()))
err_sum = sum(err.values())
P(f"blade-to-blade pitch error budget (deg): {{{', '.join(f'{k} {v:.3f}' for k, v in err.items())}}} -> RSS {err_rss:.2f}, sum {err_sum:.2f} "
  "[calc; 4096 counts/rev, deadband 2 counts, servo compliance 0.3 deg at the horn and gear flex 0.1 deg guessed, bench trim 0.15 guessed]")
# thrust vs collective: uniform-inflow BEM, calibrated at the reference pitch
TH_REF = 16.0; A_L0 = -3.9   # geometric pitch for Cl_ref [repo rev6 16 deg]; zero-lift angle: half the thin-plate -7.8 deg [repo v2 pitch_mech, guessed half]
def ct_of(theta_deg, sig, a):
    te = math.radians(theta_deg - A_L0)
    # CT = sig a/2 (te/3 - lam/2), lam = sqrt(CT/2): solve the quadratic in x = sqrt(CT)
    A_ = 1.0; B_ = sig * a / 4 / math.sqrt(2); C_ = -sig * a / 2 * te / 3
    x = (-B_ + math.sqrt(B_ ** 2 - 4 * A_ * C_)) / 2 if te > 0 else 0.0
    return x * x
gA_ = cfg["gA"]; ct_ref = (CL_REF / 6) * gA_["sigma"]
te_ref = math.radians(TH_REF - A_L0)
a_lift = 2 * ct_ref / (gA_["sigma"] * (te_ref / 3 - math.sqrt(ct_ref / 2) / 2))
P(f"lift slope fitted to Cl {CL_REF} at {TH_REF} deg: a = {a_lift:.2f} /rad ({a_lift/(2*math.pi):.2f} x 2 pi) [calc]")
ths = {}
for th_ in (A_L0, 0.0, 6.0, 10.0, 12.0, 14.0, 16.0, 20.0):
    ths[th_] = ct_of(th_, gA_["sigma"], a_lift) / ct_of(TH_REF, gA_["sigma"], a_lift)
P("thrust at fixed rpm vs pitch (fraction of the 16 deg thrust):", {round(k, 1): round(v, 2) for k, v in ths.items()}, "[calc]")
cl_hover = tr["A"]["cl"]
th_hover = A_L0 + (TH_REF - A_L0) * (cl_hover / CL_REF)   # approx: Cl ~ effective angle at the same inflow share [calc]
STOP = 10.0
f_stop = ct_of(STOP, gA_["sigma"], a_lift) / ct_of(th_hover, gA_["sigma"], a_lift)
P(f"hover collective about {th_hover:.1f} deg (A, Cl {cl_hover:.2f}); zero-thrust spin-up at {A_L0} deg geometric; "
  f"CF min-pitch pawl at {STOP} deg keeps {f_stop:.2f} of hover thrust at hover rpm; holding hover would need +{(1/math.sqrt(f_stop)-1)*100:.0f} % rpm"
  f" vs +{(0.855/RPM_USE-1)*100:.0f} % available: the pawl turns a feather brown-out into a fast"
  f" descent ({f_stop*(0.855/RPM_USE)**2:.2f} W at full rpm), not a flip [calc]")
YAWK = {}
for g in ("A", "B"):
    gg = cfg["gA"] if g == "A" else cfg["gB"]; rr = tr[g]
    p1 = rotor_perf(gg, rr["T"], rr["cl"] + 0.02, CD_REF)
    YAWK[g] = (p1["Q"] - rr["Q"]) / 0.02 * (a_lift / 57.3 * 0.5)   # dQ per deg of collective at constant thrust (rpm re-solved) [calc]
P(f"yaw by differential collective at constant thrust: dQ/dtheta A {YAWK['A']:.3f}, B {YAWK['B']:.3f} N m/deg "
  f"(Cl per deg {a_lift/57.3*0.5:.3f}, half the 2D slope for inflow feedback, guessed) [calc]")
dQ_rpm = tr["Q"] * 0.02 * 1.0   # +1 % rpm at constant pitch: T +2 %, P +3 %, Q +2 % [calc]
P(f"yaw by differential rpm: +1 % rpm on one rotor -> +{dQ_rpm:.3f} N m and +2 % of its thrust (repo quotes 0.13 N m per 1 %) [calc]")

# =============================================================== 11. flight control
P("\n== FLIGHT CONTROL (2-axis Cardan chassis gimbal under the mast)")
m_c, Lc, dl = 1.2, 0.100, 15.0     # chassis: 8S 531 g pack [repo review], 2 FOC ESC, FC, BMS, bus boards; L, tilt [repo v2 option 5, guessed]
auth = m_c * G * Lc * math.sin(math.radians(dl))
need_cg = 0.10
p1 = 0.27 * err_sum                 # 1P moment from a blade-to-blade pitch error [repo 0.27 N m/deg]
# rigid-rotor edgewise-gust moment per rotor, constant-Cl estimate: Nb/2 rho c Cl Omega V (R^3-r0^3)/3 [calc]
Vg = 3.0
Mg = {}
for g in ("A", "B"):
    gg = cfg["gA"] if g == "A" else cfg["gB"]; rr = tr[g]
    Mg[g] = NB * 0.5 * RHO * gg["cbar"] * rr["cl"] * rr["om"] * Vg * (gg["R"] ** 3 - gg["r0"] ** 3) / 3
res_g = abs(Mg["A"] - Mg["B"])
drag_g = 0.5 * RHO * Vg ** 2 * 0.5 * math.pi * RS ** 2 * 0.06    # sphere drag x CG-to-centre lever 60 mm [guessed Cd 0.5, lever]
I_rot = {}
for g in ("A", "B"):
    gg = cfg["gA"] if g == "A" else cfg["gB"]
    I_rot[g] = 2 * sum(m * ((a + b) / 2) ** 2 for (a, b, c, t), m in zip(gg["st"], cfg["ms"][g])) + 2 * M_ROOT * (gg["r0"] - L0) ** 2 + \
        (0.20 if g == "A" else 0.15) * RS ** 2 * 0.6   # + shell section [guessed mass, thin shell ~ 2/3 m r^2]
H = {g: I_rot[g] * tr[g]["om"] for g in I_rot}
Hnet = abs(H["A"] - H["B"])
P(f"authority {auth:.3f} N m per axis ({m_c} kg x {Lc*1e3:.0f} mm x sin {dl}); servo hold {auth:.2f} N m = {auth/MOT['STS3215']['cont']:.2f} x rated [calc]")
P(f"steady demand: CG error 0.10 N m (= {0.1/T*1e3:.1f} mm at {T:.0f} N) -> {0.1/auth*100:.0f} % of authority [calc]")
P(f"1P pitch-error moment {p1:.3f} N m oscillating at {tr['A']['rpm']/60:.0f}/{tr['B']['rpm']/60:.0f} Hz (filtered by the body; adds vibration, not trim) [calc]")
P(f"3 m/s edgewise gust: rigid-rotor moment A {Mg['A']:.2f}, B {Mg['B']:.2f} N m; counter-rotation cancels all but {res_g:.3f} N m; "
  f"body drag moment {drag_g:.3f} N m -> gust total {res_g+drag_g:.3f} N m [calc]")
tot_need = need_cg + res_g + drag_g
mis = 0.10 * Mg["A"]
P(f"with a 10 % A/B mismatch (rpm, Cl or chord) the residual is {mis:.3f} N m -> CG + gust {need_cg+mis+drag_g:.3f} N m; "
  "the inflow-gradient pitch moment of a rigid rotor is NOT modelled [calc]")
P(f"CG error + 3 m/s gust = {tot_need:.3f} N m vs authority {auth:.3f} -> margin {auth/tot_need:.2f}x; gust limit for the remainder "
  f"{Vg*(auth-need_cg)/(res_g+drag_g):.1f} m/s (linear) [calc]")
P(f"rotor inertia A {I_rot['A']:.3f}, B {I_rot['B']:.3f} kg m2; H A {H['A']:.1f}, B {H['B']:.1f}, net {Hnet:.1f} N m s; a full-authority moment "
  f"precesses the net momentum at {auth/max(Hnet,1e-6):.3f} rad/s, so pitch and roll couple: feed-forward the cross axis [calc]")
J_ch = m_c * Lc ** 2 + 0.004
P(f"gimbal: chassis J {J_ch:.4f} kg m2 about the pivot; 15 deg move at {S_PER_60/SPEED_DERATE:.3f} s/60 deg -> {15/60*S_PER_60/SPEED_DERATE:.3f} s; "
  f"attitude loop about 1-2 Hz [calc, guessed loop rule]")

# take-off and landing on a fixed pole foot (no launch cup)
CG_Z = -0.060      # robot CG below the sphere centre in flight pose [repo 58 mm design CG, rounded, guessed for V2]
FOOT_R, FOOT_P = 0.025, 0.003
h_cg = RS + FOOT_P + CG_Z
tip_foot = math.degrees(math.atan(FOOT_R / h_cg))
hold_rest = M * G * FOOT_R
strike = {}
for beta_c in (0.0, 5.0, 8.0):
    for g in ("A", "B"):
        gg = cfg["gA"] if g == "A" else cfg["gB"]
        z_root = -RS * math.cos(math.radians(POLAR[g]))
        # tip position in the robot frame, tilt about the foot edge [calc]
        x_t = gg["R"] * math.cos(math.radians(beta_c)) if beta_c else gg["R"]
        z_t = z_root + (gg["R"] - (gg["r0"] - L0)) * math.sin(math.radians(beta_c))
        zf = -(RS + FOOT_P)
        for ang in np.arange(0, 45, 0.1):
            a_ = math.radians(ang)
            # rotate about the foot edge at (FOOT_R, zf) toward the tip
            xr = FOOT_R + (x_t - FOOT_R) * math.cos(a_) + (z_t - zf) * math.sin(a_)
            zr = zf - (x_t - FOOT_R) * math.sin(a_) + (z_t - zf) * math.cos(a_)
            if zr <= zf:
                strike[(g, beta_c)] = ang; break
P(f"\nTAKE-OFF on a fixed pole foot: TPU ring r {FOOT_R*1e3:.0f} mm, {FOOT_P*1e3:.0f} mm proud of cap A on the mast end (beside the repo sensor board);"
  f" CG {h_cg*1e3:.0f} mm above the floor; foot tip angle {tip_foot:.1f} deg; static hold {hold_rest:.2f} N m before thrust, "
  f"{hold_rest*0.1:.2f} N m at 90 % thrust; past the foot edge it rests on cap A with the CG below the centre (self-righting) [calc]")
P(f"blade-tip ground strike angle (deg) by coning: {{{', '.join(f'{g} {int(b)} deg: {v:.1f}' for (g, b), v in strike.items())}}} [calc]")
# landing on the foot
LAND = {}
for lab, v, s in (("normal 0.5 m/s, TPU 8 mm", 0.5, 0.008), ("hard 1.5 m/s", 1.5, 0.008), ("motor cut 1 m drop", math.sqrt(2 * G * 1.0), 0.008)):
    a_ = v ** 2 / (2 * s)
    LAND[lab] = dict(a_g=a_ / G, F=M * a_, rotorA_axial=(I_rot["A"] / 0.03 ** 2 * 0 + 1.25) * a_, toggle_M=0.50 * a_ * 0.10)
    P(f"landing {lab}: {a_/G:.1f} g, foot/mast {M*a_:.0f} N; rotor A (about 1.25 kg) axial into its mast bearing {1.25*a_:.0f} N; "
      f"arm root flap moment {0.50*a_*0.10:.1f} N m into the root toggle (arm 0.5 kg at 100 mm) [calc, foot crush guessed]")
P("landing never loads the Hirth: the rotors still turn on their bearings when the foot touches; the lock engages after spin-down [design]")

# =============================================================== 12a. how far can a stubby knuckle bend (2-D polygon sweep)
def poly_in(poly, pts):
    inside = np.ones(len(pts), bool)
    for i in range(len(poly)):
        p0, p1 = np.array(poly[i]), np.array(poly[(i + 1) % len(poly)])
        e = p1 - p0; n = np.array([-e[1], e[0]])
        inside &= (pts - p0) @ n > 1e-9
    return inside
def ccw(p):
    a_ = sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))
    return p if a_ > 0 else p[::-1]
def max_curl(t1, t2, l1, l2, yp, c1, c2):
    """seg 1 behind the pin (x < 0), seg 2 ahead; outer (sphere) face y = 0; pin at depth yp; palm-side relief chamfers
    from the pin height to the inner face, c1 / c2 mm long. Returns the largest curl (deg) before the solids touch [calc]."""
    s1 = ccw([(-l1, 0), (0, 0), (0, yp), (-c1, t1), (-l1, t1)])
    s2 = ccw([(0, 0), (l2, 0), (l2, t2), (c2, t2), (0, yp)])
    X, Y = np.meshgrid(np.linspace(0, l2, 120), np.linspace(0, t2, 60))
    pts = np.c_[X.ravel(), Y.ravel()]; pts = pts[poly_in(s2, pts)]
    best = 0
    for b_ in range(0, 181):
        th = math.radians(b_)
        Rm = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        q = (pts - np.array([0, yp])) @ Rm.T + np.array([0, yp])
        if poly_in(s1, q).any():
            break
        best = b_
    return best
P("\n== HOW FAR CAN THE KNEE KNUCKLE CURL (66 x 28 mm femur, 40 x 16 mm tibia segment, pin depth from the outer face, palm relief)")
KCAP = {}
for yp in (5, 7, 9):
    for c1, c2 in ((0, 0), (11, 8), (20, 15), (25, 20), (30, 25)):
        KCAP[(yp, c1, c2)] = max_curl(28, 16, 66, 40, yp, c1, c2)
P("max curl deg by (pin depth mm, relief seg1 mm, relief seg2 mm):", {f"{k}": v for k, v in KCAP.items()}, "[calc]")
KNEE_PIN, KNEE_REL = 7, (25, 20)
KNEE_MAX = KCAP[(KNEE_PIN, *KNEE_REL)]
P(f"design knee: pin {KNEE_PIN} mm under the outer face (own-segment CF then acts anti-curl into the back stop), reliefs {KNEE_REL} mm"
  f" -> {KNEE_MAX} deg; a 25 mm relief cuts into a servo pocket at the knee end, so the knee STS3215 sits at the hip end of segment 1"
  f" and drives the knee pin by a GT2 9 mm belt 16T -> 32T (2:1) [design; belt rating not looked up]")
DIST_MAX = max_curl(16, 16, 40, 40, 5, 8, 8)
P(f"distal knuckle (16 mm both sides, pin 5 mm deep, 8 mm reliefs): {DIST_MAX} deg vs stow 15.3 + toe 40 [calc]")
# pre-curled tibia: K2, K3 locked on their curled-end toggles at the stow curl (15.3 deg each)
cu = math.radians(math.degrees(0.040 / RS))
vx = 0.040 * (1 + math.cos(cu) + math.cos(2 * cu)); vy = -0.040 * (math.sin(cu) + math.sin(2 * cu))
B_CURL, D_CURL = math.hypot(vx, vy), -math.degrees(math.atan2(vy, vx))
vx1 = 0.040 * (1 + 2 * math.cos(cu)); vy1 = -0.040 * 2 * math.sin(cu)
B_CURL1, D_CURL1 = math.hypot(vx1, vy1), -math.degrees(math.atan2(vy1, vx1))
P(f"pre-curled tibia (K2, K3 on their curled-end toggles, the ball-mode pose): chord {B_CURL*1e3:.1f} mm, turned {D_CURL:.1f} deg in the curl"
  f" sense, so the knee needs {D_CURL:.1f} deg less bend [calc]")

# =============================================================== 12. legs: refined
P("\n== LEGS (roll-yoke 3-DOF leg; legs_sweep crawl and IK, refined lever arms)")
bA = 0.120; bB = 0.112 if AK.startswith("B4") else 0.120
LEGSW = []
def c2pts(m, w):
    return 4 * min(1, max(0, m * 1e3 / 80)) + (3.0 if w <= 0.8 else 3.0 * min(1, max(0, (1.5 - w) / 0.7)))
def knee_need(L_, bt, curl_off):
    q2min = min(l["q2"][0] for l in L_["legs"].values())
    lifts = [LS.foot_lift(g, rfx - LS.HIPS[g][0], 0.066, bt) for g in ("A", "B") for rfx in (L_["rf"],)]
    dl = max(abs(v[1]) for v in lifts if v) if all(lifts) else 99
    return abs(q2min) - curl_off + dl
for tib, bt, off in (("straight", 0.120, 0.0), ("K2 curled", B_CURL1, D_CURL1), ("K2+K3 curled", B_CURL, D_CURL)):
    for rf in (0.185, 0.193, 0.200):
        for clear in (0.050, 0.060):
            for beta in (0.85, 0.90):
                for sw in (0.060,):
                    L = legs_eval(T, rf, clear, S_STRIDE, beta, bt, bt, knee_gear=KG, sway=sw); L["rf"] = rf
                    rr_ = [min(l["roll"][0] for l in L["legs"].values()), max(l["roll"][1] for l in L["legs"].values())]
                    kn = knee_need(L, bt, off) if L["reach"] else 999
                    q2max = max(l["q2"][1] for l in L["legs"].values()) + off
                    LEGSW.append(dict(tib=tib, b=bt, off=off, rf=rf, clear=clear, beta=beta, sway=sw, margin=L["margin"],
                                      worst=max(L["ratio"].values()), reach=L["reach"], cos_tib=L["cos_tib"], ratio=L["ratio"], roll=rr_,
                                      knee=kn, q2max=q2max, c2=c2pts(L["margin"], max(L["ratio"].values())) + 3))
                    P(f"{tib:12s} rf {rf*1e3:.0f} belly {clear*1e3:.0f} duty {beta} sway {sw*1e3:.0f}: margin {L['margin']*1e3:.1f} mm, worst servo "
                      f"{max(L['ratio'].values()):.2f} x rated, roll {rr_[0]:.0f}..{rr_[1]:.0f}, knee bend needed {kn:.0f} deg (cap {KNEE_MAX}), least bend {q2max:.0f} (must be < 0), "
                      f"reach {L['reach']}, C2 {LEGSW[-1]['c2']:.2f} [calc]")
okL = [x for x in LEGSW if x["reach"] and x["worst"] <= 0.85 and x["roll"][1] - x["roll"][0] <= 70 and x["knee"] <= KNEE_MAX and x["q2max"] <= -2 and x["beta"] == 0.85]
P(f"rows that pass reach, servo <= 0.85 rated, roll span <= 70 deg, knee <= {KNEE_MAX} deg, duty 0.85: {len(okL)}")
if not okL:
    okL = [x for x in LEGSW if x["reach"] and x["worst"] <= 0.85 and x["beta"] == 0.85 and x["q2max"] <= -2]
    okL = [min(okL, key=lambda x: x["knee"])]
    P("  none pass the knee cap: taking the row with the smallest knee need")
pickL = max(okL, key=lambda x: (round(x["c2"], 1), -x["worst"]))
RF, CLEAR, BETA, SWAY = pickL["rf"], pickL["clear"], pickL["beta"], pickL["sway"]
bA = bB = pickL["b"]; KOFF = pickL["off"]
L = legs_eval(T, RF, CLEAR, S_STRIDE, BETA, bA, bB, knee_gear=KG, sway=SWAY); L["rf"] = RF
alt = [x for x in LEGSW if x["tib"] == pickL["tib"] and x["rf"] == RF and x["clear"] == CLEAR and x["sway"] == SWAY and x["beta"] == 0.90]
if alt:
    P(f"careful-mode alternative (same stance, duty 0.90): margin {alt[0]['margin']*1e3:.1f} mm, C2 {alt[0]['c2']:.2f}, at 2/3 of the speed [calc]")
P(f"PICK tibia {pickL['tib']}, stance rf {RF*1e3:.0f} mm, belly {CLEAR*1e3:.0f} mm, duty {BETA}, sway cap {SWAY*1e3:.0f} mm: margin {L['margin']*1e3:.1f} mm (after 1.5 mm CG tol), "
  f"sway {L['cr']['sway']*1e3:.0f} mm, peak foot {L['cr']['fmax']*T:.1f} N ({L['cr']['fmax']:.3f} W) [calc]")
for k in ("hip", "knee", "lat"):
    v, d = L["worst"][k]
    P(f"  worst {k}: joint {v:.2f} N m = foot {d['F']:.1f} N x lever {d['lever']*1e3:.0f} mm (pose hip {d['q1']:.0f}, knee {d['q2']:.0f}, roll {d['roll']:.0f} deg) [calc]")
P("  servo torque (N m) and x rated:", {k: (round(float(v), 2), round(float(L['ratio'][k]), 2)) for k, v in L["srv"].items()}, "[calc, gear eta 0.95]")
lean_lever = max(0.0, -L["cos_tib"]) * 0.100           # foot inboard of K2 by up to cos x 100 mm of tibia [calc]
M_k2 = L["cr"]["fmax"] * T * lean_lever
TOG_LEV, TOG_PAST = 0.008, 3.0                            # toggle rocker 8 mm, parked 3 deg past dead centre [design, guessed]
tog_F = M_k2 / TOG_LEV
tog_servo = M_k2 * math.sin(math.radians(TOG_PAST)) * 0.5  # crank torque near dead centre ~ M sin(past) x lever ratio 0.5 [calc approx]
P(f"  distal knuckles: min cos(tibia) {L['cos_tib']:.2f}. Below 0 the foot is INBOARD of K2 (B legs at the inner stride end), so the load curls"
  f" the tibia: up to {M_k2:.2f} N m at K2. K2 and K3 stand on their curled-end toggles (dead-centre crank-rockers), which carry it both ways:"
  f" coupler {tog_F:.0f} N, STS3032 sees about {tog_servo:.3f} N m = {tog_servo/MOT['STS3032']['cont']:.2f} x rated [calc]")
P(f"  without the toggle K2 would need {M_k2:.2f} N m = {M_k2/MOT['STS3032']['stall']:.1f} x STS3032 stall: the toggle is load-bearing, not optional [calc]")
for g in ("A", "B"):
    arc = RS * math.radians(180 - MAST_KEEP - POLAR[g]); need = sum(x[0] for x in ARMSETS[AK][g]) + L0
    P(f"  stow arc {g}: {arc*1e3:.0f} mm from the hinge to the mast keep-out vs arm {need*1e3:.0f} mm -> margin {(arc-need)*1e3:.0f} mm [calc]")
P(f"  knee drive fit in segment 1 (66 x 78 x 28): STS3215 body 45.2 mm long from 18 to 63 mm from the knee pin (clear of the 25 mm palm relief"
  f" at the inner face), GT2 9 mm belt 16T -> 32T to a pulley on the knee pin; shaft span 35 of the 78 mm chord leaves room for the belt beside it [calc, layout]")
# ranges
q1s = [min(l["q1"][0] for l in L["legs"].values()), max(l["q1"][1] for l in L["legs"].values())]
q2s = [min(l["q2"][0] for l in L["legs"].values()), max(l["q2"][1] for l in L["legs"].values())]
rolls = [min(l["roll"][0] for l in L["legs"].values()), max(l["roll"][1] for l in L["legs"].values())]
lift = {g: LS.foot_lift(g, RF - LS.HIPS[g][0], 0.066, bA) for g in ("A", "B")}
stowq1 = {g: POLAR[g] + math.degrees((L0 + 0.033) / RS) for g in ("A", "B")}
P(f"  hip pitch (femur elevation): stance {q1s[0]:.0f} to {q1s[1]:.0f} deg; +30 mm lift adds {lift}; flight 0; stow "
  f"A {stowq1['A']:.0f} / B {stowq1['B']:.0f} -> joint range {min(q1s[0],0):.0f} to {max(stowq1.values()):.0f} deg, servo x{HIP_GEAR} = "
  f"{HIP_GEAR*(max(stowq1.values())-min(q1s[0],0)):.0f} deg of 360 [calc]")
kq = [q2s[0] + KOFF, q2s[1] + KOFF]; kl = kq[0] + min(v[1] for v in lift.values() if v)
P(f"  knee joint: stance {kq[0]:.0f} to {kq[1]:.0f} deg (curl sense; tibia chord {q2s[0]:.0f} to {q2s[1]:.0f}, minus the {KOFF:.1f} deg pre-curl), "
  f"with the 30 mm lift {kl:.0f}; stow curl {math.degrees((0.066+0.040)/2/RS):.1f}; flight 0 on the back stop -> needs {abs(kl):.0f} deg vs "
  f"{KNEE_MAX} deg capacity (variant asked about 125) [calc]")
lift20 = {g: LS.foot_lift(g, RF - LS.HIPS[g][0], 0.066, bA, lift=0.020) for g in ("A", "B")}
kl20 = kq[0] + min(v[1] for v in lift20.values() if v)
P(f"  with a 20 mm foot lift (flat floor) the knee needs {abs(kl20):.0f} deg -> {KNEE_MAX-abs(kl20):.0f} deg margin; with 30 mm it has {KNEE_MAX-abs(kl):.0f} [calc]")
P(f"  hip roll: stance {rolls[0]:.0f} to {rolls[1]:.0f} deg; flight feather {A_L0} to +24; stow 0 -> yoke range {min(rolls[0],A_L0):.0f} to "
  f"{max(rolls[1],24):.0f}, servo x3 = {3*(max(rolls[1],24)-min(rolls[0],A_L0)):.0f} deg [calc]")
P(f"  distal knuckles: stow curl {math.degrees(0.040/RS):.1f} deg each; stance: K2, K3 {'on their curled-end toggles' if KOFF else 'straight'}; toe K4 curls 20-40 deg in swing [calc]")
# swing time and speed
tA = lift["A"]; dq1, dq2 = abs(tA[0]), abs(tA[1])
t_lift = max(HIP_GEAR * dq1, KG * dq2) / 60 * S_PER_60 / SPEED_DERATE
dz_typ = abs(-(RS + CLEAR) + LS.BARREL - LS.HIPS["A"][1])
d_roll = math.degrees(math.atan(S_STRIDE * math.sin(math.radians(45)) / dz_typ))
t_roll = 3 * d_roll / 60 * S_PER_60 / SPEED_DERATE
t_rad = 2 * (S_STRIDE * math.cos(math.radians(45)) / 0.15 * 57.3) / 60 * S_PER_60 / SPEED_DERATE   # radial via hip, about 0.15 m lever [calc approx]
t_sw = max(2 * t_lift, max(t_roll, t_rad)) + 0.05
T_cyc = t_sw / (1 - BETA)
v_walk = S_STRIDE / T_cyc
P(f"  swing: lift/lower {2*t_lift:.2f} s, return roll {d_roll:.0f} deg joint = {t_roll:.2f} s, radial {t_rad:.2f} s -> swing {t_sw:.2f} s; cycle {T_cyc:.2f} s; "
  f"step length {S_STRIDE*1e3:.0f} mm; speed {v_walk*1e3:.1f} mm/s ({v_walk*3.6:.3f} km/h) [calc, loaded speed 0.7 x no-load guessed]")
P(f"  turning: tangential foot moves of +-20 mm at rf {RF*1e3:.0f} -> about {math.degrees(0.020/RF):.0f} deg per cycle [calc]")
# stand up from the foot and set the legs down
L_low = legs_eval(T, RF, 0.004, 0.0, 1.0, bA, bB, knee_gear=KG) if False else None
def static4(clear_):
    LS.Z_FLOOR = -(RS + clear_)
    out = {}
    for g in ("A", "B"):
        hr, hz = LS.HIPS[g]; b_ = bA if g == "A" else bB
        s = LS.ik2(RF - hr, -(RS + clear_) + LS.BARREL - hz, 0.066, b_)
        if s is None:
            out[g] = None; continue
        q1, q2, kx = s; F = T / 4
        out[g] = dict(hip=F * (RF - hr) / HIP_GEAR / 0.95, knee=F * (RF - hr - kx) / KG / (0.95 if KG > 1 else 1), q1=math.degrees(q1), q2=math.degrees(q2))
    return out
for clr in (0.004, 0.020, CLEAR):
    s4 = static4(clr)
    P(f"  4-foot static lift at belly {clr*1e3:.0f} mm (W/4 per foot): " + ", ".join(
        f"{g}: " + ("no reach" if v is None else f"hip servo {v['hip']:.2f}, knee servo {v['knee']:.2f} N m (q1 {v['q1']:.0f}, q2 {v['q2']:.0f})")
        for g, v in s4.items()) + " [calc]")
LS.Z_FLOOR = -(RS + CLEAR)

# =============================================================== 13. locks
P("\n== LOCKS AND PARK")
r_d, N_t, fw, flank = 0.040, 24, 6.0, 15.0
pitch_ = 2 * math.pi * r_d * 1000 / N_t
Tcap = (N_t / 3) * (pitch_ / 2 * fw * 0.5 * 39) * r_d       # locks_sweep O2 dog model [repo v2 locks]
mu = 0.15
yaw_walk = 2 * 0.6 * (L["cr"]["fmax"] * T * 1.5) * RF       # 2 feet x mu 0.6 x dyn foot x r [calc, as locks_sweep]
yaw_fall = 2 * 0.6 * (M * 12 * G / 4) * RF                   # 12 g leg drop on 4 feet [repo v2 locks 12 g]
sep = lambda Q: Q / r_d * math.tan(math.radians(flank) - math.atan(mu))
P(f"Hirth 24 T, r 40, face 6 mm, PETG: capacity {Tcap:.0f} N m [repo v2 locks model]; walk yaw {yaw_walk:.1f} N m (SF {Tcap/yaw_walk:.0f}), "
  f"12 g leg drop {yaw_fall:.1f} N m (SF {Tcap/yaw_fall:.1f}) [calc]")
P(f"15 deg flank separation force: walk {sep(yaw_walk):.0f} N, drop {sep(yaw_fall):.0f} N -> over-centre cam preload 60 N holds walking, slips "
  f"(fuse) in a hard drop [calc, preload guessed]")
park_KE = {g: 0.5 * I_rot[g] * tr[g]["om"] ** 2 for g in I_rot}
t_spin = {g: I_rot[g] * tr[g]["om"] / (tr["Q"] + QLIM) for g in I_rot}
P(f"spin-down: KE A {park_KE['A']:.0f} J, B {park_KE['B']:.0f} J; aero drag {tr['Q']:.1f} + regen brake {QLIM:.1f} N m -> "
  f"about {max(t_spin.values()):.1f} s to stop (upper bound, aero torque falls with rpm); index by FOC + encoder to +-7 deg, Hirth flanks centre the rest [calc]")
P("index: 24 teeth = 15 deg; 2 arms per rotor need 180 deg symmetry only: 12 valid positions of 24; the FOC drive picks the slot pair [calc]")

# =============================================================== 14. per-joint motors, fit, wiring
P("\n== PER-JOINT MOTORS")
def fit(mot, seg):
    L_, W_, H_ = MOT[mot]["dims"]
    s, c, t, _ = seg
    centre = t + sag(c, 0.0) - sag(c, H_ / 2 / 1000)
    return f"through-thickness {W_}+4 = {W_+4:.1f} mm vs {t*1e3:.1f} at the edge, {centre*1e3:.1f} at the servo edge (spherical outer face); " \
           f"length {L_} vs pitch {s*1e3:.0f}; shaft span {H_} vs chord {c*1e3:.0f}"
j = []
gA = struct["A"]; gB = struct["B"]
j.append(("hip roll / feather", "STS3215, 3:1 printed", L["srv"]["hip roll (3:1)"], max(gA["tau_feather"], gB["tau_feather"]), "root yoke on the rotor shell, r ~120 mm"))
j.append(("hip pitch", "STS3215, 2.5:1 printed", L["srv"]["hip pitch (2.5:1)"], 0.0, "root yoke; flight load in the over-centre toggle"))
j.append(("knee (K1)", f"STS3215, {KG}:1", L["srv"][f"knee ({KG}:1)"], 0.0, "segment 1: " + fit("STS3215", SEG1)))
j.append(("K2-K4 (A) / K2-K3(-K4) (B)", "STS3032, 1:1", 0.0, 0.0, "segments 2-4: " + fit("STS3032", SEGT)))
for nm, mot, st, fl, where in j:
    m_ = MOT[mot.split(",")[0]]
    P(f"{nm}: {mot}; stance {st:.2f} N m ({st/m_['cont']:.2f} x rated); flight hold {fl:.2f} N m ({fl/m_['cont']:.2f}); {where} [calc]")
stow_curl = 0.04 * 9.81 * 0.25 * 0.10 + 0.010   # holding a 100 g outer chain horizontal on a 100 mm lever + friction [calc approx]
P(f"distal STS3032 duty: stow curl and toe curl only, worst about {stow_curl:.3f} N m = {stow_curl/MOT['STS3032']['cont']:.2f} x rated (on the ground,"
  f" arm horizontal) [calc approx]")
n15 = 4 * 3 + 2 + 1
n32 = sum(len(ARMSETS[AK][g]) - 2 for g in ("A", "A", "B", "B"))
P(f"motor count: {n15} STS3215 (12 leg, 2 gimbal, 1 Hirth) + {n32} STS3032 + 2 rotor motors = {n15+n32+2} actuators; arm joints {12+n32} [calc]")
I_root = (2.7 * 3 + 1.2 * (len(ARMSETS[AK]['A']) - 2) * 0.5)
P(f"bus per arm: one 3-wire Feetech TTL bus (12 V, GND, data) daisy-chained through every knuckle; 6 V buck in segment 2 feeds the STS3032s;"
  f" worst root current {I_root:.1f} A (3 STS3215 stalled + STS3032 at half stall) -> 20 AWG silicone to K1, 22 AWG beyond; each knuckle carries "
  f"a 1.5-turn flex coil beside the pin (bend r >= 6 mm), range 125 deg at K1 [calc, guessed wire rules]")
P("buses: rotor A bus 12 servos (or 10), rotor B bus 12 (or 10), body bus 3 (gimbal x2, Hirth); 1 Mbps sync-write about 1 ms, status reads"
  " about 0.3 ms per servo -> 100-200 Hz per bus [guessed protocol timings]")
# rotor-side energy and pogo
hold_r = hold_W / 2
E_rotor = hold_r * (hv["t"] + 1.0) / 60
P(f"rotor-side flight power {hold_r:.1f} W per rotor ({hold_W:.1f} W total, feather servos {max(gA['tau_feather'],gB['tau_feather']):.2f} N m each);"
  f" energy per flight (hover + 1 min spin) {E_rotor:.2f} Wh vs 2S 300 mAh 2.22 Wh x 0.8 x boost 0.88 = {2.22*0.8*0.88:.2f} Wh [calc]")
I_leg = 2 * 3 * (0.1 + 2.6 * 0.6)   # 2 legs x 3 STS3215 at 0.6 of stall peak [guessed duty]
P(f"pogo (leg and ball mode): worst rotor draw {I_leg:.1f} A at 12 V -> 16-way block: 6 x V+, 6 x GND at about 2 A per pin, 2 data, 2 spare"
  f" [calc, 2 A per pin guessed]")
g_pack = tr["B"]["om"] ** 2 * 0.025 / G
P(f"rotor pack at r 25 mm sees {g_pack:.0f} g in flight: pouch fully potted in a printed pocket, tabs inboard; risk not removed [calc]")

# =============================================================== 15. BOM
P("\n== BOM (bought)")
ratioA = limA["ratio"]
BOM = [
 ("T-Motor MN6007II KV320 (or KV160 for D2)", 2, 95.0, "[guessed price; spec search-summary]") if not DK.startswith("D0") else
 ("CubeMars RO80 KV105 Hall", 2, 137.99, "[repo-web openelab]"),
 ("shelf FOC ESC (VESC-class) with SPI encoder input, 8S/12S, >= 50 A", 2, 110.0, "[guessed]"),
 ("AS5047P encoder board + diametric magnet (motor shaft end)", 2, 15.0, "[guessed]") if not DK.startswith("D0") else ("Hall/encoder (in RO80)", 0, 0, ""),
 ("HTD 3M 15 mm belt + 20T aluminium pulley + idler bearings", 2, 18.0, "[guessed]") if not DK.startswith("D0") else ("-", 0, 0, ""),
 ("Feetech STS3215 12 V", n15, 22.00, "[repo-web Seeed buy-sheet]"),
 ("Feetech STS3032 6 V", n32, 41.66, "[repo-web RobotShop]"),
 ("Waveshare bus servo adapter", 3, 4.99, "[repo-web buy-sheet]"),
 ("ESP32 dev board (2 rotor + 1 body)", 3, 8.0, "[guessed]"),
 ("2S 300 mAh LiPo (2 + 2 spare)", 4, 7.0, "[guessed]"),
 ("12 V 3 A boost module per rotor + spare", 3, 6.0, "[guessed]"),
 ("6 V 3 A mini buck per arm + spare", 5, 3.0, "[guessed]"),
 ("12 V 20 A buck (body pogo rail)", 1, 20.0, "[guessed]"),
 ("pogo pin connector pairs, 16-way", 2, 10.0, "[guessed]"),
 ("51100 thrust bearing", 4, 2.0, "[guessed]"),
 ("6800ZZ radial bearing", 8, 1.5, "[guessed]"),
 ("MR63/MR85-class knuckle bearings", 2 * (12 + n32 - 8) + 8, 0.6, "[guessed]"),
 ("flanged polymer bushes", 24, 0.5, "[guessed]"),
 ("steel dowel pins 4-6 mm assortment", 1, 15.0, "[guessed]"),
 ("ball spring plungers (detents)", 20, 0.8, "[guessed]"),
 ("main pack 60 Wh usable class (8S 2.7 Ah or 12S 1.8 Ah)", 2, 45.0, "[guessed]"),
 ("flight controller with IMU", 1, 40.0, "[guessed]"),
 ("rotor main bearings, thin-section 6806/6808 class", 4, 6.0, "[guessed]"),
 ("gimbal bearings 688ZZ", 4, 1.0, "[guessed]"),
 ("Hirth cam springs, push rod, hardware", 1, 8.0, "[guessed]"),
 ("TPU filament 0.5 kg (pole foot, toe pads)", 1, 20.0, "[guessed]"),
 ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
 ("wire (20/22 AWG silicone), connectors", 1, 25.0, "[guessed]"),
 ("PETG filament 2 kg", 2, 20.0, "[guessed]"),
]
tot = 0.0; nb = 0
for name, q, u, tag in BOM:
    if q == 0: continue
    tot += q * u; nb += q
    P(f"  {q:3d} x {name}: {u:.2f} -> {q*u:.2f} USD {tag}")
P(f"bought BOM {tot:.0f} USD, {nb} bought items [calc]")

step_preview = 0.040 * math.sin(math.radians(0.18)) * 1e3 + 0.3 + 0.039 * math.sin(math.radians(err_sum)) * 1e3
travel = RS * math.radians(2 * dl)
# =============================================================== 15b. full cycle
P("\n== FULL CYCLE (actuator, time, numbers, failure)")
t_ext = HIP_GEAR * max(stowq1.values()) / 60 * S_PER_60 / SPEED_DERATE
t_up = max(I_rot[g] * tr[g]["om"] / (QLIM - 0.5 * tr["Q"]) for g in I_rot)
s4lo = static4(0.004)
CYC = [
 ("1 ball, rest", "none powered: Hirth cam over-centre, knuckles on curled-end toggles + ball detents, feather detent at 0, pogo mated",
  f"closure step {step_preview:.2f} mm", "drop: Hirth flanks slip at 121 N separation (fuse), rotor index lost -> FOC re-index"),
 ("2 extend arms", "4 hip pitch STS3215 (2.5:1) + every knuckle servo drives its toggle to the straight end",
  f"hip 84 deg = {HIP_GEAR*84:.0f} deg servo, about {t_ext:.1f} s; arms 65 mm above the floor at the A root",
  "a toggle short of dead centre lets the tip droop under gravity -> servo position check before unlock"),
 ("3 unlock", "Hirth STS3215 cam pulls both collars; pogo opens with them; rotor buses switch to the 2S packs + ESP32 radio",
  "cam stroke about 3 mm [guessed]", "radio link or rotor pack not healthy -> abort, re-lock (pogo restores power)"),
 ("4 spin up", "2 MN6007II via belts, FOC, counter-rotating and torque-matched; collective -3.9 deg (zero thrust) then hover pitch; coning 5 deg",
  f"about {t_up:.1f} s to {tr['A']['rpm']:.0f} rpm; CF pawl engages above about 1200 rpm; tips strike only past 14 deg tilt; foot holds 1.49 N m",
  "one ESC trips -> the other rotor's torque spins the body on its foot: both brake at once"),
 ("5 fly", "gimbal (2 STS3215) pitch/roll; differential collective and rpm for yaw; collective + rpm for thrust",
  f"authority 0.305 N m vs CG 0.10 + 3 m/s gust 0.05 (10 % mismatch); hover {hv['t']:.2f} min; Q {tr['Q']:.2f}/{QLIM:.2f} N m",
  "feather brown-out -> pawl 10 deg, fast descent; gimbal servo loss = no attitude control (single point)"),
 ("6 land, spin down", "descend 0.5 m/s onto the fixed pole foot; collective to the pawl, then regen brake; pawl drops out below 1200 rpm",
  "1.6 g, 95 N into the mast; never through the Hirth", "tilt > 14 deg at touch-down strikes a tip; 1 m motor-cut drop is 7.4 kN (crash case)"),
 ("7 lock", "FOC parks each rotor at a slot pair (+-7 deg), Hirth cam engages, flanks centre the rest, pogo mates",
  f"stop in about {max(t_spin.values()):.1f} s", "tooth-on-tooth: cam stalls -> nudge rotor 7 deg, retry"),
 ("8 legs down, stand", "feather/roll to 0, K2+K3 to curled-end toggles, hip pitch down + knee curl until 4 feet touch, then lift",
  f"from the foot: hip servo {s4lo['A']['hip']:.2f} N m, knee {s4lo['A']['knee']:.2f} N m (A); to belly {CLEAR*1e3:.0f} mm",
  "a 0.5 mm foot-height error unloads two feet [repo rev6]: level by servo current"),
 ("9 walk", "3 driven joints per leg (roll, hip pitch, knee); crawl, duty 0.85, sway 60 mm",
  f"margin {L['margin']*1e3:.1f} mm, servos <= {max(L['ratio'].values()):.2f} x rated, {v_walk*1e3:.0f} mm/s",
  "knee at its 115 deg relief limit with a 30 mm lift; a stumble puts landing moments into the knee and hip gears"),
 ("10 fold and clasp", "sit on the foot, lift legs, hip pitch to stow (72 / 84 deg), knuckles to curled-end toggles, detents click",
  "B stow margin 7 mm; hip servo 304 of 360 deg", "B tip strikes the mast keep-out if the hinge stack-up exceeds 7 mm"),
 ("11 roll", "gimbal bob tilts the chassis 15 deg in the locked ball", f"0.305 N m, about {travel*1e3:.0f} mm then it stops",
  "no continuous rolling: the bob turns with the shell (see C8)"),
]
for st_, act_, num_, fail_ in CYC:
    P(f"{st_}: {act_}. Numbers: {num_}. Failure: {fail_} [calc/design]")

# =============================================================== 16. scores (criteria rules, copied from v2 scoring.py)
P("\n== SCORES (criteria rules of v2 scoring.py)")
C1 = c1_score(hv["t"], tr["Q"] / QLIM)
m_pts = 4 * min(1, max(0, L["margin"] * 1e3 / 80)); wr = max(L["ratio"].values())
C2 = m_pts + (3.0 if wr <= 0.8 else 3.0 * min(1, max(0, (1.5 - wr) / 0.7))) + 3.0
C3 = 5 * min(1, auth / 0.56) + 2 + (2 if p1 < 0.5 * auth else 0) + 1      # cup-free: fixed pole foot
act = n15 + n32 + 2
C4 = max(0, 10 - max(0, math.floor((tot - 1200) / 300)) - (1 if act > 30 else 0))
g_out = max(max(x[1] for x in s["mot_g"]) for s in struct.values())
held = [("feather", float(max(gA["tau_feather"], gB["tau_feather"]) / 2.94)), ("hip pitch", float(L["srv"]["hip pitch (2.5:1)"] / 2.94)),
        ("knee", float(L["srv"][f"knee ({KG}:1)"] / 2.94)), ("roll", float(L["srv"]["hip roll (3:1)"] / 2.94))]
C5 = 10 - len([1 for n, x in held if 0.6 <= x <= 1.0]) - 2 * len([1 for n, x in held if x > 1.0]) - max(0, math.floor((g_out - 500) / 500))
C6 = 10 - (1 if Fmax > 2000 else 0) - 1           # root pull > 2 kN; landing moment into gears: only a stumble on bent legs
C7 = 10
step = 0.040 * math.sin(math.radians(0.18)) * 1e3 + 0.3 + 0.039 * math.sin(math.radians(err_sum)) * 1e3
tau_roll = m_c * G * Lc * math.sin(math.radians(dl))
slope = math.degrees(math.asin(tau_roll / (M * G * RS))) - math.degrees(0.01)
travel = RS * math.radians(2 * dl)
C8_rule = (5 if step <= 1.0 else 2) + 5 * min(1, max(0, slope / 5))
C8 = (5 if step <= 1.0 else 2) + 0.0
P(f"C1 {C1:.2f} (hover {hv['t']:.2f} min, Q ratio {tr['Q']/QLIM:.3f})")
P(f"C2 {C2:.2f} (margin {L['margin']*1e3:.1f} mm -> {m_pts:.2f}; worst servo {wr:.2f} x rated; 3 lateral DOF)")
P(f"C3 {C3:.2f} (authority {auth:.3f}; collective yes; 1P {p1:.3f} < {0.5*auth:.3f}; no cup: fixed pole foot)")
P(f"C4 {C4} (BOM {tot:.0f} USD, {act} actuators)")
P(f"C5 {C5} (held ratios to stall {[(n, round(x, 2)) for n, x in held]}; outer motor {g_out} g; envelope passes at the servo with the spherical outer face)")
P(f"C6 {C6} (root pull {Fmax:.0f} N > 2 kN: -1; stumble moments into knee/hip gears: -1; no part over its rpm; landing on the foot)")
P(f"C7 {C7}")
P(f"C8 {C8:.2f} by the honest reading (closure step {step:.2f} mm; the gimbal bob can tilt the locked ball only until the gimbal stop:"
  f" about {travel*1e3:.0f} mm of travel, no continuous rolling); the criteria formula would give {C8_rule:.2f} (slope {slope:.2f} deg)")
W_ = {"C1": 0.18, "C2": 0.18, "C3": 0.11, "C4": 0.15, "C5": 0.12, "C6": 0.12, "C7": 0.09, "C8": 0.05}
sc = dict(C1=C1, C2=C2, C3=C3, C4=C4, C5=C5, C6=C6, C7=C7, C8=C8)
total = sum(W_[k] * sc[k] for k in W_)
total_rule = total - W_["C8"] * C8 + W_["C8"] * C8_rule
P(f"weighted total {total:.2f} (with the criteria C8 formula {total_rule:.2f}); rough reported 6.22, common-basis 6.10 [calc]")

# =============================================================== 17. changed from rough
P("\n== CHANGED FROM ROUGH")
chg = [
 ("mass kg", ROUGH["M"], M), ("hover min (60 Wh)", ROUGH["hover_min"], hv["t"]),
 ("rotor Q N m (A / balanced)", ROUGH["Q"]["A"], tr["Q"]), ("Q limit N m", 3.6, QLIM), ("Q ratio", ROUGH["QR"]["A"], tr["Q"] / QLIM),
 ("rpm A", ROUGH["rpm"]["A"], tr["A"]["rpm"]), ("rpm B", ROUGH["rpm"]["B"], tr["B"]["rpm"]),
 ("stability margin mm", ROUGH["margin_mm"], L["margin"] * 1e3), ("hip pitch servo N m", ROUGH["hip_servo"], L["srv"]["hip pitch (2.5:1)"]),
 ("root pull N", ROUGH["root_pull"], Fmax), ("outer motor g", ROUGH["g_out"], g_out), ("BOM USD", ROUGH["bom"], tot),
 ("C1", ROUGH["C1"], C1), ("C2", ROUGH["C2"], C2), ("C3", ROUGH["C3"], C3), ("C8", ROUGH["C8"], C8),
]
for n, a, b in chg:
    P(f"  {n}: {a:.3f} -> {b:.3f}")

summary = dict(pick=dict(arms=AK, drive=DK, knee_gear=KG, rf=RF, belly=CLEAR, duty=BETA), M=M, hover_min=hv["t"], hover_main_only=hv["t_main"],
               FM_eff=hv["FM_eff"], rpm={g: tr[g]["rpm"] for g in ("A", "B")}, cl={g: tr[g]["cl"] for g in ("A", "B")},
               T_share_A=tr["sA"], Q=tr["Q"], Q_lim=QLIM, Q_ratio=tr["Q"] / QLIM, R={g: cfg["g" + g]["R"] for g in ("A", "B")},
               tip_speed={g: tr[g]["om"] * cfg["g" + g]["R"] for g in ("A", "B")}, margin_mm=L["margin"] * 1e3,
               servo=L["srv"], servo_ratio=L["ratio"], speed_mm_s=v_walk * 1e3, root_pull=Fmax, g_out=g_out, bom=tot, actuators=act,
               auth=auth, gust_need=tot_need, scores=sc, total=total, total_rule_C8=total_rule, rows=rows, legs_sweep=LEGSW, Cd_ref=CD_REF)
with open(os.path.join(HERE, "refine.json"), "w") as f:
    json.dump(summary, f, indent=1, default=float)
with open(os.path.join(HERE, "refine_out.txt"), "w") as f:
    f.write("\n".join(OUT) + "\n")
