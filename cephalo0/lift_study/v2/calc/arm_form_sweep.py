#!/usr/bin/env python3
"""Cephalo-0 lift study v2, sub-function ARM FORM: options sweep with hand numbers.

Run: python3 -I arm_form_sweep.py   (standard library only; writes arm_form_sweep.json and prints a table)

Tags: [repo] project files, [looked-up] search summaries (pages could not be fetched from this session),
[guessed] no source, [calc] derived here.  Nothing is measured.
"""
import json, math, os

G, RHO, RS = 9.81, 1.2, 0.150            # [criteria]
ETA, P_FIX, E_WH = 0.83, 30.0, 60.0      # [criteria]
Q_LIM = 3.6                              # N m per rotor, ESC/motor limit [repo rev6]
CORE_RAW = 5.002 - 1.500                 # kg, body2 raw mass minus the four rev5 arms [repo body2]
MARGIN = 1.05                            # repo mass convention [repo body2]
CL_EFF = 0.53                            # mean blade Cl, calibrated below on rev6 rotor A [calc]
PETG = 1.27e3                            # kg/m3 [repo rev6]
SKIN = 1.2e-3                            # m printed skin [repo joints, rev6 inner skin]
RIB_F = 0.45                             # ribs, barrels, lugs as a fraction of the skin mass [guessed]
HW_KN = 4.0e-3                           # kg per knuckle: 2 dowels, 2 MR63-class bearings, horn coupler [guessed]
WIRE = 1.5e-3                            # kg per segment, 3-core bus wire + flex loop [guessed]
CLR_T = 1.0e-3                           # m clearance around a motor in thickness [guessed]

# Motors.  m kg, stall N m, size mm (L, W, H; H along the output shaft), price USD
MOT = {
 "STS3215": dict(m=0.055, stall=2.94, size=(45.2, 24.7, 35.0), usd=22.0, V="12 V",
                 tag="[looked-up search summary: 45.2x24.7x35 mm, 55 g, 30 kg.cm @12 V, Seeed C047 USD 22]"),
 "STS3032": dict(m=0.020, stall=0.441, size=(23.2, 12.1, 28.5), usd=41.7, V="6 V",
                 tag="[repo hand3_design + looked-up search summary: 20 g, 4.5 kg.cm @6 V, RobotShop USD 41.66]"),
 "SCS0009": dict(m=0.0132, stall=0.2256, size=(23.2, 12.1, 25.25), usd=9.0, V="6 V",
                 tag="[repo hand3_design + looked-up search summary: 13.2 g, 2.3 kg.cm, Seeed USD 9 (others USD 19)]"),
 "N20worm": dict(m=0.013 + 0.004, stall=0.29, size=(39.0, 12.0, 10.0), usd=15.0 + 6.0, V="12 V",
                 tag="[looked-up search summary: E-S Motor 1220WG-N20VA 1/300, self-locking, stall >3 kg.cm, 18x12x10 gearbox, 39 mm long; mass 13 g, price 15 USD and 4 g / 6 USD joint driver board guessed]"),
}

def calibrate():
    """Cl that reproduces rev6 rotor A: 26 N at 1744 rpm, 2 blades, chord 80 mm, R 0.3635, root 0.14 [repo]."""
    om = 1744 * 2 * math.pi / 60
    R, r0, c, nb = 0.3635, 0.14, 0.080, 2
    k = 0.5 * RHO * nb * c * om ** 2 * (R ** 3 - r0 ** 3) / 3
    return 26.0 / k

def fm_of(tc):
    """FM rule [guessed]: anchor 0.45 for rev6 flat printed arms [repo]; thick knuckled sections lose."""
    if tc <= 0.24: return 0.45
    if tc <= 0.30: return 0.40
    return 0.33

# ---------------------------------------------------------------- options
# segs: list of (length m, chord m, thickness m, motor or None).  The motor sits in the upstream segment of each knuckle.
# root: list of motors in the root fitting (in the rotor shell).  rootA/rootB: polar angle from the BOTTOM pole (deg).
def seglist(n, s, c, t, motors):
    out = []
    for i in range(n):
        out.append((s, c, t, motors[i] if i < len(motors) else None))
    return out

T15 = 24.7e-3 + 2 * SKIN + CLR_T      # thickness for an STS3215 lying on its 24.7 mm face [calc]
T32 = 12.1e-3 + 2 * SKIN + CLR_T      # STS3032 / SCS0009 on the 12.1 mm face [calc]
TN20 = 10.0e-3 + 2 * SKIN + CLR_T     # N20 on its 10 mm face [calc]

OPT = {
 "O1 quad thin bus-servo knuckles": dict(n=4, rot=2, stance=3, gait="crawl",
     segs=seglist(5, 0.040, 0.065, T32, ["STS3032"] * 4), root=["STS3215", "STS3215"], knuckle_axes=1),
 "O2 quad fat STS3215 knuckles": dict(n=4, rot=2, stance=3, gait="crawl",
     segs=seglist(3, 0.062, 0.075, T15, ["STS3215"] * 2), root=["STS3215", "STS3215"], knuckle_axes=1),
 "O3 hexapod 3+3 mixed": dict(n=6, rot=2, stance=3, gait="tripod",
     segs=seglist(4, 0.042, 0.055, T32, ["STS3032", "SCS0009", "SCS0009"]), root=["STS3215", "STS3215"], knuckle_axes=1, root_polar={"B": 75.0}),
 "O4 octopod 4+4 micro": dict(n=8, rot=2, stance=4, gait="wave4",
     segs=seglist(4, 0.038, 0.048, T32, ["STS3032", "SCS0009", "SCS0009"]), root=["STS3215", "STS3032"], knuckle_axes=1, root_polar={"B": 75.0}),
 "O5 quad self-locking worm N20": dict(n=4, rot=2, stance=3, gait="crawl",
     segs=seglist(5, 0.040, 0.065, TN20, ["N20worm"] * 4), root=["STS3215", "STS3215"], knuckle_axes=1),
 "O6 quad tapered hybrid": dict(n=4, rot=2, stance=3, gait="crawl",
     segs=[(0.058, 0.078, T15, "STS3215")] + seglist(4, 0.040, 0.065, T32, ["STS3032"] * 3),
     root=["STS3215", "STS3215"], knuckle_axes=1),
 "O7 quad 2-axis knee, fixed cant": dict(n=4, rot=2, stance=3, gait="crawl",
     segs=[(0.046, 0.065, T32, "STS3032+STS3032")] + seglist(4, 0.040, 0.065, T32, ["STS3032"] * 3),
     root=["STS3215"], knuckle_axes=2),
 "O8 tri single rotor": dict(n=3, rot=1, stance=3, gait="none",
     segs=seglist(5, 0.042, 0.075, T32, ["STS3032"] * 4), root=["STS3215", "STS3215"], knuckle_axes=1),
}
ROOT_FIT = 0.035      # kg printed root fitting + lock bolt hardware per arm [guessed]
L0 = 0.015            # m root hinge to first segment along the arm; hip servos sit inside the shell [guessed]
ROOT_POLAR = {"A": 60.0, "B": 90.0}     # deg from the bottom pole; A near the repo cap seam (63.8), B moved up to the equator so B arms can stow down to the pole [repo seams 63.8/86.6, B moved: design choice]
MAST_CLR = 25.0       # deg from the top pole kept free for the eye mast [guessed]
FOOT_D = 0.065        # m foot horizontal offset from the hip in stance [guessed design choice]
CLEAR = 0.020         # m sphere bottom clearance when standing [guessed]
CG_F = 1.3            # worst foot load factor from CG shift during a step [guessed]
SHIFT = 0.030         # m body sway available for a quadruped crawl [guessed]
INC = math.radians(16.0)   # blade incidence [repo rev6]


def motor_mass(mname):
    if mname is None: return 0.0
    return sum(MOT[m]["m"] for m in mname.split("+"))

def motor_cost(mname):
    if mname is None: return 0.0
    return sum(MOT[m]["usd"] for m in mname.split("+"))

def seg_mass(s, c, t, mname):
    skin_area = 2 * c * s + 2 * s * t + c * t          # plan faces, two sides, one end wall [calc]
    frame = skin_area * SKIN * PETG * (1 + RIB_F)
    return frame + motor_mass(mname) + HW_KN + WIRE

def evaluate(name, o, cl):
    ROOT_POLAR = dict(globals()["ROOT_POLAR"]); ROOT_POLAR.update(o.get("root_polar", {}))
    segs = o["segs"]
    L = sum(s for s, _, _, _ in segs)
    m_segs = [seg_mass(*sg) for sg in segs]
    m_root = ROOT_FIT + sum(MOT[m]["m"] for m in o["root"])
    m_arm = sum(m_segs) + m_root
    M = (CORE_RAW + o["n"] * m_arm) * MARGIN
    T = M * G
    # roots: half the arms on A (cap, stow UP across band into the upper body), half on B (band, stow DOWN to the pole)
    nA = o["n"] // o["rot"] if o["rot"] == 2 else 0
    nB = o["n"] - nA
    cmax = max(c for _, c, _, _ in segs)
    # stow arcs [calc]: A from its root at 60 deg (bottom polar) up to the mast keep-out; B from 85 deg down to the
    # pole convergence angle phi = asin(n c / (2 pi R)) where n slots of width c meet
    phi_top = max(MAST_CLR, math.degrees(math.asin(min(1, nA * cmax / (2 * math.pi * RS))))) if nA else MAST_CLR
    arcA = RS * math.radians(180 - phi_top - ROOT_POLAR["A"])
    phi_bot = math.degrees(math.asin(min(1, nB * cmax / (2 * math.pi * RS))))
    arcB = RS * math.radians(ROOT_POLAR["B"] - phi_bot)
    need = L + L0
    stowA, stowB = need <= arcA, need <= arcB
    if o["rot"] == 1:
        stowA = True
    rr = {"A": RS * math.sin(math.radians(ROOT_POLAR["A"])), "B": RS * math.sin(math.radians(ROOT_POLAR["B"]))}
    res_rot = {}
    groups = [("A", nA), ("B", nB)] if o["rot"] == 2 else [("B", nB)]
    for g, nb in groups:
        r0 = rr[g] + L0
        R = r0 + L
        c_mean = sum(c * s for s, c, _, _ in segs) / L
        Tr = T / o["rot"]
        om = math.sqrt(Tr / (0.5 * RHO * cl * nb * c_mean * (R ** 3 - r0 ** 3) / 3))
        # centrifugal pull at the first knuckle (root pin) and g at the outermost motor [calc]
        r_c, F_cf, g_out, I_ch = r0, 0.0, 0.0, 0.0
        for (s, c, t, mn), ms in zip(segs, m_segs):
            rc = r_c + s / 2
            F_cf += ms * om ** 2 * rc
            if mn: g_out = om ** 2 * rc / G
            I_ch += ms * (c ** 2 - t ** 2) / 12
            r_c += s
        # propeller (tennis racket) moment about the feathering axis, at 16 deg [calc]
        M_prop = om ** 2 * I_ch * math.sin(INC) * math.cos(INC)
        # flap moment at the first knuckle from lift if held straight, and natural coning there [calc]
        rk = r0 + segs[0][0]
        Tb = Tr / nb
        k = Tb / ((R ** 3 - r0 ** 3) / 3)      # lift per length = k r^2
        n_int = 200
        Ml, Mc = 0.0, 0.0
        for i in range(n_int):
            r = rk + (R - rk) * (i + 0.5) / n_int; dr = (R - rk) / n_int
            Ml += k * r ** 2 * (r - rk) * dr
        r_c = r0
        for (s, c, t, mn), ms in zip(segs, m_segs):
            rc = r_c + s / 2
            if rc > rk: Mc += ms * om ** 2 * rc * (rc - rk)
            r_c += s
        res_rot[g] = dict(nb=nb, r_root=round(r0, 4), R_tip=round(R, 4), rpm=round(om * 60 / 2 / math.pi),
                          tip_ms=round(om * R, 1), sigma=round(nb * c_mean * L / (math.pi * R ** 2), 3),
                          F_cf_root_N=round(F_cf), g_outer_motor=round(g_out), M_prop_Nm=round(M_prop, 2),
                          flap_M_knuckle1_Nm=round(Ml, 2), coning_deg=round(math.degrees(math.atan(Ml / Mc)), 1) if Mc else None,
                          omega=om)
    Rs = [v["R_tip"] for v in res_rot.values()]
    A_full = math.pi * sum(r ** 2 for r in Rs) / len(Rs)
    A_ann = A_full - math.pi * RS ** 2
    k_cx = 1.28 if o["rot"] == 2 else 1.0
    # thrust-weighted t/c (thrust per length ~ r^2), so a thick root segment costs little [calc]
    rA0 = rr["A"] + L0; num = den = 0.0; rc0 = rA0
    for s, c, t, _ in segs:
        w = (rc0 + s) ** 3 - rc0 ** 3; num += w * t / c; den += w; rc0 += s
    tc = num / den
    fm = fm_of(tc)
    def hover(A):
        Pi = T ** 1.5 / math.sqrt(2 * RHO * A)
        Ps = Pi * k_cx / fm
        Pb = Ps / ETA + P_FIX
        return Pi, Ps, Pb, E_WH / Pb * 60
    Pi, Ps, Pb, minutes = hover(A_full)
    _, _, Pb_a, min_a = hover(A_ann)
    Q = {g: round(Ps / o["rot"] / v["omega"], 2) for g, v in res_rot.items()}
    for v in res_rot.values(): v.pop("omega")
    # leg statics [calc]
    F = T / o["stance"] * CG_F
    hip = F * FOOT_D
    knee = F * 0.4 * FOOT_D          # foot 26 mm off the knee line during the stride [guessed]
    knee_best = F * 0.010            # foot under the knee, 10 mm error [guessed]
    roll = 0.25 * F * (RS + CLEAR - RS * math.cos(math.radians(ROOT_POLAR["A"])))
    hA = RS + CLEAR - RS * math.cos(math.radians(ROOT_POLAR["A"]))
    hB = RS + CLEAR - RS * math.cos(math.radians(ROOT_POLAR["B"]))
    reach_need = {"A": 1.1 * math.hypot(FOOT_D, hA), "B": 1.1 * math.hypot(FOOT_D, hB)}   # 10 % for knee bend [guessed]
    reach_ok = {g: round((L - v) * 1e3) for g, v in reach_need.items()}   # margin mm, negative = too short
    rf = rr["A"] + FOOT_D
    margin = {"crawl": SHIFT, "tripod": rf * math.cos(math.radians(60)), "wave4": rf * math.cos(math.radians(45)), "none": 0.0}[o["gait"]]
    k1 = segs[0][3]
    k1_stall = sum(MOT[m]["stall"] for m in k1.split("+")) if k1 else 0
    if o["knuckle_axes"] == 2: k1_stall = MOT["STS3032"]["stall"]
    distal = [sg[3] for sg in segs[1:] if sg[3]]
    d_stall = min(MOT[m.split("+")[0]]["stall"] for m in distal) if distal else 0
    dist_t = F * 0.15 * FOOT_D
    n_kn = sum(1 for sg in segs if sg[3])
    n_mot_arm = len(o["root"]) + sum(len(sg[3].split("+")) for sg in segs if sg[3])
    cost_arm = sum(MOT[m]["usd"] for m in o["root"]) + sum(motor_cost(sg[3]) for sg in segs) + 1.0 * len(segs) * 2
    return dict(
        name=name, arms=o["n"], rotors=o["rot"], segments=len(segs), seg_len_mm=[round(s * 1e3) for s, _, _, _ in segs],
        chord_mm=[round(c * 1e3) for _, c, _, _ in segs], thick_mm=[round(t * 1e3, 1) for _, _, t, _ in segs],
        knuckle_motors=[sg[3] for sg in segs if sg[3]], root_motors=o["root"],
        L_mm=round(L * 1e3), stow_arc_A_mm=round(arcA * 1e3), stow_arc_B_mm=round(arcB * 1e3), stows=(stowA and stowB),
        seg_mass_g=[round(m * 1e3, 1) for m in m_segs], arm_mass_g=round(m_arm * 1e3), per_joint_g=round(m_arm * 1e3 / n_mot_arm, 1),
        motors_per_arm=n_mot_arm, motors_total=n_mot_arm * o["n"], M_kg=round(M, 3), T_N=round(T, 1),
        A_full_m2=round(A_full, 4), A_annulus_m2=round(A_ann, 4), t_over_c=round(tc, 3), FM=fm, k=k_cx,
        P_ideal_W=round(Pi), P_shaft_W=round(Ps), P_bus_W=round(Pb), hover_min=round(minutes, 2), hover_min_annulus=round(min_a, 2),
        Q_per_rotor_Nm=Q, rotors_detail=res_rot,
        leg=dict(F_foot_N=round(F, 1), hip_pitch_Nm=round(hip, 2), hip_pitch_x_stall=round(hip / MOT[o["root"][0]]["stall"], 2),
                 hip_roll_Nm=round(roll, 2), hip_roll_x_stall=round(roll / MOT[o["root"][-1]]["stall"], 2) if len(o["root"]) > 1 else None,
                 knee_Nm=round(knee, 2), knee_best_Nm=round(knee_best, 2), knee_x_stall=round(knee / k1_stall, 2) if k1_stall else None,
                 distal_Nm=round(dist_t, 2), distal_x_stall=round(dist_t / d_stall, 2) if d_stall else None,
                 reach_margin_mm=reach_ok, stow_margin_mm=dict(A=round((arcA - need) * 1e3), B=round((arcB - need) * 1e3)), stability_margin_mm=round(margin * 1e3), dof_per_leg=n_mot_arm),
        cost_motors_usd_total=round(cost_arm * o["n"]),
    )

if __name__ == "__main__":
    cl = calibrate()
    assert abs(cl - CL_EFF) < 0.02, cl
    out = {"CL_calibrated": round(cl, 3), "options": []}
    for n, o in OPT.items():
        out["options"].append(evaluate(n, o, cl))
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "arm_form_sweep.json"), "w") as f:
        json.dump(out, f, indent=1)
    print("Cl calibrated on rev6 A:", round(cl, 3))
    for r in out["options"]:
        print("\n==", r["name"])
        for k in ["L_mm", "seg_len_mm", "chord_mm", "thick_mm", "stow_arc_A_mm", "stow_arc_B_mm", "stows", "seg_mass_g", "arm_mass_g",
                  "per_joint_g", "motors_per_arm", "motors_total", "M_kg", "A_full_m2", "A_annulus_m2", "t_over_c", "FM",
                  "P_ideal_W", "P_shaft_W", "P_bus_W", "hover_min", "hover_min_annulus", "Q_per_rotor_Nm", "cost_motors_usd_total"]:
            print(f"  {k}: {r[k]}")
        for g, v in r["rotors_detail"].items(): print("  rotor", g, v)
        print("  leg", r["leg"])
