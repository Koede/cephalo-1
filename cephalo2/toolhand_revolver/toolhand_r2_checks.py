"""R2-lite tool hand (3 spin motors, central lead-screw feed): CAD checks (2026-12-11).  Same method as rev 1 (toolhand_revolver_checks.py):
  1. static overlaps of every part pair at park (meshing gears and shafts in bores are the only allowed contacts)
  2. cylinder turn sweep -144..+144 deg, arm parked under the wheel
  3. feed sweep 0..STROKE for every chamber at station 0 (arm pushing the flange), and the arm's travel from park to the flange at each index
  4. barrel spin sweep with a tool in the barrel
  5. key clearances, mass and centre of mass, reach, tip height
python3 toolhand_r2_checks.py -> toolhand_r2_checks.json
"""
import os, sys, json, math, itertools
import numpy as np
import manifold3d as mf
import toolhand_r2_cad as C
from toolhand_revolver_checks import bb_hit, ov, group, rest, gap, centroid

HERE = os.path.dirname(os.path.abspath(__file__))
P = C.P
TOL = 0.01
NM = len(C.MOTOR_ANG)
ALLOWED = {frozenset(p) for p in [
    ("worm", "hw_motor_sel"), ("worm", "hw_brg_worm"), ("worm", "cylinder"),
    ("feed_screw", "feed_idler_0"), ("feed_idler_0", "feed_idler_1"), ("feed_idler_1", "feed_gear_b"), ("feed_gear_b", "hw_motor_feed"),
    ("feed_idler_0", "hw_pin_idler_0"), ("feed_idler_1", "hw_pin_idler_1"), ("feed_screw", "hw_brg_screw_top"),
] + [(f"pinion_{i}", f"hw_motor_spin_{i}") for i in range(NM)] + [(f"hw_brg_pinion_{i}", f"hw_motor_spin_{i}") for i in range(NM)]}


def pair_overlaps(asm, moving=None):
    hits = []; names = list(asm)
    for i, j in itertools.combinations(range(len(names)), 2):
        a, b = names[i], names[j]; ga, gb = asm[a][1], asm[b][1]
        if ga == gb and ga != "fixed":
            continue
        if moving is not None and not (ga in moving or gb in moving):
            continue
        if frozenset((a, b)) in ALLOWED:
            continue
        v = ov(asm[a][0], asm[b][0])
        if v > TOL:
            hits.append((a, b, round(v, 3)))
    return hits


def sweep_hits(asm, gs, skip=()):
    mv = group(asm, gs); out = []
    for n, (m, g) in rest(asm, gs, skip).items():
        if any(frozenset((n, x)) in ALLOWED for x in [k for k, v in asm.items() if v[1] in gs]):
            continue
        v = ov(mv, m)
        if v > TOL:
            out.append((n, round(v, 3)))
    return out


def mass_props(asm, table):
    mass = {r["part"]: r["mass_g"] for r in table}
    tot, mom = 0.0, np.zeros(3)
    for n, (m, g) in asm.items():
        if n.startswith("cart"):
            k = int(n[4:]); mm = mass["cartridge%d" % k] + C.TOOLS[k][1]
        else:
            mm = mass.get(n, 0.0)
        if mm <= 0 or m.volume() <= 0:
            continue
        tot += mm; mom += mm * centroid(m)
    extra = sum(r["mass_g"] for r in table if r["part"].startswith(("magnets", "hall", "12 V", "wiring", "fasteners")))
    mom += extra * np.array([0.0, 0.0, 20.0]); tot += extra
    return tot, mom / tot


KG = 0.0980665
NM = len(C.MOTOR_ANG)
FEED = 75                                                         # feed motor: Pololu N20 75:1 with encoder (1.0 kg cm: the 4.4 mm nut's tilt friction needed more torque than the 30:1)
SPIN = 75                                                         # spin motors: Pololu 12 V HPCB N20 75:1 (pololu.com/product/3040/specs: 450 rpm, 1.0 kg cm, 0.75 A, 26 mm)
N20 = {30: (1100, 0.39), 75: (450, 1.0), 100: (330, 1.3), 150: (220, 1.8)}      # ratio -> (no-load rpm, stall kg cm), Pololu 12 V HPCB
R_WIRE = 12.0 / 0.75                                              # ohm from the 0.75 A stall current at 12 V


def lewis(F, b, m, Y):
    return F / (b * m * Y)


def loads(m_g, com):
    g = 9.81; res = {}
    Ts = lambda r: N20[r][1] * KG                                  # N m
    # --- selector: worm on the wheel under the cylinder
    lam = math.degrees(math.atan(math.pi * 1.0 / (math.pi * P["worm_pd"])))
    for mu in (0.05, 0.1, 0.125, 0.2):
        rho = math.degrees(math.atan(mu)); e = math.tan(math.radians(lam)) / math.tan(math.radians(lam + rho))
        eb = math.tan(math.radians(lam - rho)) / math.tan(math.radians(lam)) if lam > rho else 0.0
        res["selector: worm mu %.3f: forward efficiency, backdrive efficiency (0 = self-locks, needs lead angle < atan(mu))" % mu] = [round(e, 2), round(eb, 2)]
    eta = math.tan(math.radians(lam)) / math.tan(math.radians(lam + math.degrees(math.atan(0.2))))
    T_wheel = Ts(30) * 15 * eta
    r_w = P["wheel_z"] * P["wheel_m"] / 2
    res["selector: worm lead angle (deg), efficiency at mu 0.2, self-locks only when mu > tan(lead) = %.3f (a lubricated or polished worm may backdrive: needs the home magnet/hall check or a detent)" % math.tan(math.radians(lam))] = [round(lam, 1), round(eta, 2), 0.2 > math.tan(math.radians(lam))]
    res["selector: wheel torque at motor stall (N m); needed for the cylinder (est. 0.02)"] = [round(T_wheel, 3), 0.02]
    res["selector: worm axial thrust at motor stall (N), carried by the collar on the gearbox face / 683ZZ"] = round(T_wheel / (r_w / 1000), 1)
    res["selector: wheel tooth stress at motor stall, z15 m1 b5, Y 0.222 (MPa)"] = round(lewis(T_wheel / (r_w / 1000), P["wheel_t"], 1.0, 0.222), 1)
    res["selector: gearbox torque at stall / 20 kg mm limit"] = round(Ts(30) / (20e-3 * g), 2)
    # worm across the five wheel slits: the worm face (6 mm) and the slit (3.8 mm) leave at least 2.2 mm of face engaged when a slit is centred on the worm (mid-turn); the wheel is modelled as a tip ring, no teeth
    b_min = 10.0 - 2 * max(0.0, 5.0 - (r_w * math.radians(36.0) - P["cyl_slit_w"] / 2))      # worm 10 long, slits 36 deg either side of the worm at the worst index
    res["selector: wheel torque path: worm engagement with a slit centred on the worm: engaged face %.1f of 10 mm (min), tooth stress at stall / at the 40 %% current limit / at the 0.02 N m the cylinder needs (MPa, allowed 30)" % b_min] = [round(lewis(T_wheel / (r_w / 1000), b_min, 1.0, 0.222), 1), round(lewis(0.4 * T_wheel / (r_w / 1000), b_min, 1.0, 0.222), 1), round(lewis(0.02 / (r_w / 1000), b_min, 1.0, 0.222), 1)]
    r_s = (P["sleeve_r"][0] + P["sleeve_r"][1]) / 2; w_s = 2 * math.pi * r_s / P["n"] - P["cyl_slit_w"]; t_s = P["sleeve_r"][1] - P["sleeve_r"][0]; L_s = P["z_cyl0"] + P["web_t"] - (P["wheel_zc"] + P["wheel_t"] / 2)
    Z_s = t_s * w_s ** 2 / 6; F_s = T_wheel / (P["n"] * r_s / 1000.0) * 1000.0 / 1000.0
    res["selector: sleeve strips between wheel and first web (%d strips %.1f wide x %.1f thick x %.1f long): bending at motor stall / at the 40 %% current limit / at 0.02 N m (MPa, allowed 30)" % (P["n"], w_s, t_s, L_s)] = [round(F_s * L_s / Z_s, 1), round(0.4 * F_s * L_s / Z_s, 1), round(0.02 / T_wheel * F_s * L_s / Z_s, 1)]
    res["selector: MANDATORY software current limit 40 %% of stall (%.2f A): the strips and the partial teeth at a slit are sized for it, not for stall" % (0.4 * 0.75)] = True
    res["selector: turn 144 deg time (s), motor at 85 % of no-load, +0.10 s ramp"] = round(144.0 / (0.85 * N20[30][0] / 15 * 6) + 0.10, 2)
    try:
        _gc_ = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "toolhand_r2_gearcheck.json")))
        _fb = [v for k, v in _gc_.items() if k.startswith("worm-wheel free turn")][0]; bl_deg = abs(_fb["1"]) + abs(_fb["-1"])
    except Exception:
        bl_deg = math.degrees(0.3 / r_w)
    res["selector: worm-wheel backlash (free turn of the real teeth, toolhand_r2_gearcheck.py; est. 0.3 mm if the file is missing) -> chamber position error, total (deg / mm at the ring)"] = [round(bl_deg, 2), round(math.radians(bl_deg) * C.E, 2)]
    res["selector: allowed chamber angle error to the bulkhead bore (bore - cartridge radial play at ring radius %.2f) (deg)" % C.E] = round(math.degrees((P["bulk_bore_r"] - P["cart_r"]) / C.E), 1)
    res["selector: backlash margin (allowed - backlash)/allowed with the one-sided approach, resin; tolerances (wheel pitch +-0.29 at the ring, chamber +-0.15, play, sleeve) are NOT included: see the tolerance notes"] = round((math.degrees((P["bulk_bore_r"] - P["cart_r"]) / C.E) - bl_deg) / math.degrees((P["bulk_bore_r"] - P["cart_r"]) / C.E), 2)
    # --- feed: N20 75:1 (encoder) -> printed spur train z10-z10-z10-z12 (screw turns 1.2x the motor) -> 2 mm lead printed screw, nut arm
    lead = P["screw_lead"]; d_m = 2 * P["screw_r"] - 0.5; lam_f = math.atan(lead / (math.pi * d_m)); ratio_f = P["gB_z"] / P["gA_z"]; eta_gt = 0.97 ** 3
    eta_s = lambda mu: math.tan(lam_f) / math.tan(lam_f + math.atan(mu))
    T_screw = Ts(FEED) / ratio_f * eta_gt
    MU_C, R_C = 0.2, 4.0                                              # thrust collar: gear A and the screw foot ride on the plate pocket floor (printed on printed, mu 0.2, mean contact radius 4 mm)
    k_thread = lead / (2 * math.pi * eta_s(0.25)) / 1000.0          # N m of screw torque per N of thrust, thread only
    k_collar = MU_C * R_C / 1000.0                                  # N m per N, collar
    A_ARM = (P["arm_head_r0"] + P["arm_r1"]) / 2; MU_T = 0.25                  # the push is 11 mm off the screw axis: the nut is tilted and rubs at both ends
    k_tilt = 2 * MU_T * (A_ARM / P["nut_L"]) * P["screw_r"] / 1000.0           # N m of screw torque per N of push
    F_stall = T_screw / (k_thread + k_collar + k_tilt)
    v0 = N20[FEED][0] / 60 * ratio_f * lead
    arm_travel = C.ARM_TOP0 + C.STROKE - C.ARM_PARK_TOP
    res["feed: arm travel park -> fully fed (mm)"] = round(arm_travel, 1)
    res["feed: screw lead angle (deg), self-locks when mu > tan(lead) = %.3f; efficiency at mu 0.15 / 0.25 / 0.35" % math.tan(lam_f)] = [round(math.degrees(lam_f), 1), [round(eta_s(m), 2) for m in (0.15, 0.25, 0.35)]]
    res["feed: self-locking at mu 0.15 / 0.25 / 0.35 (printed pair, dry; a lubricated pair may backdrive)"] = [0.15 > math.tan(lam_f), 0.25 > math.tan(lam_f), 0.35 > math.tan(lam_f)]
    res["feed: thrust at motor stall, thread mu 0.25 + collar mu 0.2 at r 4 mm + nut tilt friction mu 0.25 (N); thread alone would give"] = [round(F_stall, 1), round(2 * math.pi * eta_s(0.25) * T_screw / (lead / 1000.0), 1)]
    # screw column: compression between the floor (gear A) and the nut, pinned-pinned Euler on the 3.0 mm core, E 2 / 3 / 5 GPa (vertically printed PA-CF screw, E is a guess until a coupon is pulled)
    L_c = (C.ARM_TOP0 + C.STROKE - P["nut_L"]) - P["gear_z1"]; I_c = math.pi / 64 * (2 * (P["screw_r"] - 0.5)) ** 4
    F_cr = [round(math.pi ** 2 * E_ * 1e3 * I_c / L_c ** 2, 1) for E_ in (2.0, 3.0, 5.0)]
    res["feed: screw buckling at full stroke (free length %.0f mm, 4.0 mm core): Euler load for E 2 / 3 / 5 GPa (N); the current limit must stay below the first" % L_c] = F_cr
    res["feed: no-load screw speed (mm/s); stroke time at 85 % of it (s)"] = [round(v0, 1), round(arm_travel / (0.85 * v0), 2)]
    F_need = 8.0 + 2.0                                              # 8 N seat push + ~2 N sliding friction of the arm in its slots
    res["feed: advance under the 8 N push + 2 N friction: share of stall thrust, motor current (A), heat (W), heat / continuous guideline (x)"] = [round(F_need / F_stall, 2), round(F_need / F_stall * 0.75, 2), round((F_need / F_stall * 0.75) ** 2 * R_WIRE, 2), round((F_need / F_stall) ** 2 / 0.25 ** 2, 2)]
    res["feed: hold current at the 8 N push: 0 only if the pair self-locks with the collar dry (mu 0.25 > %.3f); vibration can still walk it, so hold a small current or count encoder steps (A)" % math.tan(lam_f)] = 0.0 if 0.25 > math.tan(lam_f) else round(8 / F_stall * 0.75, 2)
    Zs = P["arm_w"] * P["arm_t"] ** 2 / 6; Lv = (P["arm_head_r0"] + P["arm_r1"]) / 2 - P["nut_r"]
    res["feed: arm root bending at 8 N / at the current limit 15 N / at motor stall (MPa); allowed 30"] = [round(8 * Lv / Zs, 1), round(15 * Lv / Zs, 1), round(F_stall * Lv / Zs, 1)]
    F_lim = 12.5                                                    # the z10 tooth sets it (30 MPa at 12.5 N; the screw would allow 44 N); the 10 N advance is 80 % of it: thin
    res["feed: MANDATORY current limit: thrust cap %.1f N (the z10 feed tooth sets it, lowest Euler load %.1f N; the 10 N advance is 80 %% of the cap: thin) = %.0f %% of stall = %.2f A; arm root bending there (MPa, allowed 30)" % (F_lim, F_cr[0], 100 * F_lim / F_stall, 0.75 * F_lim / F_stall)] = round(F_lim * Lv / Zs, 1)
    res["feed: gear tooth stress z10 m1 b2.0 Y 0.2 at motor stall / at the thrust cap (MPa, allowed 30): the cap is what protects the train"] = [round(lewis(Ts(FEED) / (P["gA_z"] * P["g1_m"] / 2 / 1000), P["g1_b"], P["g1_m"], 0.2), 1), round(lewis(Ts(FEED) * F_lim / F_stall / (P["gA_z"] * P["g1_m"] / 2 / 1000), P["g1_b"], P["g1_m"], 0.2), 1)]
    res["feed: screw thread shear at stall, 3.6 turns of a 2-start 1 mm pitch thread (nut 7.2 long), depth 0.5 (MPa)"] = round(F_stall / (math.pi * d_m * P["nut_L"] * 0.5), 2)
    res["feed: gearbox torque at stall / 20 kg mm limit"] = round(Ts(FEED) / (20e-3 * g), 2)
    # --- spin: five N20 75:1, z12 -> z40 m0.8
    ratio = P["ring_z"] / P["pin_z"]; eta_g = 0.85; eta_pk = 0.95
    pin_r = C.PIN_PD / 2 / 1000; ring_r = C.RING_PD / 2 / 1000
    T_barrel_stall = NM * Ts(SPIN) * ratio * eta_pk                  # peak (stall) torque with the high efficiency 0.95 (design twist for the coupler)
    T_stall85 = NM * Ts(SPIN) * ratio * eta_g                         # eta 0.85: used for speed, current and heat so that the three rows agree
    F_t = Ts(SPIN) / pin_r
    res["spin: barrel stall torque, %d N20 at eta 0.95 (N m) / coupler design twist 1.9 (eta 0.85 gives %.2f)" % (NM, NM * Ts(SPIN) * ratio * eta_g)] = [round(T_barrel_stall, 2), 1.9]
    res["spin: no-load barrel speed (rpm)"] = round(N20[SPIN][0] / ratio, 1)
    for nm, T, rpm in (("drill 0.15 N m", 0.15, 100), ("screw 0.30 N m", 0.30, 60), ("seat 1.00 N m", 1.00, 40)):
        w = N20[SPIN][0] / ratio * max(0.0, 1 - T / T_stall85)
        Tm = T / (NM * ratio * eta_g); share = Tm / Ts(SPIN); I = share * 0.75 + 0.065
        res["spin %s: speed (rpm, wanted %d), meets the wanted speed, motor torque share of stall, current each (A), heat each (W), heat / continuous guideline (x)" % (nm, rpm)] = [round(w, 1), rpm, bool(w >= rpm), round(share, 2), round(I, 2), round(I ** 2 * R_WIRE, 2), round(I ** 2 / (0.25 * 0.75) ** 2, 1)]
    res["spin: pinion z12 m0.8 b6 tooth stress at one N20 stall, Y 0.2 (MPa) / ring z40 Y 0.36"] = [round(lewis(F_t, P["g_b"], P["g_m"], 0.2), 1), round(lewis(F_t, P["g_b"], P["g_m"], 0.36), 1)]
    res["spin: tangential force on a pinion at stall (N); shaft bending, simply supported 9 mm, load 5 mm from the gearbox face (MPa)"] = [round(F_t, 1), round(math.hypot(F_t, F_t * math.tan(math.radians(20))) * 5.0 * 4.0 / 9.0 / (math.pi * 3.0 ** 3 / 32), 1)]
    res["spin: pinion D-flat bearing at stall, flat 2 x 6 mm (MPa)"] = round(Ts(SPIN) * 1000 / 1.2 / 12.0, 1)
    res["spin: gearbox torque at the seat move / 20 kg mm limit, with %d / %d / %d pinions carrying the load" % (NM, NM - 1, NM - 2)] = [round(1.0 / (n * ratio * eta_g) / (20e-3 * g), 2) for n in (NM, NM - 1, NM - 2)]
    res["spin: gearbox torque at barrel stall / 20 kg mm limit (equal sharing)"] = round(Ts(SPIN) / (20e-3 * g), 2)
    res["printed allowable used (MPa)"] = 30.0
    # --- pull-back: the arm only pushes; two 3 x 1.5 N52 magnets (arm head, cartridge flange, opposite poles) bring the cartridge home
    gap_m = P["arm_gap"] + 0.2                                       # arm face 0.2 + both magnets recessed 0.1
    F_contact = 3.5                                                   # est. N52 3 x 1.5 pair, face to face (supplier curves for small discs: about 2 N to steel, about 3.5 N magnet to magnet)
    F_gap = F_contact * math.exp(-gap_m / 0.45)                       # est. decay with air gap (about 2.5 N at 0.2 mm, 1.8 N at 0.4 mm)
    res["pull-back: magnet pair force, face to face / at the %.1f mm gap of the ready position (N, est.)" % gap_m] = [F_contact, round(F_gap, 1)]
    res["pull-back: needed to slide a cartridge home: friction of the 0.3 mm play in the chamber and barrel ribs, about 0.3 x 1 N side load (N, est.); margin (x)"] = [0.3, round(F_gap / 0.3, 1)]
    res["pull-back: magnet pocket wall under the flange pocket (mm) / flange rear face bore wall (mm)"] = [round(P["flange_L"] - P["pm_h"] - 0.1, 2), round(P["pm_off"] - P["pm_d"] / 2 - 0.05 - P["rear_bore"], 2)]
    # --- lightened parts
    r_t = (P["sp_bore"] + 9.8) / 2; t_t = 9.8 - P["sp_bore"]
    res["lightening: spindle tube (wall %.1f mm, mean r %.1f) shear at spin stall / bending from 5 N at the tip (MPa)" % (t_t, r_t)] = [round(T_barrel_stall * 1e3 / (2 * math.pi * r_t ** 2 * t_t), 2), round(5.0 * (C.Z_SP0 + P["cart_L"] + max(t[2] for t in C.TOOLS) - C.Z_FRONT) * 9.8 / (math.pi / 64 * (19.6 ** 4 - (2 * P["sp_bore"]) ** 4)), 2)]
    res["lightening: ring gear web (2 mm at r 10.2..13.2) shear at spin stall (MPa)"] = round(T_barrel_stall * 1e3 / (2 * math.pi * 11.7 ** 2 * 2.0), 2)
    # --- barrel, cartridge (as rev 1 formulas at the 1.0 N m seat and the 1.52 N m stall)
    T_pk = T_barrel_stall * 1e3
    r_rib = P["sp_bore"] - P["rib_h"] / 2; F_rib = T_pk / r_rib / 2
    res["barrel ribs: shear / bearing at the R2 spin stall (MPa)"] = [round(F_rib / (P["rib_w"] * P["cart_L"]), 2), round(F_rib / (P["rib_h"] * P["cart_L"] * 0.8), 2)]
    res["hex shank bearing in the cartridge at the R2 spin stall, corner contact arm 1.86 mm (MPa)"] = round(T_pk / (6 * 1.86) / (P["hex_depth"] * 0.8 * 1.0), 2)
    # --- electrical
    stall = (NM + 2) * 0.75
    res["12 V pin: all %d N20 stalled (A) / rating 5.2 A" % (NM + 2)] = [round(stall, 2), 5.2]
    res["12 V pin: all spin motors stalled + feed and selector idle (A)"] = round(NM * 0.75 + 0.13, 2)
    res["12 V pin: typical screw-driving (%d spin motors at 20 %% + feed idle, screw self-locks + selector idle) (A)" % NM] = round(NM * (0.2 * 0.75 + 0.065) + 0.13, 2)
    # --- coupler
    tip_z = C.Z_SP0 + P["cart_L"] + max(t[2] for t in C.TOOLS)
    res["coupler: moment, arm flat, hand weight (N m)"] = round(m_g * 1e-3 * g * (com[2] + 8.1) * 1e-3, 3)
    res["coupler: moment from 5 N side load at the tip (N m)"] = round(5.0 * (tip_z + 8.1) * 1e-3, 2)
    res["coupler: twist at R2 spin stall (N m) / design twist 1.9"] = [round(T_barrel_stall, 2), round(T_barrel_stall / 1.9, 2)]
    # --- bearings: 5 N side load at the tip on the two 6704s
    zr, zf = C.Z_SP0 + 2.0, C.Z_FRONT + 2.0
    Mf = 5.0 * (tip_z - zf); Rr = Mf / (zf - zr); Rf = 5.0 + Rr
    res["barrel bearing loads from 5 N at the tip, rear / front (N)"] = [round(Rr, 1), round(Rf, 1)]
    zm = (C.Z_RGEAR[0] + C.Z_RGEAR[1]) / 2
    for nm, Tq in (("one-motor-stall pinions (all at stall)", Ts(SPIN)), ("1.0 N m seat move", 1.0 / (NM * ratio * eta_g))):
        Ft = Tq / pin_r; Fr = Ft * math.tan(math.radians(20)); fx = fy = 0.0
        for a in C.MOTOR_ANG:                                    # pinion at azimuth a pushes the ring: tangential (CCW) + radial (inward) components
            ar = math.radians(a); tx, ty = -math.sin(ar), math.cos(ar); rx, ry = -math.cos(ar), -math.sin(ar)
            fx += Ft * tx + Fr * rx; fy += Ft * ty + Fr * ry
        Fn = math.hypot(fx, fy); Rr2 = Fn * (C.Z_FRONT + 2.0 - zm) / (C.Z_FRONT - C.Z_SP0); Rf2 = Fn - Rr2
        res["barrel bearing loads from the gear forces (%d pinions at %s deg), %s: net force (N), rear, front bearing (N)" % (NM, "/".join("%g" % a for a in C.MOTOR_ANG), nm)] = [round(Fn, 1), round(Rr2, 1), round(Rf2, 1)]
    # unequal sharing: the equal case sums to zero by symmetry, so the check that matters is one pinion working harder than the others
    Ft = Ts(SPIN) / pin_r; Fr = Ft * math.tan(math.radians(20))
    for shares in ((1.0, 0.8, 0.8), (1.0, 1.0, 0.5), (1.0, 0.0, 0.0)):
        fx = fy = 0.0
        for a, sh in zip(C.MOTOR_ANG, shares):
            ar = math.radians(a)
            fx += sh * (Ft * -math.sin(ar) + Fr * -math.cos(ar)); fy += sh * (Ft * math.cos(ar) + Fr * -math.sin(ar))
        Fn = math.hypot(fx, fy); Rr2 = Fn * (C.Z_FRONT + 2.0 - zm) / (C.Z_FRONT - C.Z_SP0)
        res["barrel bearing loads, pinion shares %s at stall: net force (N), rear, front bearing (N); the 6704 is rated far above" % (shares,)] = [round(Fn, 1), round(Rr2, 1), round(Fn - Rr2, 1)]
    res["home stop: lower rail %.1f mm under the flange; magnet pair force at that gap (N, est.) vs the 0.3 N chamber friction" % P["rail_lo_gap"]] = [round(F_contact * math.exp(-(P["rail_lo_gap"] + 0.2) / 0.45), 1)]
    return res


def main():
    res = {}
    park = C.assembly(arm=C.ARM_PARK_TOP)
    res["1 static overlaps at park (mm3)"] = pair_overlaps(park)
    res["1b static overlaps with the arm at the stored flange (ready to push) (mm3)"] = pair_overlaps(C.assembly())
    hits = {}
    for phi in np.arange(-144.0, 144.01, 3.0):
        h = sweep_hits(C.assembly(phi=float(phi), arm=C.ARM_PARK_TOP), {"cylinder"} | {"cart%d" % k for k in range(P["n"])})
        if h:
            hits[float(phi)] = h
    res["2 cylinder turn sweep -144..144 deg: hits"] = hits
    feed = {}
    for sel in range(P["n"]):
        for s_ in np.arange(0.0, C.STROKE + 0.01, 1.0):
            h = [x for x in sweep_hits(C.assembly(sel=sel, s=float(s_)), {"carriage", "cart%d" % sel}) if x[0] != "cart%d" % sel]
            if h:
                feed.setdefault(sel, []).append((float(s_), h))
    res["3 feed sweep 0..%g mm, each chamber: hits" % C.STROKE] = feed
    trav = {}
    for sel in range(P["n"]):
        for z in np.arange(C.ARM_PARK_TOP, C.ARM_TOP0 + 0.01, 0.5):
            h = sweep_hits(C.assembly(sel=sel, s=0.0, arm=float(z)), {"carriage"})
            if h:
                trav.setdefault(sel, []).append((float(z), h))
    res["3b arm travel from park (top %.1f) up to the flange (%.1f), cylinder stopped at each index: hits" % (C.ARM_PARK_TOP, C.ARM_TOP0)] = trav
    # angular tolerance: cylinder turned off the index by +-th while the arm is anywhere on its travel (park -> full stroke); largest th without contact
    tol = {}
    for sgn in (1, -1):
        for th in np.arange(0.25, 6.01, 0.25):
            bad = False
            for z in (C.ARM_PARK_TOP, 9.0, 12.0, C.ARM_TOP0, 30.0, 50.0, 70.0, C.ARM_TOP0 + C.STROKE):
                asm = C.assembly(phi=float(sgn * th), arm=float(z))
                if ov(asm["cylinder"][0], asm["carriage"][0]) > TOL:
                    bad = True; break
            if bad:
                tol[sgn] = round(float(th) - 0.25, 2); break
        else:
            tol[sgn] = 6.0
    res["3c chamber angle error the arm slits tolerate, + / - side (deg); the bulkhead bore tolerates 2.4"] = tol
    drag = {}
    for phi in np.arange(-144.0, 144.01, 6.0):                         # every cartridge dropped onto the lower rail (the magnet dragged it down), cylinder turning with the arm parked
        asm = C.assembly(phi=float(phi), arm=C.ARM_PARK_TOP)
        for k in range(P["n"]):
            asm["cart%d" % k] = (asm["cart%d" % k][0].translate([0, 0, -P["rail_lo_gap"]]), asm["cart%d" % k][1])
        h = sweep_hits(asm, {"cylinder"} | {"cart%d" % k for k in range(P["n"])})
        if h:
            drag[float(phi)] = h
    res["2b cylinder turn sweep with every cartridge dropped %.1f mm onto the lower rail (home stop): hits" % P["rail_lo_gap"]] = drag
    spin = {}
    for sel in range(P["n"]):
        for a_ in np.arange(0.0, 360.0, 10.0):
            h = sweep_hits(C.assembly(sel=sel, s=C.STROKE, spin=float(a_)), {"barrel", "cart%d" % sel}, skip=("hw_brg_barrel_rear", "hw_brg_barrel_front"))
            if h:
                spin.setdefault(sel, []).append((float(a_), h))
    res["4 barrel spin sweep, each tool in the barrel: hits"] = spin
    A = C.assembly(arm=C.ARM_PARK_TOP); D = C.assembly(s=C.STROKE)
    cyl = A["cylinder"][0]
    tails = mf.Manifold.batch_boolean([A["cart%d" % k][0] for k in range(1, 5)], mf.OpType.Add)
    G = {
        "stored neck to C-rail": gap(tails, A["rail"][0]),
        "stored flange to selector motor": gap(tails, A["hw_motor_sel"][0]),
        "stored flange to worm": gap(tails, A["worm"][0]),
        "stored cartridges to feed_base": gap(tails, A["feed_base"][0]),
        "cylinder to posts": min(gap(cyl, A["hw_post_%d" % i][0]) for i in range(3)),
        "cylinder wheel to rear plate": gap(cyl, A["rear_plate"][0]),
        "cylinder to feed_base (rotating sleeve vs stationary column)": gap(cyl, A["feed_base"][0]),
        "cylinder front face to bulkhead": gap(cyl - C.cyl(P["pin_r"] + 0.5, C.Z_CYL1 - 1, 130, (C.CX, 0)), A["bulkhead"][0]),
        "cylinder to selector motor": gap(cyl, A["hw_motor_sel"][0]),
        "cylinder to feed motor": gap(cyl, A["hw_motor_feed"][0]),
        "cylinder to parked arm": gap(cyl, A["carriage"][0]),
        "cylinder to feed screw": gap(cyl, A["feed_screw"][0]),
        "deployed flange to bulkhead bore (radial)": gap(D["cart0"][0], D["bulkhead"][0]),
        "parked arm to C-rail": gap(A["carriage"][0], A["rail"][0]),
        "parked arm to lower rail": gap(A["carriage"][0], A["rail_low"][0]),
        "screw in the nut, radial (nut bore r 2.62 on screw r 2.5)": gap(A["carriage"][0], A["feed_screw"][0]),
        "stored flanges to lower rail (the home-stop gap)": gap(tails, A["rail_low"][0]),
        "cylinder to lower rail": gap(cyl, A["rail_low"][0]),
        "parked arm to rear plate": gap(A["carriage"][0], A["rear_plate"][0]),
        "parked arm to feed_base thrust ring": gap(A["carriage"][0], A["feed_base"][0]),
        "parked arm to worm": gap(A["carriage"][0], A["worm"][0]),
        "deployed arm to bulkhead": gap(D["carriage"][0], D["bulkhead"][0]),
        "deployed arm to housing_top": gap(D["carriage"][0], D["housing_top"][0]),
        "deployed arm to housing": gap(D["carriage"][0], D["housing"][0]),
        "deployed arm to feed_base column": gap(D["carriage"][0], D["feed_base"][0]),
        "deployed arm to spindle rear face": gap(D["carriage"][0], D["spindle"][0]),
        "deployed arm to top bearing": gap(D["carriage"][0], D["hw_brg_screw_top"][0]),
        "deployed arm to cartridge flange (push gap, should be 0.2)": gap(D["carriage"][0], D["cart0"][0]),
        "screw to column wall": gap(A["feed_screw"][0], A["feed_base"][0]),
        "ring gear to housing tubes": gap(A["spindle"][0], A["housing"][0]),
        "ring gear to housing_top plate": gap(A["spindle"][0], A["housing_top"][0]),
        "pinion to housing_top": min(gap(A["pinion_%d" % i][0], A["housing_top"][0]) for i in range(NM)),
        "pinion to housing tube": min(gap(A["pinion_%d" % i][0], A["housing"][0]) for i in range(NM)),
        "feed motor to ring gear": gap(A["hw_motor_feed"][0], A["spindle"][0]),
        "feed motor to spin motors": min(gap(A["hw_motor_feed"][0], A["hw_motor_spin_%d" % i][0]) for i in range(NM)),
        "feed motor to housing_top": gap(A["hw_motor_feed"][0], A["housing_top"][0]),
        "feed motor to housing": gap(A["hw_motor_feed"][0], A["housing"][0]),
        "feed motor to bulkhead": gap(A["hw_motor_feed"][0], A["bulkhead"][0]),
        "feed motor to selector motor": gap(A["hw_motor_feed"][0], A["hw_motor_sel"][0]),
        "feed motor to worm tower (rear plate)": gap(A["hw_motor_feed"][0], A["rear_plate"][0]),
        "selector motor to spin motors": min(gap(A["hw_motor_sel"][0], A["hw_motor_spin_%d" % i][0]) for i in range(NM)),
        "spin motors to rail": min(gap(A["hw_motor_spin_%d" % i][0], A["rail"][0]) for i in range(NM)),
        "deployed tool to housing_top": gap(D["cart0"][0], D["housing_top"][0]),
        "controller board to cylinder": gap(A["hw_mcu"][0], cyl),
    }
    res["5 min gaps (mm)"] = G
    res["5b worm crest to rear plate (mm)"] = gap(A["worm"][0], A["rear_plate"][0])
    res["5c printed parts that are more than one solid (must be empty)"] = {n: len(m.decompose()) for n, (m, g) in A.items() if not n.startswith(("hw_", "cart")) and len(m.decompose()) > 1 and n not in ("tool0", "tool1", "tool2", "tool3", "tool4", "rail_low")}      # rail_low is two arcs, each on its own post(s)
    # misalignment: the fed cartridge offset sideways (chamber angle error x 14.46 mm) through the bulkhead bore and the barrel
    mis = {}
    D = C.assembly(s=C.STROKE)
    for dy in (0.25, 0.5, 0.75, 1.0):
        bad = []
        for sgn in (1, -1):
            for s in (0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 40.0, 44.0, 45.0, 46.0, 47.0):
                Dm = C.assembly(sel=0, s=s) if s > 0 else C.assembly(sel=0, s=1e-3)
                cart = Dm["cart0"][0].translate([0, sgn * dy, 0])
                for nm in ("bulkhead", "spindle", "rail", "carriage"):
                    if nm == "carriage" and s == 0.0: continue
                    v = ov(cart, Dm[nm][0])
                    if v > TOL: bad.append((sgn * dy, s, nm, round(v, 2)))
        mis[dy] = len(bad)
    res["5d fed cartridge held rigidly offset sideways by dy (mm) through chamber, bulkhead bore and into the barrel lead-in cone (stroke 0..47 mm, cartridge tip 2 mm into the 3 mm cone) -> overlapping cases; 0.76 mm = 3 deg chamber error. Past the cone the 0.2 mm bore clearance relies on the cartridge sliding in its 0.3 mm chamber play, which a rigid offset cannot show"] = mis
    table = C.part_table()
    m0, c0 = mass_props(A, table); m1, c1 = mass_props(D, table)
    res["mass (g)"] = round(m0, 1)
    res["centre of mass, parked (x, y, z mm)"] = [round(v, 1) for v in c0]
    res["centre of mass, tool 0 out (x, y, z mm)"] = [round(v, 1) for v in c1]
    tip = C.Z_SP0 + P["cart_L"] + max(t[2] for t in C.TOOLS)
    rmax = 0.0; top = 0.0
    for asm in [C.assembly(phi=float(p)) for p in (0.0, 36.0)] + [D]:
        for n, (m, g) in asm.items():
            me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]
            rmax = max(rmax, float(np.hypot(V[:, 0], V[:, 1]).max()))
            if not n.startswith(("cart", "tool")):
                top = max(top, float(V[:, 2].max()))
    res["tool tip from the hand base (mm)"] = tip
    res["widest reach from the axis (mm)"] = round(rmax, 1)
    res["body top (mm, without tools)"] = round(top, 1)
    res["loads"] = loads(m0, c0)
    ok = not res["1 static overlaps at park (mm3)"] and not res["1b static overlaps with the arm at the stored flange (ready to push) (mm3)"] and not hits and not drag and not feed and not trav and not spin and not res["5c printed parts that are more than one solid (must be empty)"]
    res["all interference checks pass (static, sweeps, single solids; gear meshes, the worm across a wheel slit and printed fits are NOT checked: gears are tip cylinders)"] = ok
    res["3c and 5d are reported, not gated: 3c %s deg against 2.4 deg of bulkhead bore; 5d overlaps %s" % (tol, mis)] = True
    json.dump(res, open(os.path.join(HERE, "toolhand_r2_checks.json"), "w"), indent=1, default=str)
    summ = {k: ({kk: len(vv) for kk, vv in v.items()} if isinstance(v, dict) and k.startswith(("2 ", "2b", "3 ", "3b", "4 ")) else v) for k, v in res.items() if k != "loads"}
    summ["loads"] = res["loads"]
    print(json.dumps(summ, indent=1, default=str))


if __name__ == "__main__":
    main()
