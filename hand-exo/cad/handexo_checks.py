"""Checks for the Pointer Half-Gauntlet CAD (second version, after an independent review).
python3 handexo_checks.py -> handexo_checks.json and a printed table.
Tags: (calc) from the CAD or a formula, (looked up) datasheet, (est.) estimate.
Rules this file follows: a soft part (pad, strap, TPU petal) may overlap SKIN only, never another printed part; no hard-coded loads;
sweeps couple the bit stroke to the finger angle; module slide-off is sampled every 0.5 mm."""
import os, json, itertools
import numpy as np
import trimesh
from scipy.spatial import cKDTree
import handexo_cad as C

HERE = os.path.dirname(os.path.abspath(__file__))
R = {}
TOL = 2.0          # mm^3
HANDN = ("forearm", "hand_back", "hand_index", "hand_middle", "hand_ring", "hand_little", "hand_thumb")
SOFT = ("pad1", "pad2", "pad3", "pad4", "palm_strap", "wrist_strap", "thumb_saddle", "petal_r", "petal_l", "petal_p", "tip_pad", "end_wall")
FINGER_GROUP_STROKE = 27.2
FLEX_EXTEND_AT = 60.0            # finger angle (deg) at which the bit is fully stowed; 0 deg = fully extended


def coupled_s(flex):
    """bit stroke from finger angle: 27.2 mm at 0 deg and below, 0 at 60 deg and above (tendon over-travel spring takes the rest)"""
    return float(np.clip(FINGER_GROUP_STROKE * (1.0 - flex / FLEX_EXTEND_AT), 0.0, FINGER_GROUP_STROKE))


def ov(a, b):
    ba, bb = a.bounding_box(), b.bounding_box()
    if any(ba[i] > bb[i + 3] or bb[i] > ba[i + 3] for i in range(3)):
        return 0.0
    return float((a ^ b).volume())


def surf(m, n=40000, seed=1):
    me = m.to_mesh()
    tm = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)
    pts, fi = trimesh.sample.sample_surface(tm, n, seed=seed)
    return pts, tm.face_normals[fi], float(tm.area)


def main():
    A = C.assembly(0.0, "driver")
    names = list(A)

    # ---- 1 interference at rest.  Soft parts may overlap skin only.
    hits = []
    for n1, n2 in itertools.combinations(names, 2):
        if n1 in HANDN and n2 in HANDN:
            continue
        v = ov(A[n1][0], A[n2][0])
        if v > TOL:
            hits.append((n1, n2, round(v, 1)))
    allowed = [h for h in hits if (h[0] in SOFT and h[1] in HANDN) or (h[1] in SOFT and h[0] in HANDN)]
    pogo = [h for h in hits if "hw_pogo" in h[:2]]                         # pogo bodies seat in blind holes in the splint floor
    hard = [h for h in hits if h not in allowed and h not in pogo]
    R["interference_rest_hard"] = hard
    R["interference_rest_soft_vs_skin_only"] = allowed
    R["interference_rest_pogo_seating"] = pogo
    print("hard overlaps at rest:", hard)
    print("soft part vs skin (modelled rigid, compresses):", allowed)

    # ---- 2 flexion sweep -20..90 deg with the bit stroke COUPLED to the angle (s = 27.2 at 0 deg, 0 at 60 deg)
    flex_hits = {}
    for ang in list(range(-20, 0, 10)) + list(range(0, 91, 10)):
        B = C.assembly(coupled_s(ang), "driver")
        fixed = [n for n, (m, g, k) in B.items() if g != "finger"]
        movers = [n for n, (m, g, k) in B.items() if g == "finger" and n != "hand_index"]
        for n in movers:
            m = C.rot_y(B[n][0], ang)
            for f in fixed:
                v = ov(m, B[f][0])
                if v > TOL and not (n in SOFT and f in HANDN) and "hw_pogo" not in (n, f):
                    flex_hits.setdefault(f"{n} x {f}", []).append((ang, round(v, 1)))
    R["flex_sweep_hits"] = flex_hits
    print("flexion sweep -20..90 deg, bit coupled (hits):", {k: (v[0][0], v[-1][0]) for k, v in flex_hits.items()})
    R["tendon_over_travel"] = dict(stroke_at_60deg_mm=round(2 * 13.0 * np.radians(60), 1), stroke_wanted_to_90deg_mm=round(2 * 13.0 * np.radians(90), 1),
                                   note="beyond 60 deg the tendon over-travel spring (0.3 N/mm, refine C2) takes up 13.6 mm; not modelled")

    # ---- 3 bit stroke, reach, engagement
    bs, t = C.P["bit"], C.P["tube"]
    tip_ext = bs["stowed"] + bs["stroke"]
    rod_back = tip_ext - 28.0 - C.ROD_LEN
    R["bit"] = dict(tip_extended_x=round(tip_ext, 1), past_fingertip_mm=round(tip_ext - C.FT, 1), limit_mm=20.0,
                    hex_engagement_extended_mm=round(t["x1"] - rod_back, 1), stowed_gap_rod_to_coupler_mm=round((bs["stowed"] - 28.0 - C.ROD_LEN) - (t["x0"] + 5.2), 2),
                    collar_gap_to_tube_mm=0.2, axis_above_finger_centreline_mm=t["z"], axis_above_fingertip_top_mm=round(t["z"] - C.HAND["fing_hz"][0], 1))
    print("bit:", R["bit"])

    # ---- 4 module slide-off forward, every 0.5 mm, no exemptions.  The collar peg vs shuttle pocket jaw is reported separately.
    mod_names = ("mod_shell", "mod_lid", "mod_motor", "mod_motor_shaft", "mod_coupler", "mod_hextube", "mod_rod", "mod_bit")
    others = ("splint", "dorsal_plate", "armour_cover", "tendon_shuttle", "hinge_arm", "lockout_servo", "end_wall", "tip_pad", "petal_r", "petal_l", "petal_p")
    slide_hits = {}
    jaw = []
    for d in np.arange(0.0, 100.5, 0.5):
        for n in mod_names:
            m = A[n][0].translate((float(d), 0, 0))
            for o in others:
                v = ov(m, A[o][0])
                if v > TOL:
                    (jaw if (n == "mod_bit" and o == "tendon_shuttle") else slide_hits.setdefault(f"{n} x {o}", [])).append((float(d), round(v, 1)))
    R["module_slide_hits_every_0p5mm"] = {k: (v[0][0], v[-1][0]) for k, v in slide_hits.items()}
    R["peg_vs_shuttle_jaw"] = dict(d_range_mm=[jaw[0][0], jaw[-1][0]] if jaw else None, max_overlap_mm3=max([j[1] for j in jaw]) if jaw else 0,
                                   meaning="the peg D3 must push past the pocket's 1.3 mm front wall: designed as a TPU snap jaw, force not yet sized")
    print("module slide-off (+x, 0.5 mm steps) hits:", R["module_slide_hits_every_0p5mm"], "| peg-vs-jaw:", R["peg_vs_shuttle_jaw"])
    # rearward: blocked (the plate), by design stop
    back = 0
    for d in np.arange(0.0, 30.5, 0.5):
        m = A["mod_shell"][0].translate((-float(d), 0, 0))
        if any(ov(m, A[o][0]) > TOL for o in ("dorsal_plate", "lockout_servo", "armour_cover")):
            back = float(d); break
    R["module_rearward_free_travel_mm"] = back

    # ---- 5 dovetail: lateral and vertical shifts of the module vs the splint
    d = C.P["dove"]
    ms = A["mod_shell"][0]; sp = A["splint"][0]
    ty = {dy: round(ov(ms.translate((0, dy, 0)), sp), 1) for dy in (-0.14, -0.10, 0.10, 0.14, 0.20, 0.30)}
    tz = {dz: round(ov(ms.translate((0, 0, dz)), sp), 1) for dz in (-0.25, 0.1, 0.2, 0.4, 0.6, 1.0)}
    # slot/rail side gap along z
    gaps = []
    for z in np.linspace(12.8, 15.5, 5):
        hs = d["w_root"] / 2 + (d["w_top"] - d["w_root"]) / 2 * (15.5 - z) / d["h"] + d["clr"] / 2
        hr = d["w_root"] / 2 + (d["w_top"] - d["w_root"]) / 2 * (15.5 - z) / d["h"]
        gaps.append(round(float(hs - hr), 2))
    R["dovetail"] = dict(side_gap_per_side_mm_along_height=[float(g) for g in gaps], lateral_shift_overlap_mm3=ty, vertical_shift_overlap_mm3=tz,
                         reading="negative dz overlaps because the module face sits on the spine top (the seat plane); sideways shifts under 0.15 mm are free; lifting 0.3 mm and more must overlap (the undercut retains the module)")
    print("dovetail:", R["dovetail"])

    # ---- 6 hand fit (seeded samples)
    fing = cKDTree(surf(A["hand_index"][0], 60000)[0])
    fit = {}
    pts = surf(A["splint"][0], 60000)[0]
    dd, _ = fing.query(pts); fit["splint"] = round(float(dd.min()), 2)
    pc = pts[pts[:, 0] > 74]; dd, _ = fing.query(pc); fit["cup_region_x>74"] = round(float(dd.min()), 2)
    ha = surf(A["hinge_arm"][0], 20000)[0]; dd, _ = fing.query(ha); fit["hinge_arm"] = round(float(dd.min()), 2)
    mid = cKDTree(surf(A["hand_middle"][0], 40000)[0]); dd, _ = mid.query(pts); fit["splint_to_middle_finger"] = round(float(dd.min()), 2)
    back_t = cKDTree(surf(A["hand_back"][0], 60000)[0]); dd, _ = back_t.query(surf(A["dorsal_plate"][0], 40000)[0]); fit["plate_to_back_of_hand"] = round(float(dd.min()), 2)
    R["fit_min_distance_mm"] = fit
    print("min distance shell->skin (mm):", fit)

    # ---- 7 support: how much of each board footprint sits on solid plate
    pl = A["dorsal_plate"][0]
    sup = {}
    for n in ("hw_xiao", "hw_boost", "hw_drv"):
        b = A[n][0].bounding_box()
        foot = C.box(b[0], b[3], b[1], b[4], C.P["plate"]["z0"] - 1, C.P["plate"]["z0"] + 5)
        slab = C.box(b[0], b[3], b[1], b[4], C.P["plate"]["z0"], C.P["plate"]["z0"] + C.P["plate"]["t"])
        sup[n] = round(float((pl ^ slab).volume() / slab.volume() * 100), 0)
    R["board_support_percent_on_plate"] = sup
    print("board footprint on solid plate %:", sup)

    # ---- 8 mass.  thin walls print solid, so report fill 1.0 (conservative) and 0.6
    dens = dict(PETG=1.27, TPU=1.21, EVA=0.25)
    printed = dict(dorsal_plate="PETG", armour_cover="PETG", wrist_pod="PETG", wrist_pod_lid="PETG", hinge_arm="PETG", splint="PETG", mod_shell="PETG", mod_lid="PETG",
                   tendon_shuttle="PETG", thumb_saddle="TPU", end_wall="TPU", tip_pad="TPU", petal_r="TPU", petal_l="TPU", petal_p="TPU",
                   pad1="EVA", pad2="EVA", pad3="EVA", pad4="EVA", palm_strap="TPU")
    bought = dict(cell=8.28, mod_motor=9.5, wrap_servo=2.2, lockout_servo=2.2, hw_xiao=3.0, hw_boost=1.6, hw_drv=1.3, fsr=0.5, mod_hextube=1.5, mod_coupler=0.4,
                  mod_rod=1.0, mod_bit=2.0, hinge_pin=1.0, wrist_strap_velcro=6.0, buckle=3.0, wiring=3.0, pogo=1.0)
    fin = ["splint", "end_wall", "tip_pad", "petal_r", "petal_l", "petal_p", "hinge_arm", "tendon_shuttle", "mod_shell", "mod_lid"]
    finb = ("mod_motor", "wrap_servo", "fsr", "mod_hextube", "mod_coupler", "mod_rod", "mod_bit", "hinge_pin", "pogo")
    out = {}
    for fill in (1.0, 0.6):
        P_g = {n: round(float(A[n][0].volume()) / 1000.0 * dens[mat] * (fill if mat == "PETG" else (0.9 if mat == "TPU" else 1.0)), 2) for n, mat in printed.items()}
        out[f"fill_{fill}"] = dict(on_finger=round(sum(P_g[n] for n in fin) + sum(bought[n] for n in finb), 1), total=round(sum(P_g.values()) + sum(bought.values()), 1),
                                   plate=P_g["dorsal_plate"], armour=P_g["armour_cover"], pod=P_g["wrist_pod"])
    R["mass_g"] = out; R["mass_g"]["study_values"] = dict(on_finger=57.3, total=129)
    print("mass:", out)

    # ---- 9 loads.  Torque = from the motor cap; one push value (30 N) used everywhere, 90 N shown separately as a design overload
    cap_I = 1.1; kt = 0.157; T = kt * (cap_I - 0.1)
    push = 30.0; overload = 90.0
    # twist path: the only rigid path is the hinge pin axis (y direction): force F_h = T / y_hinge at the radial side, reacted by the two pad rows
    y_h = 0.5 * (C.P["hinge"]["y_arm"][0] + C.P["hinge"]["y_arm"][1]) + 0.0
    pads = [A[f"pad{i}"][0] for i in range(1, 5)]
    near = [p for p in pads if p.bounding_box()[1] > -20]; far = [p for p in pads if p.bounding_box()[1] < -20]
    y_n = np.mean([(p.bounding_box()[1] + p.bounding_box()[4]) / 2 for p in near]); y_f = np.mean([(p.bounding_box()[1] + p.bounding_box()[4]) / 2 for p in far])
    area_n = sum((p.bounding_box()[3] - p.bounding_box()[0]) * (p.bounding_box()[4] - p.bounding_box()[1]) for p in near)
    F_h = T / (y_h / 1000.0)
    # equilibrium (forces in z, moments about the x axis through the finger axis): F_h + F_n + F_f = 0 ; y_h F_h + y_n F_n + y_f F_f = 0
    Mx = np.array([[1.0, 1.0], [y_n, y_f]]); rhs = np.array([-F_h, -y_h * F_h])
    F_n, F_f = np.linalg.solve(Mx, rhs)
    R["twist_path"] = dict(T_Nm=round(T, 3), hinge_lever_mm=round(y_h, 1), hinge_force_N=round(F_h, 1), near_row_force_N=round(float(F_n), 1), far_row_force_N=round(float(F_f), 1),
                           near_row_area_mm2=round(area_n, 0), near_row_pressure_kPa=round(abs(F_n) / area_n * 1000, 2), limit_kPa=8.0,
                           far_row_note="opposite sign to the near row: for one torque direction the far row is in TENSION, carried only by the palm strap (not yet linked to the plate in CAD)")
    # dovetail flank: twist couple across the rail width, flank bearing area from CAD (rail length x flank height)
    rail_len = C.P["mod"]["x1"] - C.P["mod"]["x0"] - 2.0
    flank_h = C.P["dove"]["h"] - 0.3
    w = C.P["dove"]["w_top"]
    F_d = T / (w / 1000.0)
    R["dovetail_twist"] = dict(flank_force_N=round(F_d, 1), flank_area_mm2=round(rail_len * flank_h, 0), bearing_MPa=round(F_d / (rail_len * flank_h), 3), printed_allow_MPa=15.0)
    # hex drive
    af = C.P["tube"]["od_af"] - 2 * C.P["tube"]["wall"]
    Aenc = 0.866 * (af + C.P["tube"]["wall"]) ** 2
    tau = T * 1000.0 / (2 * Aenc * C.P["tube"]["wall"])
    eng = R["bit"]["hex_engagement_extended_mm"]
    flat_w = 3.95 / np.sqrt(3.0)
    F_flat = T / (2.0 * 1.98e-3 * 3.0 / 3.0) / 3.0                  # three loaded flats, lever ~ af/2
    R["hex_drive"] = dict(tube_shear_MPa=round(tau, 1), brass_allow_MPa=100.0, flat_bearing_MPa=round(F_flat / (flat_w * eng), 2), engagement_extended_mm=eng,
                          path="motor shaft D3 -> D-to-hex coupler (set screw) -> hex tube -> hex rod/bit; coupler bearing on the D flat not yet sized")
    # push path: fingertip cap contact patch from the CAD
    ptsP, nrm, area_tot = surf(A["tip_pad"][0], 200000)
    fing_tree = cKDTree(surf(A["hand_index"][0], 200000)[0])
    dtip, _ = fing_tree.query(ptsP)
    sel = (dtip < 0.45) & (nrm[:, 0] < -0.15)
    contact_area = float(sel.mean()) * area_tot
    proj = contact_area * float(np.abs(nrm[sel, 0]).mean()) if sel.any() else 0.0
    hw, hz = C.HAND["fing_hw"][0], C.HAND["fing_hz"][0]
    A_cross = np.pi * hw * hz
    R["push_path"] = dict(push_N=push, fingertip_cross_section_mm2=round(A_cross, 0), cap_projected_contact_mm2=round(proj, 0),
                          pressure_kPa_at_cap_contact=round(push / max(proj, 1e-6) * 1000, 0), pressure_kPa_full_cross_section=round(push / A_cross * 1000, 0), limit_kPa=200.0,
                          note="the cap sits 0.3 mm off the skin; contact area grows with finger compression, so this is the unloaded patch")
    # pitch couple from the 22.5 mm bit offset
    arm = C.P["tube"]["z"]
    R["push_pitch_couple"] = dict(push_N=push, bit_axis_height_mm=arm, couple_Nm=round(push * arm / 1000.0, 3), tip_force_for_flexors_N=round(push * arm / C.FT, 1),
                                  index_flexion_force_N=110.7, fraction_of_flexion_force_pct=round(push * arm / C.FT / 110.7 * 100, 1))
    # shuttle peg pocket and pawl face
    peg_d, peg_len = 3.0, 2.5
    R["peg_pocket"] = dict(bearing_MPa_at_30N=round(push / (peg_d * peg_len), 1), bearing_MPa_at_90N_overload=round(overload / (peg_d * peg_len), 1), printed_allow_MPa=15.0)
    a_p = 2.2 * 6.0
    R["pawl_nominal"] = dict(face_area_mm2=a_p, bearing_MPa_at_30N=round(push / a_p, 2), bearing_MPa_at_90N_overload=round(overload / a_p, 2), printed_allow_MPa=15.0,
                             note="pawl solid not modelled yet; nominal face only")
    # hinge pin: from T, not a typed number (shank D3 in double shear, force = hinge force)
    R["hinge"] = dict(pin_d_mm=3.0, force_N=round(F_h, 1), pin_shear_MPa=round(F_h / (2 * np.pi * 1.5 ** 2), 2), allow_MPa=150.0,
                      open="arm-to-splint screws, M3 nut capture and the passive 10 mm slider are not modelled yet")
    print("loads:", json.dumps({k: R[k] for k in ("twist_path", "dovetail_twist", "hex_drive", "push_path", "push_pitch_couple", "peg_pocket", "pawl_nominal", "hinge")}, default=float))

    # ---- 10 electrical
    cell_V = 3.7; eff = 0.85; V_m = 6.0
    I_cell = cap_I * V_m / (cell_V * eff)
    R["electrical"] = dict(motor_I_A=cap_I, cell_I_A=round(I_cell, 2), cell_C_rate=round(I_cell / 0.3, 1), cell_max_C=30, pogo_I_A=cap_I, pogo_rating_A=2.0, pogo_drop_mV=round(cap_I * 0.050 * 1000, 0),
                           protection_board_trip_A="about 3 A for a single 8205A pair: replace with a 6 A board (refine review F3)")
    print("electrical:", R["electrical"])

    # ---- 11 print bed and thin walls
    bb = {}; over = []
    for n in printed:
        b = A[n][0].bounding_box(); dims = sorted([b[3] - b[0], b[4] - b[1], b[5] - b[2]])
        bb[n] = [round(float(v), 1) for v in dims]
        if dims[2] > 250 or dims[1] > 220 or dims[0] > 220: over.append(n)
    R["print_bbox_sorted_mm"] = bb; R["over_220_bed"] = over
    print("parts over the 220 mm bed:", over)

    # ---- 12 other modules: slide and sweep (coarse), laser internal overlap is intended (diode sits in its body)
    for kind in ("laser", "tester"):
        B = C.assembly(0.0, kind)
        mn = [n for n in B if n.startswith(kind)]
        hh = []
        for d_ in np.arange(0.0, 100.5, 2.0):
            for n in mn:
                m = B[n][0].translate((float(d_), 0, 0))
                for o in ("splint", "dorsal_plate", "armour_cover", "tendon_shuttle", "hinge_arm", "lockout_servo"):
                    if ov(m, B[o][0]) > TOL: hh.append((float(d_), n, o))
        R[f"{kind}_module_slide_hits"] = hh[:5]
        print(kind, "module slide hits:", hh[:3])
    json.dump(R, open(os.path.join(HERE, "handexo_checks.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
