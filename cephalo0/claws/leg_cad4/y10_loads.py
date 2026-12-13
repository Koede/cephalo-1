"""leg_cad4 y10: loads and masses for the round-2 parts.  [calc] arithmetic on the leg_cad3 x10 torques (claw weight included); [assumed] steel 450 MPa yield, aluminium 6061 allowables, PETG 19 / 44 MPa (repo review), contact lengths as noted."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
from y0_lib import *
X10 = json.load(open(f"{ROOT4}/../leg_cad3/results/x10_corrections.json")); X4 = json.load(open(f"{ROOT4}/../leg_cad3/results/x4_stance_mass.json"))
RP_ = 6.35 / (2 * math.sin(math.radians(20.0)))
geo = dict(GEO_NEW, a_c=FINAL["a_c"]); ly = layers(FINAL["WC"], FINAL["tc"])
out = {}
# ---------------- 1 wrist key and keyway
wk = {}
for lab in ("4legs", "3legs"):
    M = X10["statics_4kg_mu0p4"][lab]["with_claw_weight"]["wrist_Nm"]; L = KEY_Z1 - KEY_Z0
    r = {}
    for Lc in (3.0, 4.0, 6.0):                      # contact length at each end of the key bar (the bar and groove are not perfectly rigid; bearing at the ends)
        arm = L - Lc; F = M * 1000 / arm; A_b = Lc * KEY_H
        r[f"Lc{Lc}"] = dict(face_force_N=F, avg_bearing_MPa=F / A_b, peak_bearing_MPa_x2=2 * F / A_b, SF_peak_vs_19=19 / (2 * F / A_b), SF_peak_vs_44=44 / (2 * F / A_b))
    F4 = M * 1000 / (L - 4.0); Mb = F4 * (KEY_H / 2); S = (KEY_KL := (KEY_Z1 - KEY_Z0)) * KEY_W ** 2 / 6      # root bending of the key bar (aluminium), load at mid height
    r["key_bar_root_bending_MPa"] = Mb / S; r["key_bar_shear_MPa"] = F4 / (KEY_W * 4.0)
    wk[lab] = dict(wrist_Nm=M, **r)
out["wrist_key"] = wk
out["wrist_key_note"] = "bar 4 x 6 x 19.5 mm aluminium [assumed 6061] in a 4.2 mm wide open-top keyway 6.3 mm deep in the PETG wall; wall ligament to the outer lune face 3.8 mm in t (2.7 mm normal); torque = couple on the two end faces; the older 3-dowel PETG hole gave 35 to 69 MPa peak."
# ---------------- 2 screw-adjusted pads
RP = RP_
pads = {}
for lab in ("4legs", "3legs"):
    M = X10["statics_4kg_mu0p4"][lab]["with_claw_weight"]["wrist_Nm"]; dT = M * 1000 / RP; row = {}
    for st, (C, d_) in {"stage1": (92.0, 3.22), "stage2": (53.9, 2.47)}.items():
        for T0 in (0.0, 20.0):
            T = dT + T0; F = 2 * T * d_ / math.hypot(C / 2, d_); row[f"{st}_T0_{int(T0)}N"] = dict(strand_tension_N=T, pad_force_N=F, pad_pressure_MPa_6x4p7=F / (6.0 * 4.7))
    pads[lab] = row
out["pad_loads"] = pads
out["pad_note"] = "pad at the free-new deflection (3.22 / 2.47 mm), taut strand carries delta T = wrist moment / pitch radius plus an assumed assembly tension T0 on both strands; the pad holds the strand shape (screw adjusted, no spring).  Orientation slop with zero residual slack: roller-to-tooth clearance only, about 0.15 mm / 9.28 mm = 0.9 deg per stage [assumed clearance], not 5.6 / 10.6 deg; it grows with chain stretch until the pads are re-set (screw range 7 mm, one service per 0.26 percent stretch)."
# ---------------- 3 elbow stud, cage
el = {}
for lab in ("4legs", "3legs"):
    M = X10["statics_4kg_mu0p4"][lab]["with_claw_weight"]["wrist_Nm"]; dT = M * 1000 / RP; Fc = dT + 40.0            # each chain pulls the spool with tight + slack strands = dT + 2 T0, T0 = 20 N [assumed as x6]
    k1 = kin(1.0, geo, DP_NEW); E, P0, A = k1["E"], k1["P0"], k1["A"]
    u1 = (P0 - E) / np.linalg.norm(P0 - E); u2 = (A - E) / np.linalg.norm(A - E); Fv = Fc * (u1 + u2); Fres = float(np.linalg.norm(Fv))
    a_ = 0.5 * (ly["stage2"][0] + ly["stage1"][1]) - ly["horn"][1]; Lspan = (c := ly["stage1"][1] + 0.3 + 2.0) - ly["horn"][1]          # load point from the horn face; bush centre at the cage plate mid
    b_ = Lspan - a_; Msup = Fres * a_ * b_ / Lspan; sig = 32 * Msup / (math.pi * 4.0 ** 3); R_plate = Fres * a_ / Lspan; R_root = Fres * b_ / Lspan
    el[lab] = dict(chain_force_each_N=Fc, resultant_on_spool_N=Fres, load_point_from_horn_face_mm=a_, span_mm=Lspan, stud_bending_MPa_simply_supported=sig, stud_SF_vs_450=450 / sig, cage_plate_reaction_N=R_plate, bush_bearing_MPa_4x4=R_plate / 16.0, horn_root_reaction_N=R_root,
                   post_lateral_each_N=R_plate / 2, post_bending_MPa_guided=32 * (R_plate / 2 * (CAGE_T[1] + ly["stage1"][1] + 6.6) / 2) / (math.pi * (2 * POST_R) ** 3))
out["elbow_stud_cage"] = el
out["elbow_note"] = "stud Ø4 steel fixed in the S2 horn (rotates with link 2), spool on a bush around it, free end in a bush in the cage plate; the plate is held by two Ø4 steel posts from the link-1 plate.  The S2 shaft screw and spline are NOT modelled: the stud must be the horn screw's replacement (a custom stepped hub).  The root reaction (about 70 N) loads the STS3215 output shaft sideways (no limit in the repo)."
# ---------------- 4 masses from the solids
k = kin(1.0, geo, DP_NEW); sol = build4(k, DP_NEW, geo, ly, dict(s1=(3.22, 3.22), s2=(2.47, 2.47)), 0.0, dict(which=("shoulder", "elbow")))
V = {n: vol(m) for n, (m, g) in sol.items()}; g = lambda n, rho: V[n] * rho / 1000.0
mass = dict(sprocket_W_alu=g("sprocket_W", 2.70), spool_E_alu=g("spool_E", 2.70), sprocket_S_alu=g("sprocket_S", 2.70), lug_alu=g("lug_S", 2.70), wrist_pin_steel=g("wrist_pin", 7.85), elbow_stud_steel=g("elbow_stud", 7.85),
            cage_posts_steel=g("cage_post_205", 7.85) + g("cage_post_245", 7.85), cage_plate_alu=g("cage_plate", 2.70), pads_posts_petg_est=1.6, adjust_screws_inserts_est=1.5, lock_bracket_elbow_petg=g("lock_bracket_elbow", 1.27), lock_rib_shoulder_petg=g("lock_rib_shoulder", 1.27))
old_x4 = X4["parts_g"]
mass["chain_g"] = old_x4["chain_g"]
mass["chain_drive_per_leg_g"] = mass["chain_g"] + mass["sprocket_W_alu"] + mass["spool_E_alu"] + mass["sprocket_S_alu"] + mass["lug_alu"] + mass["wrist_pin_steel"] + mass["elbow_stud_steel"] + mass["cage_posts_steel"] + mass["cage_plate_alu"] + mass["pads_posts_petg_est"] + mass["adjust_screws_inserts_est"]
mass["earlier_leg_cad3_chain_drive_per_leg_g"] = X4["chain_drive_system_per_leg_g"]
mass["extra_for_lock_brackets_g"] = mass["lock_bracket_elbow_petg"] + mass["lock_rib_shoulder_petg"]
out["mass_g"] = mass
save4("y10_loads", out); print(json.dumps(out, indent=0)[:5500])
