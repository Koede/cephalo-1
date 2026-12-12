"""leg_cad3 x10: corrections after the independent physics check.  Plain arithmetic, no CAD.  [calc]
(1) statics with the claw weight subtracted and its moment about the wrist pin added (x4 ignored it: the 0.0 factor); (2) wrist loads at the FINAL a_c = 29 (x6 used 28) with the claw moment, plus the overturning peak bearing of an overhung dowel in PETG;
(3) lock pin forces at the real contact radii (pin tip r = 6.5 mm in a 10 mm rim); (4) endurance re-done with the corrected torques; (5) a few figures the check re-worded (width, tip angle sensitivity)."""
import json, math, os
RES = "/home/user/cephalo-1/cephalo0/claws/leg_cad3/results"; G = 9.81
X4 = json.load(open(f"{RES}/x4_stance_mass.json"))
P0, E, A = (128.0, 0.0), (216.8651760185943, -23.811352149431908), (226.22481279484185, -76.89249003678990)
a_c, FOOT_DZ = 29.0, 138.5                       # foot is 29 mm inboard of the wrist pin and 138.5 mm below it [CAD z_pin = -11.5]
rho = A[0] - a_c; Wc = X4["claw_mass_g"] if "claw_mass_g" in X4 else X4["parts_g"]["claw_shell_block_g"]; Wc = Wc / 1000 * G
cg_u = rho + math.hypot(*X4["claw_centroid_world_mm"][:2])
RP = 6.35 / (2 * math.sin(math.radians(20.0)))
def tq(Q, X, F): return ((X[0] - Q[0]) * F[1] - (X[1] - Q[1]) * F[0]) / 1000.0     # N m, force F (N) at point X (mm) about Q
out = dict(tags="[calc] arithmetic on the CAD stance and x4 masses", claw_weight_N=Wc, claw_cg_u_mm=cg_u, pitch_radius_mm=RP)
st = {}
for lab, Fv in (("4legs", G), ("3legs", 13.08)):
    rows = {}
    for tag, W in (("designer_no_claw_weight", 0.0), ("with_claw_weight", Wc)):
        best = dict(sh=0, el=0, wr=0)
        for s in (+1, -1):
            Fh = s * 0.4 * Fv; FA = (Fh, Fv - W)                          # force the claw puts on the wrist pin A
            foot = (rho, A[1] - FOOT_DZ)
            sh = tq(P0, A, FA); el = tq(E, A, FA)
            wr = tq(A, foot, (Fh, Fv)) + tq(A, (cg_u, A[1]), (0.0, -W))   # moment the chain must carry about A
            for k, v in (("sh", sh), ("el", el), ("wr", wr)): best[k] = max(best[k], abs(v))
        rows[tag] = dict(shoulder_Nm=best["sh"], elbow_Nm=best["el"], wrist_Nm=best["wr"], shoulder_over_0p98=best["sh"] / 0.98, shoulder_over_STS3250_1p63=best["sh"] / (4.9 / 3))
    st[lab] = rows
out["statics_4kg_mu0p4"] = st
out["statics_note"] = ("'designer_no_claw_weight' reproduces x4 (1.265 / 0.300 / 0.828). 'with_claw_weight' subtracts the claw weight (1.93 N, CG 41.5 mm outboard of the pin) from the wrist-pin force and adds its moment to the wrist. "
    "The skeptic also subtracted link, servo and chain weights and got shoulder 0.997 / 1.419 N m, elbow 0.281 / 0.381 N m (not reproduced here, differences of 0.08 N m).  The 3-leg case assumes equal foot loads, which a lifted leg does not give (CG on the support edge).  "
    "Friction maxima for the three joints do not occur at the same time (friction outward: shoulder max, friction inward: wrist max).")
# ---- wrist
wl = {}
for lab in ("4legs", "3legs"):
    M = st[lab]["with_claw_weight"]["wrist_Nm"]; Ft = M * 1000 / RP; pull = Ft + 40.0     # 40 N pre-tension [assumed in x6]
    r = {}
    for share, k in (("equal", 3.0), ("two_carry", 2.0)):
        F = M * 1000 / (k * 7.0) if share == "equal" else 1.5 * M * 1000 / (3 * 7.0)       # x6 used 1.5x the equal share for the two-carry case
        l, e, d = 4.0, 1.7, 2.0                                                            # blind depth, overhang (wall face to flange mid), dowel diameter
        avg = F / (d * l); peak = (F / d) * (4 / l + 6 * e / l ** 2)
        r[share] = dict(dowel_force_N=F, shear_MPa=F / (math.pi * d * d / 4), avg_bearing_MPa=avg, peak_bearing_mouth_MPa=peak, SF_peak_vs_19=19 / peak, SF_peak_vs_44=44 / peak, dowel_bending_MPa=F * e / (math.pi * d ** 3 / 32))
    wl[lab] = dict(wrist_moment_Nm=M, chain_tangential_N=Ft, pull_on_pin_N=pull, **r, link2_bore_bearing_MPa_4p2x3p0=pull / (4.2 * 3.0), chain_SF_vs_623N=623 / Ft)
out["wrist_loads_a29_with_claw_weight"] = wl
out["wrist_note"] = ("x6 loads were computed at a_c = 28 and without the claw moment (1.2 % and 9.7 % low).  The average bearing x6 reported (4.9 to 9.7 MPa) ignores that a 2 mm dowel overhung 1.7 mm from the wall face on a 4 mm blind hole presses on its hole mouth 6.55 times harder; "
    "against the 19 MPa PETG allowable the dowel hole does NOT hold (SF 0.4 to 0.5) and against the 44 MPa upper figure it only just does for four legs.  The hole depth is capped near 4 mm by the wedge wall (t <= u).  Needs a metal insert in the claw wall, a face-to-wall flange, or dowels moved out to where the wall is thicker.  "
    "The link-2 pin bearing uses the 4.2 mm bore (10 MPa), there is no bush in the CAD.")
# ---- lock
lk = {}
for lab in ("4legs", "3legs"):
    for tag, key in (("claw_weight_only", "with_claw_weight"),):
        ts, te = st[lab][key]["shoulder_Nm"], st[lab][key]["elbow_Nm"]
        lk[lab] = dict(shoulder_Nm=ts, elbow_Nm=te, **{f"shoulder_pin_N_at_r{r}": ts * 1000 / r for r in (10.0, 8.25, 6.5)}, **{f"elbow_pin_N_at_r{r}": te * 1000 / r for r in (10.0, 8.25, 6.5)},
                       shoulder_bearing_MPa_3x3p5_patch_at_r8p25=ts * 1000 / 8.25 / (3.0 * 3.5), pin_shear_MPa_shoulder_at_r8p25=ts * 1000 / 8.25 / (math.pi * 9 / 4))
out["lock_loads"] = lk
out["lock_note"] = "the pin tip engages at r = 6.5 mm in a 10 mm rim, so the contact centre is near r = 8.25 mm; use that column (r = 6.5 is the pessimistic end).  Cam servo force at a 3 mm cam arm with 0.23 N m = 77 N (repo-class figure, not a datasheet); a pin pulled under mu 0.3 x 127 N = 38 N residual load leaves 2x, at the repo 'continuous' 1/3 of that it does not (26 N)."
# ---- endurance
WH = 0.8 * 79.92; PB = 8.9934; I_st, I_nl, T_st = 2.7, 0.24, 2.94
A_ = lambda t: 12.0 * (I_nl + (I_st - I_nl) * t / T_st); B_ = lambda t: 12.0 * I_st * (t / T_st) ** 2
en = {}
for lab, key in (("designer_x4_torques", None), ("claw_weight_only", "with_claw_weight")):
    ts, te = ((st["4legs"]["designer_no_claw_weight"]["shoulder_Nm"], st["4legs"]["designer_no_claw_weight"]["elbow_Nm"]) if key is None else (st["4legs"][key]["shoulder_Nm"], st["4legs"][key]["elbow_Nm"]))
    d = {}
    for law, f in (("A_repo_linear", A_), ("B_copper_only", B_)):
        cases = dict(none=PB + 4 * f(ts) + 4 * f(te), shoulder_lock_only=PB + 4 * f(te), both_locks_servos_off=PB, both_locks_servos_idle_0p6W_each=PB + 8 * 0.6)
        d[law] = {k: dict(P_W=v, minutes=WH / v * 60) for k, v in cases.items()}
    en[lab] = dict(shoulder_Nm=ts, elbow_Nm=te, **d)
out["endurance_4kg_63p9Wh"] = en
out["endurance_note"] = "no pack model, no 0.92 buck efficiency on the servo share (that alone cuts 'no lock' by roughly 8 percent); law A and B differ 2.5x at the servo and nothing was measured on a held STS3215; the 7.1 h needs both locks AND unpowered holding."
# ---- reworded figures
rho = A[0] - a_c
out["stance_notes"] = dict(overall_width_diagonal_mm=2 * (rho + 150.0), overall_width_x_or_y_mm=2 * (rho / math.sqrt(2) + 150.0),
    tip_angle_note="tipping is about a side of the foot square (x4 said diagonal edge); sensitivity: 0.8 deg per 10 mm of rest-of-robot CG height, 1.1 deg per 50 g of claw mass; 30 deg would need the rest-of-robot CG about 73 mm above the dome plane",
    leg_mass_note="x4 'leg_mass_g' 299.2 g is a CG-model share (half the chain, one third of the sprockets, one servo), not a leg mass.  Full leg: 291.2 g of printed/chain/steel parts + 2 servos 110 g = 401 g, 442 g with both locks")
os.makedirs(RES, exist_ok=True); json.dump(out, open(f"{RES}/x10_corrections.json", "w"), indent=1)
d = st["4legs"]["designer_no_claw_weight"]; assert abs(d["shoulder_Nm"] - 1.2653) < 2e-3 and abs(d["wrist_Nm"] - 0.828) < 2e-3 and abs(d["elbow_Nm"] - 0.3001) < 2e-3, d
print(json.dumps(dict(statics=st, wrist=wl, lock=lk, endurance=en, stance=out["stance_notes"]), indent=0)[:6000])
