"""leg_cad3 x8: horn-detent locks (shoulder: housing + cam servo fixed to the dome; elbow: housing + cam servo fixed to link 1) as collision solids over 41 poses + engaged stance;
clearance check with the lock parts grown by 0.5 mm; loads, release sequence, battery numbers.  [CAD] + [calc]; the cam servo box 23 x 12 x 25 mm and the cam servo torque are [ASSUMED] (repo gives 14 g and 0.23 N m only)."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad3")
from x0_lib import *
from x0_lib import collide, build_relief
G = 9.81
geo = dict(GEO_NEW, a_c=FINAL["a_c"]); ly = layers(FINAL["WC"], FINAL["tc"])
st = json.load(open(RES3 + "/x4_stance_mass.json")); tq = st["statics_4kg_mu0p4"]
env0 = Env3(DP_NEW, geo, ly, tens=dict(s1=(3.2, 3.2), s2=(2.5, 2.5)), lock=None)
res = dict(tags="[CAD] collision volumes mm3 (raw), [calc], [assumed] lock servo box 23 x 12 x 25 mm", cam_servo_box_mm=LOCK_SERVO)
rows = []
for t in list(np.linspace(0, 1, 41)):
    k = kin(t, geo, DP_NEW); T = (k["du"], k["dz"])
    sol = build3(k, DP_NEW, geo, ly, env0.tens, 0.0, None)
    lp = lock_parts(k, ly, ("shoulder", "elbow"), engaged=(t >= 0.999)); lg = lock_parts(k, ly, ("shoulder", "elbow"), engaged=(t >= 0.999), mg=0.5)
    row = dict(t=float(t))
    for nm in ("shoulder", "elbow"):
        parts = {n: m for n, (m, g) in lp.items() if n.endswith(nm)}; grown = {n: m for n, (m, g) in lg.items() if n.endswith(nm)}
        grp = lp[f"lock_housing_{nm}"][1]
        # vs the other parts of this leg (leg-local), designed contacts excluded
        ov = {}; ovg = {}
        for ln, lm in parts.items():
            for on, (om, og) in sol.items():
                if (ln, on) in DESIGNED or (on, ln) in DESIGNED: continue
                if nm == "shoulder" and og == "dome" and False: continue
                v = vol(lm ^ om); vg = vol(grown[ln] ^ om)
                if v > 0.3: ov[f"{ln} x {on}"] = round(v, 1)
                if vg > 0.3: ovg[f"{ln} x {on}"] = round(vg, 1)
        row[nm] = dict(overlap_leg_parts=ov, overlap_leg_parts_grown_0p5=ovg)
        # vs dome shell and the three other claws, world frame
        W = union([to_world(m, 0) for m in parts.values()]); Wg = union([to_world(m, 0) for m in grown.values()])
        row[nm]["vs_dome_shell"] = vol(W ^ env0.dome); row[nm]["vs_dome_shell_grown_0p5"] = vol(Wg ^ env0.dome)
        row[nm]["vs_own_claw"] = vol(W ^ claw_pos(env0.claw0, *T, 0)); row[nm]["vs_neighbour_claws"] = sum(vol(W ^ claw_pos(env0.claw0, *T, kk)) for kk in (1, 2, 3))
        row[nm]["vs_own_claw_grown_0p5"] = vol(Wg ^ claw_pos(env0.claw0, *T, 0)); row[nm]["vs_neighbour_claws_grown_0p5"] = sum(vol(Wg ^ claw_pos(env0.claw0, *T, kk)) for kk in (1, 2, 3))
        row[nm]["outside_R148_inner_skin"] = vol(W - sphere(R - WALL, NSEG)) if t < 0.999 else vol(W - sphere(R - WALL, NSEG))
        # vs the three other legs (their leg parts, dome-fixed parts and their own locks), every 4th pose
        if int(round(t * 40)) % 4 == 0:
            oth = [union([to_world(m, kk) for n_, (m, g_) in sol.items()] + [to_world(m, kk) for m, g in lp.values()]) for kk in (1, 2, 3)]
            row[nm]["vs_other_legs"] = sum(vol(W ^ o) for o in oth)
        else: row[nm]["vs_other_legs"] = None
        if t > 0.001: row[nm]["outside_R148_inner_skin"] = None      # only meaningful for the closed ball
    rows.append(row)
    if int(round(t * 40)) % 8 == 0: print(round(t, 3), {nm: {q: (round(v, 1) if isinstance(v, (int, float)) else v) for q, v in row[nm].items() if q not in ("overlap_leg_parts_grown_0p5",)} for nm in ("shoulder", "elbow")}, flush=True)
res["poses"] = rows
def mx(nm, key): return max(r[nm][key] for r in rows)
def mx0(nm, key): return max(r[nm][key] for r in rows if r[nm][key] is not None)
res["summary"] = {nm: dict(max_vs_dome_shell=mx(nm, "vs_dome_shell"), max_vs_own_claw=mx(nm, "vs_own_claw"), max_vs_neighbours=mx(nm, "vs_neighbour_claws"), max_outside_inner_skin=mx0(nm, "outside_R148_inner_skin"), max_vs_other_legs=mx0(nm, "vs_other_legs"), max_vs_dome_shell_grown=mx(nm, "vs_dome_shell_grown_0p5"), max_vs_own_claw_grown=mx(nm, "vs_own_claw_grown_0p5"), max_vs_neighbours_grown=mx(nm, "vs_neighbour_claws_grown_0p5"),
                      leg_part_overlaps_any_pose=sorted({k_ for r in rows for k_ in r[nm]["overlap_leg_parts"]}), leg_part_overlaps_grown_any_pose=sorted({k_ for r in rows for k_ in r[nm]["overlap_leg_parts_grown_0p5"]})) for nm in ("shoulder", "elbow")}
print(json.dumps(res["summary"], indent=0))
# ------------------------------------------------------------------ loads
Mh = {k_: v["shoulder_Nm"] for k_, v in tq.items()}; Me = {k_: v["elbow_Nm"] for k_, v in tq.items()}
loads = {}
for lab in ("4legs", "3legs"):
    Fp_s, Fp_e = Mh[lab] * 1000 / LOCK_HORN_R, Me[lab] * 1000 / LOCK_HORN_R              # pin force at the 10 mm horn radius
    A = math.pi * LOCK_PIN_D ** 2 / 4
    loads[lab] = dict(shoulder_pin_force_N=Fp_s, elbow_pin_force_N=Fp_e, shoulder_pin_shear_MPa=Fp_s / A, elbow_pin_shear_MPa=Fp_e / A, horn_rim_bearing_MPa_shoulder=Fp_s / (LOCK_PIN_D * 3.0), pull_out_friction_N_shoulder_mu0p3=0.3 * Fp_s, pull_out_friction_N_elbow_mu0p3=0.3 * Fp_e)
res["loads"] = loads
res["loads_note"] = "pin 3 mm steel [assumed] acting at the 10 mm horn radius: 1.27 N m is 127 N (169 N on three legs). The horn rim must be metal (aluminium [assumed]): the same bearing on a PETG or nylon horn is 14 to 19 MPa, at the PETG allowable. The earlier note's tab lock had 58 to 77 N at r = 22 mm and a 312 mm3 dome sweep; this one acts coaxially and sweeps nothing."
res["release_sequence"] = ("engage: servo drives to the stance angle with no load on the pin (leg held by the servo), pin extends into the horn hole, servo torque off (the load moves to the pin through the 0.2 mm hole clearance, about 0.6 deg at 10 mm).  "
    "release: servo torque on at the same angle (it takes the load: 1.27 N m is 0.43 of its stall), pin retracts with no side load, servo moves.  So release under load is handled by the joint servo itself, not by the lock servo; the cam servo only moves the pin unloaded (stall 0.23 N m [repo-class, assumed]).")
# ------------------------------------------------------------------ battery, 4 kg stance, 80 percent of 79.92 Wh [repo]
S15 = dict(mass_g=55.0, stall=2.94, I_st=2.7, I_nl=0.24)
P_BASE = 8.9934; WH = 0.8 * 79.92
def pA(tau): return 12.0 * (S15["I_nl"] + (S15["I_st"] - S15["I_nl"]) * tau / S15["stall"])
def pB(tau): return (12.0 / S15["I_st"]) * (S15["I_st"] * tau / S15["stall"]) ** 2
tau_s, tau_e = Mh["4legs"], Me["4legs"]; bat = {}
P_LOCK_IDLE = 0.6      # W per cam servo if left torque-enabled and idle (assumed; the skeptic's 2.4 W for four), 0 if torque-off
for law, f in (("A_linear_repo_law", pA), ("B_copper_only", pB)):
    def mins(P): return WH / P * 60
    cases = dict(
        none_locked=P_BASE + 4 * f(tau_s) + 4 * f(tau_e),
        shoulder_locked_servos_off=P_BASE + 4 * f(tau_e),
        shoulder_locked_servos_idle=P_BASE + 4 * f(tau_e) + 4 * P_LOCK_IDLE,
        both_locked_servos_off=P_BASE,
        both_locked_servos_idle=P_BASE + 8 * P_LOCK_IDLE)
    bat[law] = {k_: dict(P_W=v, minutes=mins(v), hours=mins(v) / 60) for k_, v in cases.items()}
res["battery_stand_4kg"] = bat
res["battery_note"] = "P = 8.99 W torque-off electronics + servos holding; 63.9 Wh usable; simple division, no pack model. Laws A (repo linear current law) and B (copper loss only) differ 2.5 times at the servo and nobody has measured a held STS3215. 'servos idle' keeps the cam servos torque-enabled at an assumed 0.6 W each."
res["mass_added_g"] = dict(per_lock_g=20.4, shoulder_four_legs_g=4 * 20.4, both_four_legs_g=8 * 20.4, note="SCS0009 14 g [repo] + pin 1.4 g + housing and bracket 5 g [assumed]; the aluminium horn swap (about 2 g each) not counted")
save3("x8_lock", res)
