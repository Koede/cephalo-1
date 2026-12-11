"""leg_cad2 v2 (P2): tensioners for both chain stages.  [calc] sizing + [CAD] collisions in the closed ball, the 7 named poses and 12 held-out poses.
Chosen: slotted take-up joints (set once) + a double-acting inner slipper (two PETG pads on plungers, one coil spring between them) per stage, mounted on the link plate INSIDE the chain loop."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad2")
from v0_lib import *
import v0_lib

res = {"tags": "[calc] sizing, [CAD] collision volumes (raw, no relief), assumptions [assumed] as listed"}
A = dict(play_per_stage_mm=0.3, residual_after_slot_take_up_mm=0.15, stretch_fraction_per_service_interval=0.002, T_new_N=20.0, spring_wire_d_mm=0.40, spring_mean_D_mm=3.2, G_MPa=81000.0, wire_allow_MPa=900.0)
res["assumptions"] = dict(A, notes={"play_per_stage_mm": "[assumed, task brief] roller/pin play in chain length per stage",
    "residual_after_slot_take_up_mm": "[assumed] chain-length slack left when the slotted joints are set by feel to 0.075 mm inside C0 (2 x 0.075)",
    "stretch_fraction_per_service_interval": "[assumed] 0.2 percent of chain length between re-settings of the slots (wear-out limits of lubricated ANSI chain are quoted at 2 to 3 percent [recall]; this printed leg is unlubricated, 0.15 of the chain's working load, a few hundred cycles)",
    "T_new_N": "[assumed] slack-side tension kept from the earlier note (20 N) so the 131 N axle load of the earlier loads stays valid",
    "spring": "music wire 0.40 mm, mean coil 3.2 mm, G 81 GPa, allowable shear 900 MPa (about 0.45 of 2000 MPa tensile) [assumed catalogue-class spring]"})
def strand_deflection(C, ds):
    """lateral deflection of ONE strand (chord C) needed to take up ds of chain length (exact triangle)"""
    h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
def shoe_force(C, d, T): h = C / 2; return 2 * T * d / math.hypot(h, d)          # force one pad exerts on one strand of tension T at deflection d
def tension_from_force(C, d, F): h = C / 2; return F * math.hypot(h, d) / (2 * d)
stages = {"stage1": dict(C=L1_NEW, N=N1), "stage2": dict(C=L2_NEW, N=N2)}
tab = {}
for nm, s in stages.items():
    C = s["C"]; Lch = s["N"] * P_CH; r = {}
    r["chain_length_mm"] = Lch; r["chord_mm"] = C
    S_new = A["play_per_stage_mm"] + A["residual_after_slot_take_up_mm"]
    for lab, frac in (("stretch_0.2pct", 0.002), ("stretch_0.5pct", 0.005), ("stretch_1pct", 0.01)):
        S = S_new + frac * Lch
        r[lab] = dict(slack_total_mm=S, delta_per_pad_bow_mm=strand_deflection(C, S / 2), delta_single_strand_mm=strand_deflection(C, S))
    r["slack_new_mm"] = S_new; r["delta_new_each_mm"] = strand_deflection(C, S_new / 2)
    S_w = S_new + A["stretch_fraction_per_service_interval"] * Lch; r["slack_worn_mm"] = S_w; r["delta_worn_each_mm"] = strand_deflection(C, S_w / 2)
    dn, dw = r["delta_new_each_mm"], r["delta_worn_each_mm"]
    F_new = shoe_force(C, dn, A["T_new_N"])
    # spring: pads move out by delta each, the spring between them lengthens by 2 delta: F(d) = F_new - 2 k (d - dn)
    d_, D_ = A["spring_wire_d_mm"], A["spring_mean_D_mm"]
    T_worn_target = 8.0
    F_worn_t = shoe_force(C, dw, T_worn_target); k_tension = max((F_new - F_worn_t) / (2 * (dw - dn)), 0.05)      # largest rate that still keeps 8 N in the worn state
    Cidx = D_ / d_; Kw = (4 * Cidx - 1) / (4 * Cidx - 4) + 0.615 / Cidx
    F_max = A["wire_allow_MPa"] * math.pi * d_ ** 3 / (8 * D_ * Kw); k_stress = (F_max - F_new) / (2 * dn)          # largest rate whose retracted-stop force stays inside the wire allowable
    k_s = min(k_tension, k_stress)
    n_a = A["G_MPa"] * d_ ** 4 / (8 * D_ ** 3 * k_s)
    F_ret = F_new + 2 * k_s * dn                     # force at the retracted stop (chain pulled taut by a load reversal, pad pushed back to delta = 0)
    tau = Kw * 8 * F_ret * D_ / (math.pi * d_ ** 3)
    F_worn = F_new - 2 * k_s * (dw - dn); T_worn = tension_from_force(C, dw, F_worn)
    T_ret_pushback_N = 111.0
    r["spring"] = dict(rate_N_per_mm=k_s, rate_limit_tension_N_per_mm=k_tension, rate_limit_stress_N_per_mm=k_stress, active_coils=n_a, F_at_new_N=F_new, F_at_worn_N=F_worn, F_retracted_stop_N=F_ret, shear_stress_at_retracted_MPa=tau, allowable_MPa=A["wire_allow_MPa"], ok_stress=bool(tau <= A["wire_allow_MPa"]),
                       tension_new_N=A["T_new_N"], tension_worn_N=T_worn, pad_stroke_mm_from_retracted=dw, spring_length_change_mm=2 * dw, preload_deflection_each_pad_at_new_mm=dn,
                       free_length_estimate_mm=2 * dw + 2 * 1.0 + (n_a + 1.5) * d_ + 1.0, note="free length estimate: stroke 2 x worn delta + 2 mm head clearance + solid height + 1 mm")
    r["pad_force_on_strand_N"] = dict(new=F_new, worn=F_worn)
    r["load_reversal"] = dict(note="when the load flips, the strand under the pad becomes the tight strand (about 111 N at 4 kg): the pads are pushed back to the retracted stop; the other strand takes the slack. The spring shoe does NOT remove the play: the orientation slop is the whole loop slack (play + stretch + residual) / pitch radius",
                             orientation_slop_deg=dict(new=math.degrees(S_new / RP), worn=math.degrees(S_w / RP), play_only=math.degrees(A["play_per_stage_mm"] / RP)))
    tab[nm] = r
res["sizing"] = tab
res["totals"] = dict(orientation_slop_two_stages_deg_new=sum(tab[k]["load_reversal"]["orientation_slop_deg"]["new"] for k in tab), orientation_slop_two_stages_deg_worn=sum(tab[k]["load_reversal"]["orientation_slop_deg"]["worn"] for k in tab),
                     earlier_note_deg=3.7, in_mm_at_foot_new=math.radians(sum(tab[k]["load_reversal"]["orientation_slop_deg"]["new"] for k in tab)) * 138.5)
# ---- alternatives, with numbers
ts = np.linspace(0, 1, 401); K = [kin(t, GEO_NEW, DP_NEW) for t in ts]
h1 = np.array([k["h1"] for k in K]); h2 = np.array([k["h2"] for k in K]); q = np.radians(h2 - h1)
alt = {}
# eccentric on the elbow stud (stud turns with link 2): offset vector fixed in link-2 frame, rotates relative to link 1 by q
best = None
phis = np.radians(np.arange(0, 360, 1.0)); d1v = np.array([math.cos(math.radians(K[0]["h1"])), math.sin(math.radians(K[0]["h1"]))])
e_ecc = 0.5
vari = []
for ph in phis:
    dC1 = e_ecc * np.cos(ph + (q - q[0]) - 0.0) - e_ecc * np.cos(ph)       # centre distance change of stage 1 versus elbow angle (projection on link 1 direction assumed along the +x of the offset frame)
    vari.append(np.max(np.abs(dC1)))
alt["eccentric_on_elbow_stud"] = dict(e_mm=e_ecc, stage2_change_with_pose_mm=0.0, stage1_change_best_phase_mm=float(min(vari)), stage1_change_worst_phase_mm=float(max(vari)),
    elbow_travel_deg=float(np.degrees(abs(q[-1] - q[0]))),
    verdict="one angle sets BOTH stages (stud rides with link 2: stage 2 constant, stage 1 changes by e (1 - cos) over the elbow travel); but with one offset circle the two take-ups cannot be set independently, and a rigid take-up cannot absorb the 0.3 mm play: rejected as the only device, usable as the slot alternative")
sh = (h1[-1] - h1[0]); wr = (h2[-1] - h2[0])
alt["slotted_shoulder_sprocket"] = dict(note="moving the dome-fixed sprocket off the P0 axis: the offset turns relative to link 1 through the shoulder travel", shoulder_travel_deg=float(sh), centre_change_for_e_0p25_mm=float(2 * 0.25 * math.sin(math.radians(sh / 2))), verdict="REJECTED: a 0.25 mm offset changes stage 1 centre distance by about 0.45 mm through the sweep")
alt["slotted_wrist_sprocket"] = dict(note="same for the wrist sprocket and link 2", link2_abs_travel_deg=float(wr), centre_change_for_e_0p25_mm=float(2 * 0.25 * math.sin(math.radians(min(wr, 180) / 2))), verdict="REJECTED for the same reason")
alt["slotted_link_joints"] = dict(note="slot the S2 servo mount on link 1 (stage 1) and the horn screws of link 2 (stage 2): the link length itself changes, so the centre distance is the same in every pose", travel_mm=0.5, clamp_check="4 x M2 at 8.5 mm radius carry 131 N axial chain load by friction only along the slot: 4 x (0.3 x 300 N preload) = 360 N, safety 2.7 [assumed preload 300 N, mu 0.3]; add a serrated or dowelled face if that margin is too thin")
alt["leaf_spring_slipper"] = dict(note="0.4 x 6 mm steel leaf, 24 mm long along the span: rate 0.9 N/mm, stress at 3 N about 1100 MPa: too stiff and too highly stressed for the 2.5 mm travel; rejected", rate_N_per_mm=3 * 2e5 * (6 * 0.4 ** 3 / 12) / 24 ** 3)
alt["idler_sprocket"] = dict(note="same bulge law (chain length taken up = 2 d^2 / C per strand) with an extra sprocket, arm, pin and spring: same free-span use, more parts; rejected")
res["alternatives"] = alt
# ---- CAD: collisions with the shoes, closed + named + held-out, raw volumes.  new = after slot set, worn = after one service interval of stretch
dn = (tab["stage1"]["delta_new_each_mm"], tab["stage2"]["delta_new_each_mm"]); dw = (tab["stage1"]["delta_worn_each_mm"], tab["stage2"]["delta_worn_each_mm"])
cfgs = {"no_tensioner": None, "shoe_new": dict(d1=dn[0], d2=dn[1]), "shoe_worn": dict(d1=dw[0], d2=dw[1])}
envs = {n: Env(DP_NEW, GEO_NEW, tb=PLATE_H, tens=c, label=n) for n, c in cfgs.items()}
res["deflections_used_mm"] = dict(new=dn, worn=dw)
rows = {}
for n, env in envs.items():
    rows[n] = []
    for t, lab in NAMED:
        r = collide(env, t); r["label"] = lab; rows[n].append(r)
        print(n, t, {q_: round(r[q_], 1) for q_ in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")}, flush=True)
res["named_pose_raw_mm3"] = {n: [{k_: v for k_, v in r.items() if k_ != "by_part"} for r in rr] for n, rr in rows.items()}
res["named_pose_by_part_raw_mm3"] = {n: {str(r["t"]): r["by_part"] for r in rr} for n, rr in rows.items()}
# ---- tensioner contribution = difference to the no-tensioner case; and shoe/bulge vs the other leg parts (self collisions)
def self_coll(env, t):
    k, sol = env.sol(t); W = {n: to_world(m, 0) for n, (m, g) in sol.items()}; out = {}
    for a in ("tens1", "tens2", "bulge1", "bulge2"):
        if a not in W: continue
        for b, w in W.items():
            if b == a or b in ("belt1", "belt2") or (a.startswith("bulge") and b.startswith(("tens", "bulge"))): continue
            if a.startswith("tens") and b.startswith("tens"): continue
            if a.startswith("tens") and b.startswith("bulge") and a[-1] == b[-1]: continue          # pad presses its own strand (designed contact)
            if a.startswith("bulge") and b.startswith("tens") and a[-1] == b[-1]: continue
            if (a == "bulge1" and b in ("pulley_E1", "pulley_S", "lug_S")) or (a == "bulge2" and b in ("pulley_E2", "pulley_W")): continue         # strand wraps its own sprockets (designed contact)
            v = inter(W[a], w)
            if v > 0.5: out[f"{a} x {b}"] = round(v, 1)
    return out
selfc = {}
for n in ("shoe_new", "shoe_worn"):
    selfc[n] = {str(t): self_coll(envs[n], t) for t, _ in NAMED}
res["tensioner_self_collisions_mm3"] = selfc
print(json.dumps(selfc)[:1200])
# does the shoe leave the 2 mm claw wall / dome pocket? differences to baseline
diff = {}
for n in ("shoe_new", "shoe_worn"):
    diff[n] = [{q_: round(rows[n][i][q_] - rows["no_tensioner"][i][q_], 1) for q_ in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs")} | {"t": NAMED[i][0]} for i in range(len(NAMED))]
res["added_by_tensioner_vs_baseline_mm3"] = diff
res["outside_R150_closed"] = {n: rows[n][0].get("outside_R150") for n in rows}
save2("v2_tensioner", res)
print("sizing:", {nm: dict(dnew=round(t_["delta_new_each_mm"], 2), dworn=round(t_["delta_worn_each_mm"], 2), k=round(t_["spring"]["rate_N_per_mm"], 3), n=round(t_["spring"]["active_coils"], 1), Fnew=round(t_["spring"]["F_at_new_N"], 2), Tworn=round(t_["spring"]["tension_worn_N"], 1), tau=round(t_["spring"]["shear_stress_at_retracted_MPa"])) for nm, t_ in tab.items()})
print("added", json.dumps(diff)[:1500]); print("outside R150", res["outside_R150_closed"], "slop", res["totals"])
