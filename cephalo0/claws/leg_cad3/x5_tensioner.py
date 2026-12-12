"""leg_cad3 x5: tensioners sized to the LOADED state.  One strand carries the load and is straight; the other strand takes ALL the slack, so the pad on that side must travel defl(C, S) from its retracted stop,
not defl(C, S/2).  Spring law solved over four states (free new / free worn / loaded new / loaded worn).  [calc]; assumptions as in leg_cad2/v2_tensioner.py (play 0.30 + residual 0.15 mm per stage, 0.2 percent stretch per service interval)."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad3")
from x0_lib import *
G_MPa, d_w, D_m, allow = 81000.0, 0.40, 3.2, 900.0
EDGE = RP - PLATE_H / 2; PAD_T = 2.0; L_MIN = 2 * (EDGE - PAD_T)                      # spring working length with both pads retracted = 8.73 mm
Cidx = D_m / d_w; Kw = (4 * Cidx - 1) / (4 * Cidx - 4) + 0.615 / Cidx
F_allow = allow * math.pi * d_w ** 3 / (8 * D_m * Kw)
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
res = dict(tags="[calc]; spring wire 0.40 mm, D 3.2 mm, G 81 GPa, allowable 900 MPa [assumed catalogue-class]", spring_force_allow_N=F_allow, spring_min_working_length_mm=L_MIN, Kw=Kw)
out = {}
for nm, C, N in (("stage1", L1_NEW, N1), ("stage2", L2_NEW, N2)):
    Lc = N * P_CH; h = C / 2
    S_new = 0.30 + 0.15; S_worn = S_new + 0.002 * Lc
    d_fn, d_fw, d_ln, d_lw = defl(C, S_new / 2), defl(C, S_worn / 2), defl(C, S_new), defl(C, S_worn)
    lens = dict(free_new=L_MIN + 2 * d_fn, free_worn=L_MIN + 2 * d_fw, loaded_new=L_MIN + d_ln, loaded_worn=L_MIN + d_lw)
    dels = dict(free_new=d_fn, free_worn=d_fw, loaded_new=d_ln, loaded_worn=d_lw)
    best = None
    for n_a in range(8, 30):
        k = G_MPa * d_w ** 4 / (8 * D_m ** 3 * n_a); Hs = (n_a + 1.5) * d_w
        if Hs > L_MIN - 0.2: continue
        for L0 in np.arange(L_MIN + 1.0, 45.0, 0.1):
            T = {s: k * (L0 - lens[s]) * math.hypot(h, dels[s]) / (2 * dels[s]) for s in lens}
            Fmax = k * (L0 - L_MIN); tau = Kw * 8 * Fmax * D_m / (math.pi * d_w ** 3)
            if min(T.values()) >= 8.0 and tau <= allow and L0 > lens["free_worn"] + 0.5:
                score = max(T.values()) - min(T.values())
                if best is None or score < best[0]: best = (score, n_a, k, L0, T, Fmax, tau, Hs)
    r = dict(chain_length_mm=Lc, chord_mm=C, slack_new_mm=S_new, slack_worn_mm=S_worn, pad_deflection_mm=dels, pad_extension_beyond_retracted_stop_max_mm=d_lw,
             old_leg_cad2_values=dict(stage1_new_worn=[3.22, 4.64], stage2_new_worn=[2.47, 3.25]), plunger_stroke_to_build_mm=d_lw + 0.5, spring_working_lengths_mm=lens)
    if best:
        _, n_a, k, L0, T, Fmax, tau, Hs = best
        r["spring"] = dict(active_coils=n_a, rate_N_per_mm=k, free_length_mm=float(L0), solid_height_mm=Hs, slack_strand_tension_N=T, F_both_retracted_N=Fmax, shear_stress_both_retracted_MPa=tau, shear_allowable_MPa=allow, ok_stress=bool(tau <= allow),
                           T_min_requirement_N=8.0, note="slack-strand tension T = F x hypot(C/2, d) / (2 d); both-retracted is the highest-force state (chain too tight at assembly); it is the stress case, not the working state")
    else:
        r["spring"] = None
    # stretch limit: pad runs out of stroke when the slack exceeds the plunger stroke
    r["stretch_limit"] = dict(pad_stroke_mm=d_lw + 0.5, slack_at_stroke_limit_mm=2 * ((C / 2) ** 2 * 0 + math.sqrt((h) ** 2 + (d_lw + 0.5) ** 2) - h) , stretch_pct=100 * (2 * (math.sqrt(h ** 2 + (d_lw + 0.5) ** 2) - h) - S_new) / Lc)
    out[nm] = r
res["stages"] = out
# slop (not removed by the tensioners): angle = slack / pitch radius, per stage
res["orientation_slop_deg"] = {nm: dict(new=math.degrees((0.30 + 0.15) / RP), worn=math.degrees((0.30 + 0.15 + 0.002 * N * P_CH) / RP)) for nm, N in (("stage1", N1), ("stage2", N2))}
res["orientation_slop_deg"]["both_stages_new"] = 2 * res["orientation_slop_deg"]["stage1"]["new"]
res["orientation_slop_deg"]["both_stages_worn"] = sum(res["orientation_slop_deg"][s]["worn"] for s in ("stage1", "stage2"))
foot_arm = 138.5 + 0.0
res["slop_at_foot_mm"] = dict(new=math.radians(res["orientation_slop_deg"]["both_stages_new"]) * foot_arm, worn=math.radians(res["orientation_slop_deg"]["both_stages_worn"]) * foot_arm, arm_mm=foot_arm, note="foot arm = pin to claw pole 138.5 mm [calc]")
# slotted take-up clamp (set once, slots 0.5 mm): friction capacity
head_area = math.pi / 4 * (3.8 ** 2 - 2.2 ** 2); wash_area = math.pi / 4 * (5.0 ** 2 - 2.2 ** 2); PETG_LO = 19.0
for lab, area in (("M2_head_on_PETG", head_area), ("M2_with_5mm_washers", wash_area)):
    N = min(300.0, PETG_LO * area); res.setdefault("take_up_clamp", {})[lab] = dict(bearing_area_mm2=area, clamp_force_per_screw_N=N, friction_capacity_4_screws_mu0p3_N=4 * 0.3 * N, safety_vs_131N_chain_pull=4 * 0.3 * N / 131.0)
save3("x5_tensioner", res)
for nm, r in out.items(): print(nm, {k_: (round(v, 2) if isinstance(v, float) else v) for k_, v in r["pad_deflection_mm"].items()}, "stroke", round(r["plunger_stroke_to_build_mm"], 2), r["spring"] and {k_: (round(v, 2) if isinstance(v, float) else v) for k_, v in r["spring"].items() if k_ in ("active_coils", "rate_N_per_mm", "free_length_mm", "solid_height_mm", "F_both_retracted_N", "shear_stress_both_retracted_MPa")}, r["spring"] and {k_: round(v, 1) for k_, v in r["spring"]["slack_strand_tension_N"].items()}, r["stretch_limit"])
print(res["orientation_slop_deg"], res["slop_at_foot_mm"]); print(res["take_up_clamp"])
