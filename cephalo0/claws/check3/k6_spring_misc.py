"""check3 k6: spring stress in the LOADED state (one pad at 0, other at delta_single), slop at foot, clamp preload, stroke."""
import sys, os, math, json
sys.dont_write_bytecode = True; os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
out = {}
Kw = (4 * 8 - 1) / (4 * 8 - 4) + 0.615 / 8
def tau(F): return Kw * 8 * F * 3.2 / (math.pi * 0.4 ** 3)
for nm, C, k, Fn, dn, dsingle_new, dsingle_worn, dw in (("stage1", 92.0, 0.42, 2.79, 3.22, 4.56, 6.57, 4.64), ("stage2", 53.9, 0.47, 3.64, 2.47, 3.49, 4.60, 3.25)):
    F = lambda s: Fn - k * (s - 2 * dn)           # builder's spring law, s = delta_A + delta_B
    out[nm] = dict(tau_symmetric_new=tau(Fn), tau_loaded_new=tau(F(dsingle_new)), F_loaded_new=F(dsingle_new), T_slack_loaded_new=F(dsingle_new) * math.hypot(C / 2, dsingle_new) / (2 * dsingle_new),
                   tau_loaded_worn=tau(F(dsingle_worn)), F_loaded_worn=F(dsingle_worn), T_slack_loaded_worn=F(dsingle_worn) * math.hypot(C / 2, dsingle_worn) / (2 * dsingle_worn), tau_both_retracted=tau(Fn + 2 * k * dn),
                   travel_claimed_new=dn, travel_needed_new=dsingle_new, travel_claimed_worn=dw, travel_needed_worn=dsingle_worn, ratio=dsingle_new / dn)
out["slop"] = dict(foot_arm_mm=138.5, new_deg=5.5549, worn_deg=10.5715, new_mm=math.radians(5.5549) * 138.5, worn_mm=math.radians(10.5715) * 138.5)
A = math.pi / 4 * (3.8 ** 2 - 2.2 ** 2); out["clamp"] = dict(area_mm2=A, bearing_300N_MPa=300 / A, preload_at_19MPa_N=19 * A, friction_4xM2_mu0p3_at_19MPa_N=4 * 0.3 * 19 * A, safety_vs_131N=4 * 0.3 * 19 * A / 131, builder_safety_at_300N=4 * 0.3 * 300 / 131)
out["stretch_runout"] = dict(stage1_pct=0.5807, builder_text_pct=0.3)
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check3/k6_results.json", "w"), indent=1); print(json.dumps(out, indent=1))
