"""leg_cad2 v1 (P1): chain length.  Equal 9-tooth sprockets, N links: zero-slack centre distance C0 = p (N - 9) / 2.  Options compared with the stance and the closed-ball fit re-run for each.  [CAD]/[calc]"""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad2")
from v0_lib import *

res = {"tags": "[calc] arithmetic, [CAD] manifold3d closed-ball fit, ANSI 25 dims [web] (roller 3.30, inside width 3.18, plate 0.76 x 5.84 mm: mcmaster.com/products/ansi-25-roller-chain-links/, motion.com/products/sku/00151076, zoro.com/resourcehub/roller-chain-size-chart/)"}
res["pitch_radius_mm"] = RP; res["sprocket_tip_radius_mm"] = R_OD
# ---- 1. link counts and zero-slack centre distances
tab = []
for N in range(34, 44): tab.append(dict(N=N, C0_mm=c0(N), for_stage1_90=c0(N) - 90.0, chain_excess_length_if_C_is_90_mm=2 * (c0(N) - 90.0)))
res["stage1_links"] = tab
res["stage2_links"] = [dict(N=N, C0_mm=c0(N), minus_50_mm=c0(N) - 50.0, chain_excess_length_if_C_is_50_mm=2 * (c0(N) - 50.0)) for N in range(22, 29)]
res["old_numbers_reproduced"] = dict(stage1_38_links_excess_chain_mm=2 * (c0(38) - 90.0), stage2_26_links_excess_chain_mm=2 * (c0(26) - 50.0), stage2_24_links_centre_short_mm=50.0 - c0(24), stage2_exact_links=2 * 50.0 / P_CH + 9)
# ---- 2. options, each with stance and the closed-ball fit (no tensioner, plate-height chain envelope)
def opt(label, N1_, N2_, dp_L1, dp_L2, extra):
    dp = dict(DP_OLD, L1=dp_L1, L2=dp_L2)
    st = stance_block(GEO_CH, dp, label)
    out = {}
    for tbname, tb in (("band_roller_3.3", ROLLER_D), ("band_plate_5.84", PLATE_H)):
        env = Env(dp, GEO_CH, tb=tb); r = collide(env, 0.0)
        out[tbname] = {q: round(r[q], 1) for q in ("vs_dome", "vs_own_claw", "vs_other_claws", "vs_other_legs", "outside_R150")}
    return dict(label=label, N1=N1_, N2=N2_, L1_mm=dp_L1, L2_mm=dp_L2, C0_stage1=c0(N1_), C0_stage2=c0(N2_), slack_at_nominal_mm=dict(stage1=2 * (c0(N1_) - dp_L1), stage2=2 * (c0(N2_) - dp_L2)),
                extra=extra, stance={q: st[q] for q in ("foot_radius_mm", "dome_base_height_mm", "tip_angle_4kg_deg", "shoulder_travel_deg", "elbow_travel_deg", "closed_elbow_depth_below_dome_base_mm", "monotonic")},
                free_span_stage2_between_sprocket_tips_mm=dp_L2 - 2 * R_OD, free_span_stage1_mm=dp_L1 - 2 * R_OD, closed_ball_mm3=out)
opts = {}
opts["O0_old_lengths_90_50_for_reference"] = opt("old L1 90, L2 50 (38 / 26 links leave 4.15 / 7.95 mm chain slack)", 38, 26, 90.0, 50.0, "no change; chain 4.15 and 7.95 mm too long, no adjustment: rejected")
opts["A1_resolve_38_26"] = opt("A1: re-solve links to 38 / 26 links: L1 92.0, L2 53.9 (C0 - 0.075 mm)", 38, 26, 92.0, 53.9, "even link counts only, no offset link; slotted take-up of +0.5 mm per joint")
opts["A2_resolve_38_24"] = opt("A2: re-solve links to 38 / 24 links: L1 92.0, L2 47.55", 38, 24, 92.0, 47.55, "even link counts only; shorter stage 2")
opts["B1_offset_links_37_25"] = opt("B1: offset (half) links, 37 / 25 links: L1 88.825, L2 50.725", 37, 25, 88.825, 50.725, "two offset links: strength derated [recall: commonly quoted 20 to 35 percent, not checked], pins/plates of a different design, one more part per stage")
opts["B2_offset_link_38_25"] = opt("B2: one offset link, 38 / 25 links: L1 92.0, L2 50.725", 38, 25, 92.0, 50.725, "one offset link on stage 2 only")
res["options"] = opts
# ---- 3. different tooth count (not run in CAD: sprocket size changes the wrist offset, which is a new design loop)
z_rows = []
for z in (8, 9, 10, 11):
    rp = P_CH / (2 * math.sin(math.pi / z)); od = P_CH * (0.6 + 1 / math.tan(math.pi / z))
    z_rows.append(dict(z=z, pitch_radius_mm=rp, tip_diameter_mm=od, C0_even_N=[(N, c0(N, z)) for N in range(24, 40, 2) if 47 < c0(N, z) < 56 or 86 < c0(N, z) < 96], span_stage2_at_C54_mm=53.9 - od))
res["tooth_count_table"] = z_rows
res["tooth_count_note"] = "z = 10 on stage 2 gives C0 = 50.8 with N = 26 and keeps L2 near 50, but the 23.4 mm tip diameter (vs 21.2) needs the wrist pin further out (the 9T needed a_c >= 21, CAD scan) and shrinks the stage-2 free span to 27.4 mm; z = 8 gives 16.6 mm pitch diameter. Not run in CAD."
# ---- 4. sliding centre distance only
res["sliding_centre_only"] = dict(note="slotted joints alone: take-up +0.5 mm of C absorbs 1.0 mm of chain length (tolerance and the designed slack), but not the 0.3 mm roller play and not wear; with C fixed the slack must then be taken by a spring shoe whose bulge is sqrt(S L / 2) per strand (see v2): 0.3 mm of slack on a 54 mm strand is a 2.84 mm bulge")
# ---- 5. chordal action (reported, not modelled)
res["chordal_rise_mm"] = RP * (1 - math.cos(math.pi / ZT))
res["chordal_note"] = "9-tooth sprocket: strand height varies by RP (1 - cos 20 deg) = 0.56 mm with sprocket phase [calc]; its effect on chain length for equal sprockets in this 1:1 drive was NOT modelled; the 0.3 mm roller play and the spring shoe are the only allowances"
# ---- decision
a1 = opts["A1_resolve_38_26"]; o0 = opts["O0_old_lengths_90_50_for_reference"]
res["decision"] = dict(choice="A1: N1 = 38 links (C0 92.075), N2 = 26 links (C0 53.975); links printed 0.5 mm short (L1 91.5, L2 53.4), take-up by slotted joints to the chain-taut position L1 92.0, L2 53.9 (0.075 mm inside C0), springs then take the play",
                       why=["no offset link and no new tooth count: even link counts, same 9T sprockets, the sprocket and wrist-offset design is unchanged",
                            "the chain can only be as short as the centre distance allows, so every option takes the longer chain and moves the links outward by 2.0 mm (stage 1) and 3.9 mm (stage 2)",
                            "A1 lengthens link 2 by 3.9 mm: free span between sprocket tips 32.7 mm (A2 shrinks it to 26.4 mm, worse for the tensioner) and the stance stays about the same (foot radius +2.6 mm, dome base +4.4 mm, tip angle -0.08 deg)",
                            "B (offset links) keeps the old lengths but adds a weaker link type [recall] and one more fitting; kept as the fallback"],
                       numbers=dict(L1_taut=L1_NEW, L2_taut=L2_NEW, printed_L1=c0(38) - 0.575, printed_L2=c0(26) - 0.575, slot_travel_each_joint_mm=0.5))
save2("v1_chain_length", res)
for k_, o in opts.items(): print(k_, {q: round(v, 2) if isinstance(v, float) else v for q, v in o["stance"].items()}, o["closed_ball_mm3"]["band_plate_5.84"], "span2", round(o["free_span_stage2_between_sprocket_tips_mm"], 1))
print(res["old_numbers_reproduced"])
