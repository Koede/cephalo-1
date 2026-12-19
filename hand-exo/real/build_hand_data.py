#!/usr/bin/env python3
"""Build hand_data.json for the parametric hand model.  Frame: mm, x along the index finger from the
MCP flexion axis (+ to the fingertip), y toward the thumb, z up from the finger centreline. Right hand.

Method: published anchors (hand length, hand breadth) fix the 5/50/95 size set. Every other length is
p50 x (HL_p / HL_50); every breadth/depth/circumference is p50 x (HB_p / HB_50). So p5/p95 are a
consistent small/large hand, NOT the marginal percentile of each variable (those are narrower because
r with hand length is below 1; see 'correlations').

Tags: L = looked up (source id in SOURCES), C = calc, G = guess (recalled or estimated, unverified).
"""
import json, os
HERE = os.path.dirname(os.path.abspath(__file__))

# ---- anchors: (p5, p50, p95), mm. L: S1 (secondary, computed from the ANSUR II public CSVs)
ANCHOR = {"male": {"HL": (177, 193, 210), "HB": (81, 88, 96)},
          "female": {"HL": (165, 180, 199), "HB": (72, 78, 85)}}
PCT = ("p5", "p50", "p95")

# ---- variable table: name -> (scale, male_p50, female_p50, tag, kind, basis)
# scale: HL = scales with hand length, HB = with hand breadth, FIX = no scaling (p5/p95 = +-range)
# kind: M = a survey measurand, D = derived by proportion/geometry
V = {}
def add(name, scale, m, f, tag, kind, basis): V[name] = (scale, m, f, tag, kind, basis)

HL50 = {s: ANCHOR[s]["HL"][1] for s in ANCHOR}
HB50 = {s: ANCHOR[s]["HB"][1] for s in ANCHOR}
PL_RATIO = round(113.9 / 189.3, 4)           # C: palm length / hand length from S2 combined means
IDX = {"male": 73.8, "female": 67.8}          # L: S3 right index finger, crease to tip, mean of 154 M / 262 F
IDX_SD = {"male": 4.2, "female": 4.6}         # L: S3

# bone/segment fractions of hand length (HL) for a male p50 hand; G unless noted
R = dict(MC=0.355, PP=0.205, MP=0.118, DP=0.088)
CREASE0, PIPC, DIPC = 10.0, 2.0, 2.0          # G mm at HL 193: base crease past MCP axis; PIP/DIP crease past the joint
# pulp beyond bone tip is solved so that (tip x - base crease x) = published index crease-to-tip (C)
def finger_model(sex):
    hl = HL50[sex]
    s = hl / 193.0
    bone = {k: R[k] * 193.0 * s for k in R}
    crease0 = CREASE0 * s
    bone_sum = bone["PP"] + bone["MP"] + bone["DP"]
    kf = (IDX[sex] + crease0 - 4.4 * s) / bone_sum    # finger-proportion factor, 1.0 for the male p50 (calc)
    for k in ("PP", "MP", "DP"):
        bone[k] *= kf
    bone_sum = bone["PP"] + bone["MP"] + bone["DP"]
    pulp = IDX[sex] + crease0 - bone_sum
    return bone, crease0, pulp, kf

bm, cm, pm, km = finger_model("male")
bf, cf, pf, kff = finger_model("female")

add("hand_length", "HL", 193, 180, "L", "M", "S1; ANSUR II definition, stylion/wrist crease to middle fingertip (definitions differ between sources, see md)")
add("hand_breadth_metacarpale", "HB", 88, 78, "L", "M", "S1; across the knuckles, metacarpale II to V")
add("palm_length", "HL", round(PL_RATIO * 193, 1), round(PL_RATIO * 180, 1), "C", "M", "S2 combined palm 113.9 / hand 189.3 = 0.602 x HL")
add("hand_circumference_metacarpale", "HB", 212, 187, "G", "M", "constrained so the sex-weighted mean equals S2 combined 203.9")
add("wrist_circumference", "HB", 175, 155, "G", "M", "constrained so the sex-weighted mean equals S2 combined 169.0")
add("wrist_breadth_bistyloid", "HB", 60, 52, "G", "M", "recalled from ANSUR/Garrett; verify in S5/S6")
add("wrist_depth_dorsopalmar", "HB", 44, 38, "G", "D", "ellipse check against circumference; verify in S6")
add("index_finger_length_crease_to_tip", "HL", IDX["male"], IDX["female"], "L", "M", "S3 right-hand means, 416 adults (not a US Army sample)")
add("middle_finger_length_crease_to_tip", "HL", round(IDX["male"] * 1.10, 1), round(IDX["female"] * 1.10, 1), "G", "D", "1.10 x index (recalled)")
add("index_metacarpal_bone_length", "HL", round(bm["MC"], 1), round(bf["MC"], 1), "G", "D", "0.355 x HL (Buchholz-type ratio, recalled)")
add("index_proximal_phalanx_bone", "HL", round(bm["PP"], 1), round(bf["PP"], 1), "G", "D", "joint centre to joint centre, 0.205 x HL x finger factor")
add("index_middle_phalanx_bone", "HL", round(bm["MP"], 1), round(bf["MP"], 1), "G", "D", "0.118 x HL x finger factor")
add("index_distal_phalanx_bone", "HL", round(bm["DP"], 1), round(bf["DP"], 1), "G", "D", "DIP centre to bone tip, 0.088 x HL x finger factor")
add("index_pulp_beyond_bone_tip", "HL", round(pm, 1), round(pf, 1), "C", "D", "solved so crease-to-tip equals S3")
add("index_base_crease_past_mcp_axis", "HL", round(cm, 1), round(cf, 1), "G", "D", "palmar proximal digital crease sits distal to the MCP axis; 10 mm at HL 193")
add("index_tip_x_from_mcp_axis", "HL", round(IDX["male"] + cm, 1), round(IDX["female"] + cf, 1), "C", "D", "crease-to-tip + crease offset; the first CAD used 94")
# skin-surface (palmar crease to crease) segments
add("index_proximal_skin_len", "HL", round(bm["PP"] + PIPC * HL50["male"] / 193 - cm, 1), round(bf["PP"] + PIPC * HL50["female"] / 193 - cf, 1), "C", "D", "base crease to PIP crease")
add("index_middle_skin_len", "HL", round(bm["MP"], 1), round(bf["MP"], 1), "C", "D", "PIP crease to DIP crease (both creases 2 mm past joint)")
add("index_distal_skin_len", "HL", round(IDX["male"] - (bm["PP"] + PIPC * HL50["male"] / 193 - cm) - bm["MP"], 1),
    round(IDX["female"] - (bf["PP"] + PIPC * HL50["female"] / 193 - cf) - bf["MP"], 1), "C", "D", "DIP crease to tip = published total minus the other two")
# widths and depths
add("index_breadth_dip", "HB", 16.8, 14.9, "G", "M", "recalled/estimated; verify in S6 (ANSUR I digit 2 joint breadth)")
add("index_depth_dip", "HB", 12.5, 11.2, "G", "M", "estimate")
add("index_breadth_pip", "HB", 19.5, 17.2, "G", "M", "estimate (project seed assumed 20)")
add("index_depth_pip", "HB", 16.0, 14.4, "G", "M", "estimate")
add("index_breadth_mcp", "HB", 21.5, 19.0, "G", "M", "estimate, lateral width at the MCP joint")
add("index_depth_mcp_dorsal_to_palm", "HB", 26.5, 23.5, "C", "D", "dorsal skin depth + palm skin depth below")
add("index_breadth_midphalanx", "HB", 16.0, 14.2, "G", "M", "estimate")
add("index_depth_midphalanx", "HB", 13.5, 12.2, "G", "M", "estimate")
add("fingertip_breadth", "HB", 15.0, 13.4, "G", "M", "pad breadth at nail base")
add("fingertip_depth", "HB", 10.5, 9.5, "G", "M", "pad depth at nail base")
add("middle_finger_breadth_pip", "HB", 20.1, 17.7, "G", "M", "1.03 x index PIP")
add("thumb_breadth_ip", "HB", 21.6, 19.5, "G", "M", "0.245 x hand breadth")
add("thumb_length_tip_to_web", "HL", round(0.32 * 193, 1), round(0.32 * 180, 1), "G", "M", "0.32 x HL")
# MCP-axis-centred geometry (frame)
add("mcp_axis_to_dorsal_knuckle_skin", "HB", 9.5, 8.5, "G", "D", "metacarpal head radius ~7 + skin/fat ~2.5")
add("mcp_axis_to_palm_skin", "HB", 17.0, 15.0, "G", "D", "palm pad plus flexor sheath under the head")
add("dorsal_skin_to_joint_centre_mcp", "HB", 9.5, 8.5, "G", "D", "same as knuckle skin distance")
add("dorsal_skin_to_joint_centre_pip", "HB", 8.0, 7.2, "G", "D", "half PIP depth")
add("dorsal_skin_to_joint_centre_dip", "HB", 6.2, 5.6, "G", "D", "half DIP depth")
add("mcp_centre_spacing_index_to_middle", "HB", 22.7, 20.3, "C", "D", "(hand breadth - index MCP breadth/2 - 9 mm half little-finger breadth)/3")
add("index_middle_gap_at_rest_prox_phalanx", "FIX", 2.0, 1.5, "G", "D", "spacing minus mean of the two finger breadths; 0 to 6 mm in practice")
add("arch_index_vs_middle_mc_head_dz", "FIX", 1.5, 1.5, "G", "D", "index head lower than middle head, relaxed open hand (0 to 4)")
add("arch_ulnar_mc5_head_dz", "FIX", 10.0, 9.0, "G", "D", "5th head below the 3rd head, relaxed hand; flattens when the hand is spread")
add("wrist_crease_x_from_mcp_axis", "HL", round(-(PL_RATIO * 193 - cm), 1), round(-(PL_RATIO * 180 - cf), 1), "C", "D", "-(palm length - crease offset); old CAD used -110")
add("thumb_cmc_x", "HL", round(-(PL_RATIO * 193 - cm) + 30, 1), round(-(PL_RATIO * 180 - cf) + 30, 1), "G", "D", "CMC1 about 30 mm distal to the wrist crease")
add("thumb_cmc_y_toward_thumb", "HB", 25.0, 22.0, "G", "D", "radial of the index metacarpal axis")
add("thumb_cmc_z", "FIX", -8.0, -7.0, "G", "D", "palmar of the finger centreline")
add("web_crotch_x", "HL", -23.0, -21.5, "G", "D", "first web crotch near the metacarpal neck")
add("thumb_index_tip_span_max", "HL", round(0.80 * 193, 1), round(0.80 * 180, 1), "G", "M", "0.80 x HL; wide uncertainty")

SOFT_RANGE = {  # FIX variables: +- half range for p5/p95
    "index_middle_gap_at_rest_prox_phalanx": 2.0, "arch_index_vs_middle_mc_head_dz": 1.2,
    "arch_ulnar_mc5_head_dz": 2.5, "thumb_cmc_z": 2.0}


def block(sex):
    out = {p: {} for p in PCT}
    for i, p in enumerate(PCT):
        sl = ANCHOR[sex]["HL"][i] / HL50[sex]
        sb = ANCHOR[sex]["HB"][i] / HB50[sex]
        for name, (scale, m, f, tag, kind, basis) in V.items():
            v = m if sex == "male" else f
            if name == "hand_length":
                out[p][name] = float(ANCHOR[sex]["HL"][i])
            elif name == "hand_breadth_metacarpale":
                out[p][name] = float(ANCHOR[sex]["HB"][i])
            elif scale == "HL":
                out[p][name] = round(v * sl, 1)
            elif scale == "HB":
                out[p][name] = round(v * sb, 1)
            else:
                d = SOFT_RANGE.get(name, 0.0) * (i - 1)
                out[p][name] = round(v + d, 1)
    return out

SOURCES = [
 {"id": "S1", "name": "Hand size chart computed from the ANSUR II public CSVs (secondary; site says within 1 mm of the Gordon tables)", "url": "https://madegooddesigns.com/tools/hand-size-chart/", "verified": "web search summary; page not opened"},
 {"id": "S2", "name": "ANSUR II combined means (hand length 189.3, breadth 85.0, hand circ 203.9, wrist circ 169.0, palm length 113.9)", "url": "https://www.sota2.com/research/sota/hand-anthropometry-on-ansur-ii-combined-male-and-female", "verified": "web search summary; page not opened"},
 {"id": "S3", "name": "Lolli et al. 2017 Proc R Soc B, index finger length 73.8 (SD 4.2) M, 67.8 (SD 4.6) F, 154 M + 262 F", "url": "https://pmc.ncbi.nlm.nih.gov/articles/PMC5489719/table/RSPB20170356TB1", "verified": "web search summary; table not opened"},
 {"id": "S4", "name": "Buchholz, Armstrong & Goldstein 1992, Ergonomics 35(3):261-273; hand-length regressions explain 49-99 % of segment length", "url": "https://scilit.com/publications/87e544463559ff8d26576350c978e2b0", "verified": "abstract only via search; coefficients NOT read"},
 {"id": "S5", "name": "Gordon et al. 2014, ANSUR II methods and summary statistics, NATICK/TR-15/007 (DTIC ADA611869)", "url": "https://apps.dtic.mil/sti/pdfs/ADA611869.pdf", "verified": "NOT opened (host not allowed)"},
 {"id": "S6", "name": "Greiner 1991, Hand anthropometry of US Army personnel, NATICK/TR-92/011 (ANSUR I, digit joint breadths)", "url": "https://apps.dtic.mil/sti/pdfs/ADA244533.pdf", "verified": "NOT opened (host not allowed)"},
 {"id": "S7", "name": "Garrett 1971, The adult human hand, Human Factors 13(2):117-131", "url": "https://www.sciencegate.app/document/10.1177/001872087101300204", "verified": "NOT opened"},
 {"id": "S8", "name": "Cuff pressure algometry review for soft exoskeletons: discomfort 16-34 kPa, pain 20-27, unbearable <40 kPa (circumferential)", "url": "https://pubmed.ncbi.nlm.nih.gov/29412078/", "verified": "search summary; carried over from study/seed.md"},
 {"id": "S9", "name": "Pressure and thermal discomfort thresholds for therapeutic gloves, pilot study: finger 188 kPa, palm 200 kPa (secondary quote)", "url": "https://www.lidsen.com/journals/icm/icm-04-03-053", "verified": "search summary; page not opened"},
 {"id": "S10", "name": "Finger-pad contact mechanics under compressive load, J R Soc Interface 2017 (RSIF20160935): E 28.6 and 27.7 kPa, ridge layer 108-134 kPa", "url": "https://pmc.ncbi.nlm.nih.gov/articles/PMC5332579", "verified": "search summary; exact article attribution not opened"},
 {"id": "S11", "name": "Cadaveric DIP vs PIP flexion: slope 0.692 (SD 0.358), r 0.979, J Orthop Surg Res 2008;3:27", "url": "https://link.springer.com/doi/10.1186/1749-799X-3-27", "verified": "search summary; page not opened"},
 {"id": "S12", "name": "Normative active finger ROM, Indian adults: index MCP 86.0 (SD 9.2), PIP 97.2 (16.9), DIP 81.6 (13.9) flexion", "url": None, "verified": "search summary only; paper not identified (candidate https://pmc.ncbi.nlm.nih.gov/articles/PMC5987966, unconfirmed)"},
 {"id": "S13", "name": "Very-high-frequency ultrasound skin thickness, Chinese adults (forearm about 1.7 mm full skin)", "url": "https://qims.amegroups.org/article/view/137923/html", "verified": "search summary; page not opened"},
 {"id": "S14", "name": "Project study seed.md: 8 kPa continuous design limit, 16 kPa during a drive, nail-bed pain threshold 615 kPa (source URL not kept in the repo)", "url": None, "verified": "carried over, not re-verified"},
]

CORR = {  # Pearson r of each variable with hand length, within sex. ALL (guess): ansur_stats.py replaces them.
 "palm_length": 0.85, "index_finger_length_crease_to_tip": 0.82, "middle_finger_length_crease_to_tip": 0.85,
 "index_metacarpal_bone_length": 0.80, "index_proximal_phalanx_bone": 0.78, "index_middle_phalanx_bone": 0.72, "index_distal_phalanx_bone": 0.62,
 "hand_breadth_metacarpale": 0.55, "hand_circumference_metacarpale": 0.60, "wrist_circumference": 0.50, "wrist_breadth_bistyloid": 0.50, "wrist_depth_dorsopalmar": 0.40,
 "index_breadth_dip": 0.40, "index_breadth_pip": 0.45, "index_breadth_mcp": 0.45, "index_breadth_midphalanx": 0.40, "fingertip_breadth": 0.40, "thumb_breadth_ip": 0.45,
 "thumb_length_tip_to_web": 0.70, "index_depth_dip": 0.30, "index_depth_pip": 0.35, "mcp_axis_to_dorsal_knuckle_skin": 0.30, "soft_tissue_thickness": 0.10}
CORR_HB = {"index_breadth_dip": 0.55, "index_breadth_pip": 0.60, "index_breadth_mcp": 0.65, "index_breadth_midphalanx": 0.55, "wrist_circumference": 0.75,
           "wrist_breadth_bistyloid": 0.70, "hand_circumference_metacarpale": 0.90, "thumb_breadth_ip": 0.55}

DATA = {
 "units": "mm", "angles": "deg", "force": "N", "pressure": "kPa",
 "frame": "x along index finger from the MCP flexion axis (+ toward fingertip), y toward the thumb, z up from the finger centreline; right hand, palm down, extended finger",
 "percentile_set": [5, 50, 95],
 "percentile_meaning": "size set: hand length and hand breadth are the published 5/50/95; lengths scale with hand length, breadths/depths/circumferences with hand breadth. Not the marginal percentile of each variable.",
 "tags": "L = looked up (see sources, mostly secondary or search-summary level), C = calc, G = guess (recalled or estimated, unverified)",
 "male": block("male"), "female": block("female"),
 "variable_meta": {n: {"scale": v[0], "p50_male": v[1], "p50_female": v[2], "tag": v[3], "kind": {"M": "measured_in_survey", "D": "derived"}[v[4]], "basis": v[5]} for n, v in V.items()},
 "finger_model": {"male": {"bone": {k: round(v, 1) for k, v in bm.items()}, "finger_factor": round(km, 4)}, "female": {"bone": {k: round(v, 1) for k, v in bf.items()}, "finger_factor": round(kff, 4)},
                  "fraction_of_hand_length_male_p50": {k: round(bm[k] / 193, 3) for k in bm}, "tag": "G (fractions), C (factor)"},
 "joint_rom_active_deg": {
   "index_MCP_flexion": {"mean": 86.0, "sd": 9.2, "design_range": [0, 90], "tag": "L S12 (mean) / G (design range)"},
   "index_MCP_extension_active": {"design_range": [0, 20], "tag": "G"},
   "index_MCP_abduction_adduction": {"design_range": [-15, 20], "tag": "G"},
   "index_PIP_flexion": {"mean": 97.2, "sd": 16.9, "design_range": [0, 100], "tag": "L S12 / G"},
   "index_DIP_flexion": {"mean": 81.6, "sd": 13.9, "design_range": [0, 80], "tag": "L S12 / G"},
   "index_DIP_extension_active": {"design_range": [0, 5], "tag": "G"},
   "ratio_MCP_PIP_DIP_cadaver": "1 : 2.1 : 1.5 (search summary, source not pinned) tag G"},
 "coupling": {"DIP_over_PIP_slope_cadaver": 0.692, "sd": 0.358, "r": 0.979, "tag": "L S11", "classic_rule": 0.667, "classic_rule_tag": "G (recalled; DIP = 2/3 PIP)", "use": "DIP = 0.67 x PIP in the model; DIP is free when the fingertip presses a surface"},
 "soft_tissue_mm": {
   "dorsal_hand_skin": {"p50": 1.2, "range": [0.8, 1.8], "tag": "G; general skin 0.5-4 mm and forearm 1.7 mm full skin (L S13)"},
   "dorsal_hand_subcutaneous": {"p50": 2.2, "range": [1.0, 4.0], "tag": "G"},
   "dorsal_hand_skin_plus_fat_total": {"p50": 3.4, "range": [2.0, 5.5], "tag": "C of the two rows above"},
   "dorsal_finger_skin_plus_fat_over_phalanx": {"p50": 2.5, "range": [1.5, 3.5], "tag": "G"},
   "dorsal_skin_plus_fat_over_joint": {"p50": 2.0, "range": [1.2, 3.0], "tag": "G"},
   "palm_skin_plus_fat": {"p50": 5.0, "range": [3.0, 8.0], "tag": "G"},
   "finger_pulp_thickness_distal_pad": {"p50": 6.0, "range": [4.5, 8.0], "tag": "G; ultrasound studies exist but no number was read"}},
 "fingertip_pad": {
   "effective_modulus_kPa": {"value": 28, "range": [27.7, 28.6], "tag": "L S10 (secant modulus, Poisson 0.5, 30/45 deg indenter)"},
   "ridge_layer_modulus_kPa": {"value": 120, "range": [108, 134], "tag": "L S10"},
   "uniform_compression_stiffness_N_per_mm": {"value": 0.7, "tag": "C: E x A / t = 28 kPa x 150 mm2 / 6 mm; real pad stiffens with load, so 0.7 is the small-load value"}},
 "contact_pressure_kPa": {
   "capillary_closing_rule": {"value": 4.3, "tag": "G (recalled 32 mmHg, Landis); not re-verified"},
   "design_continuous_limit": {"value": 8, "tag": "G (project design target, S14; not a published threshold)"},
   "design_short_burst_limit_le_5s": {"value": 16, "tag": "G (S14)"},
   "circumferential_cuff_discomfort_band": {"value": [16, 34], "tag": "L S8"},
   "circumferential_cuff_pain_band": {"value": [20, 27], "tag": "L S8"},
   "circumferential_cuff_unbearable_below": {"value": 40, "tag": "L S8"},
   "hand_discomfort_threshold_finger": {"value": 188, "tag": "L S9 (local, small contact, arthritis pilot; secondary quote)"},
   "hand_discomfort_threshold_palm": {"value": 200, "tag": "L S9"},
   "nail_bed_pressure_pain_threshold": {"value": 615, "tag": "L S14 (carried over, not re-verified)"},
   "dorsal_hand_pressure_pain_threshold_1cm2_probe": {"value": None, "tag": "NOT FOUND. No dorsal-hand kPa value was located; do not use a number until Fischer 1987 or a dorsal-hand algometry study is read. Use the 8 kPa design limit."}},
 "correlations": {"with": "hand_length", "scope": "within sex", "tag": "G for every value (ANSUR II CSV could not be downloaded). Run ansur_stats.py to replace with computed r.",
                  "r_with_hand_length": CORR, "r_with_hand_breadth": CORR_HB},
 "sizing": {
   "default_model": "male p50 (hand length 193, hand breadth 88)",
   "two_ruler_measurements": ["hand_length: wrist crease to the tip of the middle finger, hand flat, palm up", "hand_breadth: across the knuckle heads of the index and little fingers (metacarpale II to V), hand flat"],
   "length_rule": "L = L50 x (HL_forest / 193). Segment lengths: Buchholz hand-length regressions explain 49-99 % of segment variance (L S4); our r values are guesses.",
   "breadth_rule": "W = W50 x (HB_forest / 88) as the starting point; if Forest can read a finger width with a ruler, overwrite the PIP and DIP widths with the measured numbers.",
   "shrunk_alternative": "W = W50 + r x (sigma_W / sigma_HB) x (HB - HB50); with r about 0.55 to 0.65 (guess) this gives about 0.6 of the isometric slope",
   "why_these_two": "hand length carries every length and the finger reach (r 0.7 to 0.85, guess); hand breadth carries wrist and finger widths (r 0.55 to 0.9, guess). Wrist circumference is the better predictor of wrist size but needs a tape."},
 "sources": SOURCES,
}

if __name__ == "__main__":
    json.dump(DATA, open(os.path.join(HERE, "hand_data.json"), "w"), indent=1)
    m = DATA["male"]["p50"]
    for k in ("hand_length", "index_finger_length_crease_to_tip", "index_tip_x_from_mcp_axis", "index_proximal_phalanx_bone",
              "index_middle_phalanx_bone", "index_distal_phalanx_bone", "index_pulp_beyond_bone_tip", "wrist_crease_x_from_mcp_axis",
              "index_proximal_skin_len", "index_middle_skin_len", "index_distal_skin_len"):
        print(k, m[k], DATA["female"]["p50"][k])
