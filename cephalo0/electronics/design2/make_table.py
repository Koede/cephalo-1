"""Builds the criteria tables of the report: criterion, stage 6 value, now (v3, stage 7), verdict.
Stage 6 = baseline/sims_out_v2/*.json (unchanged copies of the stage 6 results made before the v3 re-runs) and baseline/pcb_v2/*; now = sims/out/*.json, avionics_sims/out/*.json, boards/*.
python3 make_table.py   -> criteria_table.md (the full table) and criteria_table_changed.md (only the rows that changed: verdict or number), and, if cephalo0-power2.md has the markers
<!--TABLE-->...<!--/TABLE--> (full table) and <!--TABLE_CHANGED-->...<!--/TABLE_CHANGED--> (changed rows), they are filled in.
Rules kept from stage 6: a criterion is never edited to pass; a line that was added or changed after a result is its own row, labelled."""
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
rd = lambda *p: json.load(open(os.path.join(HERE, *p))) if os.path.exists(os.path.join(HERE, *p)) else None
B6 = lambda n: rd("baseline", "sims_out_v2", n + ".json")
B1 = lambda n: rd("baseline", "sims_out", n + ".json")
N = lambda n: rd("sims", "out", n + ".json") or rd("avionics_sims", "out", n + ".json")
PF = lambda ok: "pass" if ok else "FAIL"


def g(res, path):
    for p in path.split("/"):
        if res is None:
            return None
        res = res.get(p) if isinstance(res, dict) else None
    return res


# numbers shown with the verdict: (sim, criterion starts with) -> (results path stage 6, results path now, format)
NUM = {
    ("s1_powerup", "precharge peak current"): ("i_precharge_peak_A", "i_precharge_peak_A", "{:.2f} A"),
    ("s1_powerup", "main switch closed"): ("t_main_switch_closed_ms", "t_main_switch_closed_ms", "{:.1f} ms"),
    ("s1_powerup", "peak current after close"): ("i_after_close_peak_A", "i_after_close_peak_A", "{:.1f} A"),
    ("s1_powerup", "ESC 12 V rail"): ("v12_max_V", "v12_max_V", "{:.2f} V"),
    ("s1_powerup", "ESC 3.3 V rail"): ("v3v3_max_V", "v3v3_max_V", "{:.2f} V"),
    ("s1_powerup", "energy per precharge"): ("e_per_resistor_J", "e_per_resistor_J", "{:.3f} J"),
    ("s1_powerup_soc100", "main switch closed"): ("t_main_switch_closed_ms", "t_main_switch_closed_ms", "{:.1f} ms"),
    ("s1_powerup_soc100", "peak current after close"): ("i_after_close_peak_A", "i_after_close_peak_A", "{:.1f} A"),
    ("s1_powerup_soc100", "energy per precharge"): ("e_per_resistor_J", "e_per_resistor_J", "{:.3f} J"),
    ("s5_servo_stall", "idle:"): ("idle/v3v3_min_V", "idle/v3v3_min_V", "3.3 V min {:.3f} V"),
    ("s5_servo_stall", "power-up: hot-swap inrush"): ("idle/i_powerup_inrush_per_ring_A", "idle/i_powerup_inrush_per_ring_A", "{:.2f} A per ring (peak)"),
    ("s5_servo_stall", "CRITERION CHANGED"): ("idle/i_powerup_per_ring_1ms_mean_A", "idle/i_powerup_per_ring_1ms_mean_A", "{:.2f} A per ring (1 ms mean)"),
    ("s5_servo_stall", "one big stall: V12"): ("one/v12_min_V", "one/v12_min_V", "{:.2f} V"),
    ("s5_servo_stall", "one big stall: 3.3 V"): ("one/v3v3_min_V", "one/v3v3_min_V", "{:.3f} V"),
    ("s5_servo_stall", "six stalled: 3.3 V"): ("six/v3v3_min_V", "six/v3v3_min_V", "{:.3f} V min"),
    ("s8_short", "c_12V_rail: 3.3 V"): ("c_12V_rail/v3v3_min_V", "c_12V_rail/v3v3_min_V", "{:.3f} V min"),
    ("s9_bms_cutoff", "after the trip the ESC logic"): ("logic_down_after_trip_ms", "logic_outage_ms", "logic outage {:.1f} ms"),
    ("s2_hover", "pack current within"): ("i_pack_mean_A", "i_pack_mean_A", "{:.1f} A"),
    ("s2_hover", "bus >= 26.4"): ("v_bus_min_V", "v_bus_min_V", "{:.2f} V"),
    ("s2_hover", "duty headroom"): ("mod_max_B", "mod_max_B", "mod {:.3f}"),
    ("s4_decel", "b_bms_charge_oc_trip_at_25A: bus peak <= 36"): ("b_bms_charge_oc_trip_at_25A/v_bus_peak_V", "b_bms_charge_oc_trip_at_25A/v_bus_peak_V", "{:.1f} V"),
    ("s_ringfeed", "ring-feed inrush per ring"): ("dvdt_3000/i_per_ring_peak", "dvdt_3000/i_per_ring_peak", "{:.2f} A per ring (peak)"),
    ("s_ringfeed", "CRITERION CHANGED"): ("dvdt_3000/i_per_ring_1ms_mean_peak", "dvdt_3000/i_per_ring_1ms_mean_peak", "{:.2f} A per ring (1 ms mean)"),
    ("s_logic_sag", "caseA"): (None, None, ""),
}
# notes that go with a verdict (one sentence each, plain)
NOTES = {
    ("s_ringfeed", "ring-feed inrush per ring"): "FIXED only as a side effect: the ring-feed limit is now 5.5 A (was 10 A) and it clips the 10 to 20 us turn-on spike of the behavioural eFuse (7.2 A); the 1 ms mean (0.25 A per ring) did not change",
    ("s5_servo_stall", "power-up: hot-swap inrush"): "FIXED only as a side effect: hot-swap limit now 5.5 A (was 10 A) clips the same model spike; the 1 ms mean (0.25 A) did not change",
    ("s1_powerup", "main switch closed"): "still inside 150 ms [assumed]: the two 200 uF hold-up banks slow the precharge, 20 ms of margin are left",
    ("s1_powerup", "energy per precharge"): "still inside 0.3 J [assumed pulse rating]: the hold-up banks add energy, 0.26 J of 0.3 J",
    ("s1_powerup_soc100", "main switch closed"): "same cause as S1",
    ("s1_powerup_soc100", "energy per precharge"): "same cause as S1: 0.27 J of 0.3 J",
    ("s9_bms_cutoff", "after the trip the ESC logic"): "FIXED by the hold-up path (200 uF behind a diode); S9 itself runs a start SOC of 0.25 and a trip level of 3.5 V per cell as scenario knobs (see the parameter row)",
}
NOT_RERUN = {
    "s_a2_adc": "flight board only, nothing in design2 changes it", "s_a3_buses": "flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7",
    "s_a5_imu_noise": "flight and sensor boards only", "s_imu_mount": "sensor board only",
}
rows = []                  # (sim, criterion, stage 6, now, verdict, changed)


def add(sim, crit, v6, now, verdict, changed=None):
    if changed is None:
        changed = not verdict.startswith(("pass, unchanged", "FAIL, unchanged", "not rerun", "unchanged"))
    rows.append((sim, crit, v6, now, verdict, changed))


def fmt(res, path, f):
    v = g(res, path) if path else None
    return f.format(v) if isinstance(v, (int, float)) and f else None


def crit_map(d):
    """key -> (ok, full text); a criterion whose text differs from the stage 6 text only in the last parenthesis (a test condition such as 'hot-swap limit 5.5 A') is the same criterion"""
    out = {}
    for c in (d["criteria"] if d else []):
        k = c["text"].split(" (")[0] if (" (" in c["text"] and c["text"].split(" (")[0] not in out) else c["text"]
        out[k] = (c["ok"], c["text"])
    return out


def note_for(sim, t):
    for (s, p), n in NOTES.items():
        if s == sim and t.startswith(p):
            return n
    return None


def compare(sim, b6, n):
    """stage 6 (b6) against now (n) for one sim json"""
    bt, nt = crit_map(b6), crit_map(n)
    for key, (ok, text6) in bt.items():
        k = [kk for kk in NUM if kk[0] == sim and key.startswith(kk[1]) and NUM[kk][2]]
        vb = vn = None
        if k:
            pb, pn, f = NUM[k[0]]
            vb, vn = fmt(b6.get("results"), pb, f), fmt(n.get("results"), pn, f)
        sb = PF(ok) + (f" ({vb})" if vb else "")
        if key in nt:
            now_ok, textn = nt[key]
            sn = PF(now_ok) + (f" ({vn})" if vn else "")
            base = "pass, unchanged" if ok and now_ok else "FAIL, unchanged" if (not ok and not now_ok) else "FIXED in v3" if now_ok else "REGRESSED in v3"
            if textn != text6:
                base += " (condition text changed: " + textn[len(key):].strip() + ")" if textn.startswith(key) else " (text reworded)"
            nn = note_for(sim, key)
            verdict = base + (": " + nn if nn else "")
            changed = (not base.startswith(("pass, unchanged", "FAIL, unchanged"))) or (vb != vn and bool(vb) and bool(vn)) or textn != text6
            add(sim, textn, sb, sn, verdict, changed)
        else:
            add(sim, text6, sb, "removed", "criterion text changed or removed in v3 (the rewritten line is listed as 'new line')", True)
    for key, (ok, textn) in nt.items():
        if key not in bt:
            k = [kk for kk in NUM if kk[0] == sim and key.startswith(kk[1]) and NUM[kk][2]]
            vn = fmt(n.get("results"), NUM[k[0]][1], NUM[k[0]][2]) if k else None
            lab = "LABELLED CHANGE (line added or reworded after a result)" if textn.startswith(("CRITERION CHANGED", "design2")) else "new line in v3" + (" (labelled, added after seeing a result)" if textn.startswith("[new in v3") else "")
            add(sim, textn, "-", PF(ok) + (f" ({vn})" if vn else ""), f"{lab}: " + ("pass" if ok else "FAIL"), True)


# ---------------------------------------------------------------------------------------------- 1. sims that exist in stage 6
order = ["s1_powerup", "s1_powerup_soc100", "s1b_precharge_exit", "s2_hover", "s3_spoolup", "s4_decel", "s5_servo_stall", "s6_ring_dropout", "s7_signal_integrity", "s7b_servo_bus_od", "s8_short", "s9_bms_cutoff",
         "s_ocbrk", "s_ringfeed", "s_logic_sag", "s_pack", "s_a1_power", "s_a4_kill"]
for sim in order:
    b6, n = B6(sim), N(sim)
    if b6 is None:
        b6 = B1(sim)
    if b6 is None:
        continue
    if n is None:
        add(sim, "(sim not run in v3)", "-", "not run", "NOT RUN", True)
        continue
    compare(sim, b6, n)
for sim, why in NOT_RERUN.items():
    b = B1(sim)
    if b:
        for c in b["criteria"]:
            add(sim, c["text"], PF(c["ok"]) + " (stage 3/4 value)", "not rerun", "unchanged by v3 (" + why + ")", False)
# the stage 6 thermal sim and the retired solenoid sim
b6 = B6("s_thermal")
if b6:
    n3 = N("s_thermal3")
    for c in b6["criteria"]:
        t = c["text"]
        hit = [x for x in (n3["criteria"] if n3 else []) if x["text"].startswith("hover held for ever") and t.startswith("hover steady state")]
        add("s_thermal (stage 6) -> s_thermal3", t, PF(c["ok"]), (PF(hit[0]["ok"]) + " (same line kept in s_thermal3)") if hit else "see s_thermal3 rows", "superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path", True)
b6 = B6("s_sol")
if b6:
    for c in b6["criteria"]:
        add("s_sol (retired)", c["text"], PF(c["ok"]), "retired", "RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/)", True)

# ---------------------------------------------------------------------------------------------- 2. sims new in v3
for sim in ("s_standup_supply", "s_uv_estimator", "s_lockin", "s_holdup", "s_thermal3"):
    n = N(sim)
    if n is None:
        add(sim, "(not run)", "-", "not run", "NOT RUN", True)
        continue
    for c in n["criteria"]:
        t = c["text"]
        lab = "new" + (", labelled (added in v3 after the first result or a bound, not a stage 6 line)" if t.startswith("[new in v3") else "")
        if sim == "s_uv_estimator" and t.startswith(("P0", "P1")):
            lab = "new, comparison row: the policy is expected to FAIL (it is the reason for the estimator)"
        add(sim, t, "-", PF(c["ok"]), f"{lab}: " + ("pass" if c["ok"] else "FAIL"), True)
n = N("s_standup_current")
if n:
    sy = n["sync"]
    pk = sy["up"]["board_12V_peak_A"]
    add("s_standup_current", "plant peak 12 V current of rotor board A and B in the stand-up (reported, not judged; sync variant)", "-", "board A %.2f A, board B %.2f A peak (up)" % (pk["A"], pk["B"]), "new, information", True)
n = N("s_budget")
if n:
    add("s_budget", "torque-limited budget 8.5 A against the two-arm sum at the limits (%.2f A), the buck (12 A), the ring (5.5 A hot-swap)" % n["board_two_arms_at_limit_A"], "stall sum 13.8 A (stage 6: 11 A budget)", "budget 8.5 A, margin over the sum at the limits only %.1f %%" % (100 * (n["budget_margin_over_two_arms_at_limit"] - 1)), "new, information: the budget has almost no slack over two arms at their torque limit", True)

# ---------------------------------------------------------------------------------------------- 3. non-sim checks
cross = rd("pin_crosscheck.json")
add("pin_crosscheck", f"firmware pins against the schematic nets, {cross['n_checks']} checks, 0 undocumented differences", "221 checks: 214 ok, 7 documented changes, 0 fail", f"{cross['n_checks']} checks: {cross['n_ok']} ok, {cross['n_change']} documented changes, {cross['n_fail']} fail",
    "pass: 3 more documented changes (EN_SOL, PARK_A_IN, PARK_A_OUT removed)" if cross["n_fail"] == 0 else "FAIL", True)
fit6, fit = rd("baseline", "pcb_v2", "fit_report_v2.json"), rd("boards", "fit_report.json")
for b, v in fit.items():
    v6 = fit6[b]
    add("fitcheck", f"{b} board area fits the volume: fill <= 1.0 (stage 6 pad rule)", f"{PF(v6['fits_area'])} (fill {v6['fill_fraction']})", f"{PF(v.get('fill_fraction_stage6_pad_rule', v['fill_fraction']) <= 1.0)} (fill {v.get('fill_fraction_stage6_pad_rule', v['fill_fraction'])})",
        "pass, unchanged" if v6["fits_area"] and v.get("fill_fraction_stage6_pad_rule", v["fill_fraction"]) <= 1.0 else ("FAIL in v3: " + v["outline"] if v6["fits_area"] else "FIXED in v3 by the larger box: " + v["outline"]), None)
    if "fill_fraction_stage6_pad_rule" in v and abs(v["fill_fraction_stage6_pad_rule"] - v["fill_fraction"]) > 1e-9:
        add("fitcheck", f"{b} board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0", "-", f"{PF(v['fits_area'])} (fill {v['fill_fraction']})",
            "LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here)", True)
    add("fitcheck", f"{b} height: parts on both sides + 1.6 mm board <= inside height", f"{PF(v6['fits_height'])} (needs {v6['height_needed_mm']} of {v6['height_reserved_mm']} mm)", f"{PF(v['fits_height'])} (needs {v['height_needed_mm']} of {v['height_reserved_mm']} mm)",
        ("pass, unchanged" if v6["fits_height"] and v["fits_height"] else "FAIL, unchanged" if (not v6["fits_height"] and not v["fits_height"]) else "FIXED in v3" if v["fits_height"] else "REGRESSED in v3") +
        ((": body3 inside height 11.6 mm; bank cans on top + parts on the bottom need 13.35 mm; a 16.4 mm housing (13.4 mm inside) fits with 0.05 mm to spare") if b == "esc" else ""), None)
hv = rd("fit_body2", "housing_vs_esc.json")
for k6, k in (("v2_needed_58.5x49.9x14.6", "v3_recommended_58.5x49.9x16.4"),):
    v6, v = hv[k6], hv[k]
    lim = lambda v: v["min_distance_housing_to_box_mm"] >= 10 and v["margin_to_inner_shell_148.8_body3_mm"] >= 1.0
    add("fit_body2 (body_housings copy)", "lock-bolt housings of all four arms at least 10 mm from the ESC box; box far top corner at least 1 mm inside the shell 148.8 mm (body3); limits are my own [assumed]",
        f"{PF(v6['min_distance_housing_to_box_mm'] >= 10 and v6['margin_to_inner_shell_148.8_body3_mm'] >= 1.0)} at 14.6 mm ({v6['min_distance_housing_to_box_mm']} mm; {v6['margin_to_inner_shell_148.8_body3_mm']} mm to the shell; {v6['gap_to_tray_z29.5_mm']} mm to the tray)",
        f"{PF(lim(v))} at 16.4 mm ({v['min_distance_housing_to_box_mm']} mm; {v['margin_to_inner_shell_148.8_body3_mm']} mm to the shell; {v['gap_to_tray_z29.5_mm']} mm to the tray)", "pass, unchanged: the taller box eats 0.3 mm of the shell margin and 1.8 mm of the tray gap", True)
    add("fit_body2 (body_housings copy)", "same, against the inner shell radius 148.3 mm that cephalo0-power2.md stage 6 used (info line, shell number of body2)", f"margin {v6['margin_to_inner_shell_148.3_mm']} mm", f"margin {v['margin_to_inner_shell_148.3_mm']} mm",
        "info: %s the 1 mm limit against 148.3 mm; body3 says 148.8 mm, the line above uses it" % ("meets" if v["margin_to_inner_shell_148.3_mm"] >= 1.0 else "does NOT meet"), True)
pc6, pc = rd("baseline", "pcb_v2", "drc_report.json"), rd("boards", "esc", "drc_report.json")
add("esc pcb (pcbnew)", "ESC placement fits the reserved outline and has no own-DRC violations", f"{PF(pc6['fits_reserved_outline'])} (reserved outline too small: needed 55.5 x 46.9; {pc6['n_violations']} violations; shelf packer, one side, no tracks)",
    f"{PF(pc['fits_reserved_outline'] and pc['n_violations'] == 0)} ({pc['outline_needed_mm']} mm, {pc['n_parts']} parts, both sides, {pc['n_violations']} violations)",
    "FIXED in v3 by a placement on the real outline with keep-outs, in the 16.4 mm housing; in the 14.6 mm housing it does NOT fit (cases in drc_report.json); NO signal routing, the kicad DRC engine was not run", True)
for b in ("esc", "rotor", "power", "bms"):
    bs = rd("boards", b, "build_summary.json")
    add("boards", f"{b}: own ERC errors 0 and KiCad netlist equals the SPICE netlist", "pass (0 errors, consistent)", f"{PF(bs.get('erc_errors') == 0 and bs.get('consistent'))} (ERC {bs.get('erc_errors')} errors, consistent {bs.get('consistent')}, {bs['parts']} parts)",
        "pass, unchanged", False)

# ---------------------------------------------------------------------------------------------- 4. parameters and decisions that changed (each its own line)
s1b = N("s1b_precharge_exit")["results"]
s1 = N("s1_powerup")["results"]
add("s1_powerup", "PARAMETER (unchanged): BMS precharge-exit threshold VPRE 1.0 V", "1.0 V", "1.0 V",
    f"NOT CHANGED, but the close time moved: {s1['t_main_switch_closed_ms']:.0f} ms (was 92.8) because of the 2 x 200 uF hold-up banks; at VPRE 1.0 V the close inrush at SOC 100 is {s1b['VPRE_1.0']['i_after_close_peak_A']:.1f} A; VPRE 0.5 V no longer closes within the 150 ms run (S1b FAIL); VPRE 1.5 V gives {s1b['VPRE_1.5']['i_after_close_peak_A']:.1f} A [sim]", True)
add("s7_signal_integrity", "PARAMETER (unchanged): servo bus pull-up and type", "open drain, 1 k", "open drain, 1 k", "unchanged; 4.7 k and 2.2 k still fail the rise time (S7b)", False)
r9 = N("s9_bms_cutoff")["results"]
add("s9_bms_cutoff", "PARAMETER (scenario, not the BMS design level): start SOC and trip level per cell", "SOC 0.3, 3.55 V", f"SOC {r9['soc0_used']}, {r9['uvc_used']} V",
    "scenario knob: the co-simulation stops at the BMS close for the first scenarios (ngspice); the trip level forces a hard trip at hover; the BMS design level is 2.8 V per cell loaded", True)
r = N("s_uv_estimator")["results"]
add("s_pack / power board / flight board", "DECISION (not a criterion): the UV warning", "27.04 V falling at the power board; proposal 28.0 V not built", f"27.04 V hardware stays; flight-board estimate with T_WARN {r['P2_T_WARN_s']} s (first percentile {r['monte_carlo']['P2']['p01_s']:.0f} s)",
    "CHANGED in v3: the 28 V proposal is dropped (a voltage-only threshold cannot give 60 s for every pack: s_uv_estimator P0 and P1 rows); the estimate gives up %.0f s of flight on average [sim, sigmas assumed]" % r["flight_time_given_up_s"], True)

# ---------------------------------------------------------------------------------------------- output
HEAD = ["| sim | criterion | stage 6 | now (v3) | verdict |", "|---|---|---|---|---|"]


def table(rs):
    return "\n".join(HEAD + ["| " + " | ".join(str(x).replace("|", "/") for x in r[:5]) + " |" for r in rs])


full = table(rows)
chg = table([r for r in rows if r[5]])
open(os.path.join(HERE, "criteria_table.md"), "w").write(full + "\n")
open(os.path.join(HERE, "criteria_table_changed.md"), "w").write(chg + "\n")
cnt = {}
for r in rows:
    key = r[4].split(":")[0].split(" (")[0]
    cnt[key] = cnt.get(key, 0) + 1
print(len(rows), "rows,", sum(r[5] for r in rows), "changed;", cnt)
rp = os.path.join(HERE, "cephalo0-power2.md")
if os.path.exists(rp):
    t = open(rp).read()
    for mk, body in (("TABLE", full), ("TABLE_CHANGED", chg)):
        if f"<!--{mk}-->" in t:
            t = re.sub(rf"<!--{mk}-->.*?<!--/{mk}-->", lambda m: f"<!--{mk}-->\n" + body + f"\n<!--/{mk}-->", t, flags=re.S)
            print("table written into", rp, mk)
    open(rp, "w").write(t)
