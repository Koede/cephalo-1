"""Builds the ONE table of the report (criterion, stage 3/4 value, now, verdict) from baseline/sims_out/*.json (stage 3/4 results, unchanged copies) and sims/out/*.json and avionics_sims/out/*.json (design2).
python3 make_table.py   -> criteria_table.md (the table) and, if cephalo0-power2.md has the markers <!--TABLE-->...<!--/TABLE-->, the table is written between them."""
import glob
import json
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
B = lambda n: json.load(open(os.path.join(HERE, "baseline", "sims_out", n + ".json"))) if os.path.exists(os.path.join(HERE, "baseline", "sims_out", n + ".json")) else None
N = lambda n: (json.load(open(os.path.join(HERE, "sims", "out", n + ".json"))) if os.path.exists(os.path.join(HERE, "sims", "out", n + ".json"))
               else (json.load(open(os.path.join(HERE, "avionics_sims", "out", n + ".json"))) if os.path.exists(os.path.join(HERE, "avionics_sims", "out", n + ".json")) else None))
PF = lambda ok: "pass" if ok else "FAIL"

# numbers shown with the verdict: (sim, criterion starts with) -> (key path in results for stage 3/4, key path for now, format)
def g(res, path):
    for p in path.split("/"):
        if res is None:
            return None
        res = res.get(p) if isinstance(res, dict) else None
    return res


NUM = {
    ("s1_powerup", "precharge peak current"): ("i_precharge_peak_A", "i_precharge_peak_A", "{:.2f} A"),
    ("s1_powerup", "main switch closed"): ("t_main_switch_closed_ms", "t_main_switch_closed_ms", "{:.1f} ms"),
    ("s1_powerup", "peak current after close"): ("i_after_close_peak_A", "i_after_close_peak_A", "{:.1f} A"),
    ("s1_powerup", "ESC 12 V rail"): ("v12_max_V", "v12_max_V", "{:.2f} V"),
    ("s1_powerup", "ESC 3.3 V rail"): ("v3v3_max_V", "v3v3_max_V", "{:.2f} V"),
    ("s1_powerup", "energy per precharge"): ("e_per_resistor_J", "e_per_resistor_J", "{:.3f} J"),
    ("s5_servo_stall", "idle:"): ("idle/v3v3_min_V", "idle/v3v3_min_V", "3.3 V min {:.3f} V"),
    ("s5_servo_stall", "power-up: hot-swap inrush"): ("idle/i_powerup_inrush_per_ring_A", "idle/i_powerup_inrush_per_ring_A", "{:.2f} A per ring (peak)"),
    ("s5_servo_stall", "CRITERION CHANGED"): (None, "idle/i_powerup_per_ring_1ms_mean_A", "{:.2f} A per ring (1 ms mean)"),
    ("s5_servo_stall", "one big stall: V12"): ("one/v12_min_V", "one/v12_min_V", "{:.2f} V"),
    ("s5_servo_stall", "one big stall: 3.3 V"): ("one/v3v3_min_V", "one/v3v3_min_V", "{:.3f} V"),
    ("s5_servo_stall", "six stalled: 3.3 V"): ("six/v3v3_min_V", "six/v3v3_min_V", "{:.3f} V min"),
    ("s8_short", "c_12V_rail: 3.3 V"): ("c_12V_rail/v3v3_min_V", "c_12V_rail/v3v3_min_V", "{:.3f} V min"),
    ("s9_bms_cutoff", "after the trip the ESC logic"): ("logic_down_after_trip_ms", "logic_down_after_trip_ms", "logic down {:.1f} ms after the trip"),
    ("s2_hover", "pack current within"): ("i_pack_mean_A", "i_pack_mean_A", "{:.1f} A"),
    ("s2_hover", "bus >= 26.4"): ("v_bus_min_V", "v_bus_min_V", "{:.2f} V"),
    ("s2_hover", "duty headroom"): ("mod_max_B", "mod_max_B", "mod {:.3f}"),
    ("s4_decel", "b_bms_charge_oc_trip_at_25A: bus peak <= 36"): ("b_bms_charge_oc_trip_at_25A/v_bus_peak_V", "b_bms_charge_oc_trip_at_25A/v_bus_peak_V", "{:.1f} V"),
}
NOTES = {
    "s7_signal_integrity": "TTL lines: the v2 servo bus is open drain, see s7b; the RS-485 lines are unaffected (behavioural transceivers in S7, not the board netlist)",
    "s_a2_adc": "not rerun: flight board only, nothing in design2 changes it",
    "s_a3_buses": "not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7",
    "s_a5_imu_noise": "not rerun: flight and sensor boards only",
    "s_imu_mount": "not rerun: sensor board only",
    "s2_loss_audit": "no criteria (accounting run); rerun, see json",
}

rows = []


def add(sim, crit, v1, now, verdict):
    rows.append((sim, crit, v1, now, verdict))


def fmt(res, path, f):
    v = g(res, path) if path else None
    return f.format(v) if isinstance(v, (int, float)) else None


order = ["s1_powerup", "s2_hover", "s3_spoolup", "s4_decel", "s5_servo_stall", "s6_ring_dropout", "s7_signal_integrity", "s8_short", "s9_bms_cutoff", "s_a1_power", "s_a2_adc", "s_a3_buses", "s_a4_kill", "s_a5_imu_noise", "s_imu_mount"]
new_only = ["s1_powerup_soc100", "s1b_precharge_exit", "s_ocbrk", "s_ringfeed", "s7b_servo_bus_od", "s_logic_sag", "s_pack", "s_sol", "s_thermal"]
for sim in order:
    b, n = B(sim), N(sim)
    if b is None:
        continue
    if n is None:
        for c in b["criteria"]:
            add(sim, c["text"], PF(c["ok"]), "not rerun", "unchanged by design2 (" + NOTES.get(sim, "no board of this sim changed") + ")")
        continue
    bt = {c["text"]: c["ok"] for c in b["criteria"]}
    nt = {c["text"]: c["ok"] for c in n["criteria"]}
    for t, ok in bt.items():
        k = [kk for kk in NUM if kk[0] == sim and t.startswith(kk[1])]
        vb = vn = None
        if k:
            pb, pn, f = NUM[k[0]]
            vb, vn = fmt(b.get("results"), pb, f), fmt(n.get("results"), pn, f)
        if t in nt:
            now_ok = nt[t]
            verdict = ("pass, unchanged" if ok and now_ok else "FAIL, unchanged" if (not ok and not now_ok) else "FIXED by design2" if now_ok else "REGRESSED")
            if sim == "s7_signal_integrity" and t.startswith("TTL"):
                verdict += " (but the v2 bus is open drain: see s7b)"
            add(sim, t, PF(ok) + (f" ({vb})" if vb else ""), PF(now_ok) + (f" ({vn})" if vn else ""), verdict)
        else:
            add(sim, t, PF(ok) + (f" ({vb})" if vb else ""), "removed", "criterion no longer in the sim")
    for t, ok in nt.items():
        if t not in bt:
            k = [kk for kk in NUM if kk[0] == sim and t.startswith(kk[1])]
            vn = fmt(n.get("results"), NUM[k[0]][1], NUM[k[0]][2]) if k else None
            lab = "LABELLED CHANGE: criterion added after seeing a result" if t.startswith(("CRITERION CHANGED", "design2")) else "new line"
            add(sim, t, "-", PF(ok) + (f" ({vn})" if vn else ""), f"{lab}: " + ("pass" if ok else "FAIL"))
for sim in new_only:
    n = N(sim)
    if n is None:
        add(sim, "(not run)", "-", "not run", "not run")
        continue
    for c in n["criteria"]:
        t = c["text"]
        lab = "new, " + ("pass" if c["ok"] else "FAIL")
        if t.startswith(("CRITERION CHANGED", "SENSITIVITY")):
            lab = "labelled sensitivity or changed line: " + ("pass" if c["ok"] else "FAIL")
        add(sim, t, "-", PF(c["ok"]), lab)
# other checks that are not ngspice sims
cross = json.load(open(os.path.join(HERE, "pin_crosscheck.json")))
add("pin_crosscheck", f"firmware pins against the schematic nets, {cross['n_checks']} checks", "-", f"{cross['n_ok']} ok, {cross['n_change']} documented changes, {cross['n_fail']} fail", "new, " + ("pass" if cross["n_fail"] == 0 else "FAIL"))
fit = json.load(open(os.path.join(HERE, "boards", "fit_report.json")))
for b, v in fit.items():
    add("fitcheck", f"{b} board area and height against the body2 volume ({v['outline']})", "-", f"area fill {v['fill_fraction']}, tallest {v['tallest_part_mm']} + 1.6 mm vs {v['height_reserved_mm']}", "new, " + ("pass" if v["fits_area"] and v["fits_height"] else "FAIL"))
hv = json.load(open(os.path.join(HERE, "fit_body2", "housing_vs_esc.json")))
for k in ("body2_now_51.5x44x12", "v2_needed_58.5x49.9x14.6"):
    v = hv[k]
    add("fit_body2 (body_housings copy)", f"lock-bolt housings of all four arms are at least 10 mm from the ESC box {k}; box far top corner at least 1 mm inside the shell", "-",
        f"{v['min_distance_housing_to_box_mm']} mm to the closest housing part; {v['margin_to_inner_shell_148.3_mm']} mm to the shell; {v['gap_to_tray_z29.5_mm']} mm to the tray", "new, " + ("pass" if v["min_distance_housing_to_box_mm"] >= 10 and v["margin_to_inner_shell_148.3_mm"] >= 1.0 else "FAIL") + " (10 mm and 1 mm are my own limits [assumed])")
pc = json.load(open(os.path.join(HERE, "boards", "esc", "drc_report.json")))
add("esc pcb (pcbnew)", f"ESC placement fits the reserved outline {pc['outline_reserved_mm']}", "-", f"needs {pc['outline_needed_mm']}; own DRC {pc['n_violations']} violations", "new, " + ("pass" if pc["fits_reserved_outline"] else "FAIL"))
for b in ("esc", "rotor", "power", "bms"):
    bs = json.load(open(os.path.join(HERE, "boards", b, "build_summary.json")))
    add("boards", f"{b}: own ERC errors 0 and KiCad netlist equals the SPICE netlist", "-", f"ERC {bs.get('erc_errors')} errors, consistent {bs.get('consistent')}", "new, " + ("pass" if bs.get("erc_errors") == 0 and bs.get("consistent") else "FAIL"))

# parameter changes (not criteria): each one is its own labelled line
s1b = json.load(open(os.path.join(HERE, "sims", "out", "s1b_precharge_exit.json")))["results"]
add("s1_powerup", "PARAMETER CHANGED: BMS precharge-exit threshold VPRE", "1.5 V", "1.0 V",
    f"CHANGED by design2 after s1b: at 1.5 V the current after the switch closes is {s1b['VPRE_1.5']['i_after_close_peak_A']:.1f} A, at 1.0 V {s1b['VPRE_1.0']['i_after_close_peak_A']:.1f} A, at 0.5 V {s1b['VPRE_0.5']['i_after_close_peak_A']:.1f} A [sim]; close time 82.5 -> 92.8 ms in S1")
add("s7_signal_integrity", "PARAMETER CHANGED: servo bus pull-up and type", "push-pull, 4.7 k [repo v1]", "open drain, 1 k", "CHANGED by design2 after s7b: 4.7 k and 2.2 k fail the 400 ns rise criterion, 1 k passes; the S7 TTL lines still pass but model the old push-pull bus")
add("s9_bms_cutoff", "PARAMETER CHANGED: scenario start SOC and trip level (not the BMS design level)", "SOC 0.12, 3.45 V per cell", f"SOC {N('s9_bms_cutoff')['results']['soc0_used']}, {N('s9_bms_cutoff')['results']['uvc_used']} V per cell", "CHANGED by design2: the co-sim stops at the BMS close for the first scenario; the trip level is a scenario knob that forces a hard trip at hover, the BMS design level is 2.8 V per cell loaded")
add("s_pack / power board", "PARAMETER (proposal, not built): UV warning threshold", "27.04 V falling [v2 as built]", "28.0 V falling proposed", "NOT CHANGED: decision for Forest, a voltage-only warning at 28 V fires on a 58 A climb at 50 percent charge for packs of 50 mohm and more [calc from s_pack.json]")

md = ["| sim | criterion | stage 3/4 | now | verdict |", "|---|---|---|---|---|"]
for r in rows:
    md.append("| " + " | ".join(str(x).replace("|", "/") for x in r) + " |")
text = "\n".join(md)
open(os.path.join(HERE, "criteria_table.md"), "w").write(text + "\n")
cnt = {}
for r in rows:
    key = r[4].split(":")[0].split(" (")[0]
    cnt[key] = cnt.get(key, 0) + 1
print(len(rows), "rows;", cnt)
rp = os.path.join(HERE, "cephalo0-power2.md")
if os.path.exists(rp):
    t = open(rp).read()
    if "<!--TABLE-->" in t:
        t = re.sub(r"<!--TABLE-->.*?<!--/TABLE-->", lambda m: "<!--TABLE-->\n" + text + "\n<!--/TABLE-->", t, flags=re.S)
        open(rp, "w").write(t)
        print("table written into", rp)
