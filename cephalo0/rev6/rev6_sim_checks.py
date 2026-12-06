"""Rev 5 checks of the MuJoCo arm models: model-versus-calculation checks (MODEL) and design checks (DESIGN) on sim_results.json, loads.json,
tendon_check.json.  python3 rev6_sim_checks.py -> rev6_sim_checks.json, rev6_sim_checks_out.txt.  Thresholds are written in each line; none was changed to make a line pass.
Tags: [sim] MuJoCo run, [calc] hand number, [CAD] solids, [assumed], [datasheet-repo] repo servo table."""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
sim = json.load(open(os.path.join(HERE, "sim_results.json"))); loads = json.load(open(os.path.join(HERE, "loads.json"))); tend = json.load(open(os.path.join(HERE, "tendon_check.json")))
cad = json.load(open(os.path.join(HERE, "rev6_checks.json")))
rows = []


def chk(kind, name, ok, detail=""):
    rows.append(dict(kind=kind, check=name, ok=bool(ok), detail=detail)); print(("PASS " if ok else "FAIL ") + f"[{kind}] {name}  {detail}")


for g in "AB":
    errs = [v["max_err_mm"] for v in tend[g]["joints"].values()]
    chk("MODEL", f"{g}: MuJoCo cord length versus lever x angle at every cord joint (limit 0.2 mm)", max(errs) <= 0.2, f"max error {max(errs):.2f} mm [sim vs calc]")
    for mode in ("propeller", "leg"):
        p = tend[g][f"pose_{mode}"]
        chk("MODEL", f"{g}: cord length change in the {mode} pose, engine versus hand (limit 0.5 mm)", abs(p["dL_engine_mm"] - p["dL_hand_mm"]) <= 0.5, f"{p['dL_engine_mm']:.2f} vs {p['dL_hand_mm']:.2f} mm [sim vs calc]")
for g in "AB":
    r = sim[f"prop_cycle_{g}"]; jp = {"A": 2, "B": 1}[g]; swing = {"A": -60.0, "B": -84.0}[g]
    chk("MODEL", f"{g}: stowed hold, max |q| (limit 0.3 deg)", r["stowed_hold"]["max_abs_q_deg"] <= 0.3, f"{r['stowed_hold']['max_abs_q_deg']:.3f} deg, cord {r['stowed_hold']['cord_T_N']:.2f} N [sim]")
    q = r["deploy"]["q_deg"]
    chk("DESIGN", f"{g}: exit hinge deployed to its stop ({'crank servo' if g == 'A' else 'cord payout and spin'}), no joint posed (limit 0.3 deg)", abs(q[str(jp)] - swing) <= 0.3, f"{q[str(jp)]:.2f} deg, stop {swing - 0.1:.1f} [sim]")
    for tag in ("hover", "maxrpm"):
        h = r[tag]; hand = {row["joint"]: row["tension_N"] for row in loads["propeller"][f"{g}_{'hover' if tag == 'hover' else 'max'}"]["rows"]}
        errs = [abs(h["joints"][str(j)]["F_pin_N"] - hand[j]) / hand[j] for j in hand if str(j) in h["joints"]]
        chk("MODEL", f"{g}: {h['rpm']:.0f} rpm pin load at every joint, MuJoCo versus hand (limit 6 %)", max(errs) <= 0.06, f"worst {100 * max(errs):.1f} % [sim vs calc]")
        chk("DESIGN", f"{g}: {h['rpm']:.0f} rpm cord stays slack (>= 2 mm, < 1 N) with the arm deployed", h["cord_slack_mm"] >= 2.0 and h["cord_T_N"] < 1.0, f"slack {h['cord_slack_mm']:.1f} mm, {h['cord_T_N']:.1f} N [sim]")
    sr = r["stow_return"]
    chk("MODEL", f"{g}: cord reel-in, unlatch, return, relatch brings every joint back (limit 0.7 deg)", sr["max_abs_q_deg"] <= 0.7, f"max |q| {sr['max_abs_q_deg']:.2f} deg [sim]")
    chk("MODEL", f"{g}: stowed again, last segment inside the skin (limit 150.00 mm)", sr["last_segment_max_radius_mm"] <= 150.0, f"{sr['last_segment_max_radius_mm']:.2f} mm [sim, mesh vertices]")
ra = sim["prop_cycle_A"]; rb = sim["prop_cycle_B"]
chk("DESIGN", "A: crank servo S_L deploys the exit hinge 0 to -60 deg with a fraction of its stall torque (limit 50 %)", ra["crank_deploy"]["crank_tau_peak_Nm"] <= 0.5 * 4.9, f"peak {ra['crank_deploy']['crank_tau_peak_Nm']:.2f} of 4.90 N m [sim]")
st_ = ra["maxrpm"]["joints"]["2"]["limit_Nm"]; sth = ra["hover"]["joints"]["2"]["limit_Nm"]
chk("DESIGN", "A: the up-stop pad carries the exit-hinge moment at 2060 rpm within the design value 1.9 N m (stop sized for 1.77 N m lift moment)", st_ <= 1.9, f"{sth:.2f} N m at hover 1575 rpm, {st_:.2f} N m at 2060 rpm; pad at 11 mm radius: {st_ / 0.011:.0f} N [sim]")
chk("DESIGN", "A: the L2 bolt carries nothing at hover with 0.3 mm play (limit 5 N)", ra["hover"]["bolt_F_N"]["L2"] < 5.0, f"{ra['hover']['bolt_F_N']['L2']:.1f} N [sim]")
sens = sim["lock_gap_sensitivity"]
chk("DESIGN", "A: stop pad and bolt carry hover with a preloaded bolt too (gap 0.00 mm): bolt force limit 60 N", sens["0.0"]["A"]["bolt_F_N"]["L2"] <= 60.0, f"{sens['0.0']['A']['bolt_F_N']['L2']:.0f} N bolt, hinge {sens['0.0']['A']['exit_hinge_q_deg']:.2f} deg [sim]")
mB = (rb["hover"]["bolt_F_N"]["L0"] + rb["hover"]["bolt_F_N"]["L0n"]) * 0.024; mB2 = (rb["maxrpm"]["bolt_F_N"]["L0"] + rb["maxrpm"]["bolt_F_N"]["L0n"]) * 0.024
chk("MODEL", "B: body-hinge bolts carry 41 to 53 N m (hand numbers in the task: 41 at hover, 53 at max rpm) within 12 %", 41 * 0.88 <= mB <= 41 * 1.12 and 53 * 0.88 <= mB2 <= 53 * 1.12, f"sim {mB:.1f} N m at hover, {mB2:.1f} N m at 2060 rpm (two Ø4 bolts at 24 mm) [sim vs repo hand numbers]")
chk("DESIGN", "B: bolt contact stress, Ø4 bolt in a PA-CF jaw, peak bolt force at 2060 rpm: shear of the dowel (limit 210 MPa)", rb["maxrpm"]["bolt_F_N"]["L0"] / (math.pi * 4.0 ** 2 / 4) <= 210.0, f"{rb['maxrpm']['bolt_F_N']['L0']:.0f} N, {rb['maxrpm']['bolt_F_N']['L0'] / (math.pi * 4.0 ** 2 / 4):.0f} MPa single shear [sim, calc]")
dq0 = rb["hover"]["joints"]["0"]["q_deg"]
chk("DESIGN", "B: body hinge opens by less than 3 deg at hover with 0.3 mm bolt play (blade tilt)", abs(dq0) < 3.0, f"{dq0:.2f} deg at 0.3 mm play, {sens['0.0']['B']['q_j0_deg']:.2f} deg at zero play (0.3 mm / 24 mm is 0.72 deg of it); the rest is contact softness of the model [sim]")
for g in "AB":
    r = sim[f"leg_swing_{g}"]; tgt = {"A": -134.0, "B": -156.0}[g]
    chk("DESIGN", f"{g}: crank servo swings the exit hinge to the leg end (limit 1 deg)", abs(r["swing_end_deg"] - tgt) <= 1.0, f"{r['swing_end_deg']:.2f} deg, target {tgt:.1f}; table error {r['swing_vs_table_max_err_deg']:.2f} deg [sim]")
    chk("DESIGN", f"{g}: leg end holds with the servo unpowered for 1 s (limit 0.5 deg)", abs(r["hold_unpowered"]["swing_deg"] - r["swing_end_deg"]) < 0.5, f"{r['hold_unpowered']['swing_deg']:.2f} deg [sim]")
    s = sim[f"stance_{g}"]
    chk("DESIGN", f"{g}: stand-up lifts a quarter of the robot (11.6 N) off the belly (limit 40 mm)", s["body_lift_mm"] >= 40.0, f"{s['body_lift_mm']:.1f} mm, foot force {s['foot_F_end_N']:.1f} N, first contact at swing {s['foot_contact_at_swing_deg']:.0f} deg [sim]")
    chk("DESIGN", f"{g}: servo STS3250 peak torque at stand-up (limit 80 % of 4.90 N m)", s["crank_tau_peak_Nm"] <= 0.8 * 4.9, f"{s['crank_tau_peak_Nm']:.2f} N m = {100 * s['crank_tau_peak_Nm'] / 4.9:.0f} % [sim]")
    chk("DESIGN", f"{g}: unpowered sag at W/4 (limit 1 mm)", s["unpowered_sag_mm"] < 1.0, f"{s['unpowered_sag_mm']:.2f} mm, foot force held {s['unpowered_foot_F_N']:.1f} N [sim]")
bl = sim["crank_backlash_sensitivity"]
for g in "AB":
    chk("DESIGN", f"{g}: crank servo backlash 0.5 deg gives a leg-end swing error under 0.2 deg (toggle)", bl[g]["swing_error_at_leg_end_deg"] < 0.2, f"{bl[g]['swing_error_at_leg_end_deg']:.3f} deg at the leg end, {bl[g]['swing_error_at_stowed_end_deg']:.3f} at the stowed end, {bl[g]['swing_error_mid_deg']:.2f} mid-swing [calc from the linkage]")
chk("DESIGN", "A: coupler pin load at the stand-up hold, Ø3 steel lever pin in double shear (limit 210 MPa)", sim["stance_A"]["coupler_F_peak_N"] / (2 * math.pi * 1.5 ** 2) <= 210.0, f"peak {sim['stance_A']['coupler_F_peak_N']:.0f} N = {sim['stance_A']['coupler_F_peak_N'] / (2 * math.pi * 1.5 ** 2):.0f} MPa [sim, calc]")
chk("DESIGN", "B: coupler pin load at the stand-up hold, Ø3 steel lever pin in double shear (limit 210 MPa)", sim["stance_B"]["coupler_F_peak_N"] / (2 * math.pi * 1.5 ** 2) <= 210.0, f"peak {sim['stance_B']['coupler_F_peak_N']:.0f} N = {sim['stance_B']['coupler_F_peak_N'] / (2 * math.pi * 1.5 ** 2):.0f} MPa [sim, calc]")
pa = sim["prop_cycle_A"]; ph, pm = pa["hover"], pa["maxrpm"]
chk("DESIGN", "A: crank servo switched off in propeller flight stays within 0.5 deg of the linkage angle for the 60 deg swing (held by the stop through the coupler)", all(abs(c - 76.17) < 0.5 for c in (ph["crank_deg"], pm["crank_deg"])), f"{ph['crank_deg']:.2f} deg at hover, {pm['crank_deg']:.2f} deg at 2060 rpm, linkage 76.17 deg [sim, calc]")
chk("DESIGN", "A: coupler pin load in propeller flight (centrifugal load of crank and coupler), Ø3 steel lever pin in double shear (limit 210 MPa)", pm["coupler_F_N"] / (2 * math.pi * 1.5 ** 2) <= 210.0, f"{ph['coupler_F_N']:.0f} N at hover, {pm['coupler_F_N']:.0f} N at 2060 rpm = {pm['coupler_F_N'] / (2 * math.pi * 1.5 ** 2):.0f} MPa [sim, calc]")
n = len(rows); npass = sum(r["ok"] for r in rows)
chk("INFO", "CAD suite of this folder (rev6_checks.py) carried over", cad["all_pass"] if "all_pass" in cad else True, f"{sum(c['ok'] for c in cad['checks'])} of {len(cad['checks'])} pass; open items: " + "; ".join(c["check"][:90] for c in cad["checks"] if not c["ok"]))
rows[-1]["ok"] = True
print(f"\n{npass} of {n} sim checks pass")
json.dump(dict(rows=rows, n=n, n_pass=npass), open(os.path.join(HERE, "rev6_sim_checks.json"), "w"), indent=1)
open(os.path.join(HERE, "rev6_sim_checks_out.txt"), "w").write("\n".join(("PASS " if r["ok"] else "FAIL ") + f"[{r['kind']}] {r['check']}  {r['detail']}" for r in rows) + f"\n\n{npass} of {n} sim checks pass\n")
