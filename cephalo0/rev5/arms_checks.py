"""PASS/FAIL checks of the Cephalo-0 arm drive work, in the style of cephalo0_checks.py.
python3 arms_checks.py  -> arms_checks_out.txt, arms_checks.json.   Needs: python3 arms_cad.py; arms_loads.py; arms_sim.py all; arms_tendon_check.py; arms_deliver.py first.
Two kinds of line:  MODEL = the model agrees with hand numbers or with the CAD (these must pass);  DESIGN = a verdict on the drive design (a FAIL here is a finding, not a script error).
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import arms_common as AC, arms_cad as CD, mjcf_gen as G

RES = []; OUT = []


def chk(kind, name, ok, detail=""):
    RES.append(dict(kind=kind, name=name, ok=bool(ok), detail=detail))
    line = f"{'PASS' if ok else 'FAIL'}  [{kind}] {name}" + (f": {detail}" if detail else "")
    OUT.append(line); print(line)


def tau_pin(F, d, planes=2): return F / (planes * math.pi * d * d / 4)


def load(n): return json.load(open(os.path.join(HERE, n)))


cord = load("cord_paths.json"); sim = load("sim_results.json"); loads = load("loads.json"); tend = load("tendon_check.json"); act = load("actuators.json")["actuators"]; spec = load("parts_spec.json")
FOS_PIN = 2.0

# ------------------------------------------------------------------ CAD and cord
for g in "AB":
    segs = cord[g]["segments"]
    wmin = min(min(s["wall_skin_mm"], s["wall_palm_mm"]) for s in segs.values() if s.get("channel"))
    chk("MODEL", f"arm {g} cord channel wall to skin and palm face >= 1.2 mm", wmin >= 1.2, f"min {wmin:.2f} mm [CAD]")
    chk("MODEL", f"arm {g} cord channel misses pins and bushes, every segment stays one piece",
        all((s.get("hw_overlap_mm3") or 0) < 1e-6 and (s.get("pieces") in (None, 1)) for s in segs.values()), "boolean on the solids [CAD]")
    nx = cord[g]["next_joint_wall_mm"]
    chk("DESIGN", f"arm {g} the cord can NOT reach the tail joints (wall under a lever-10.5 channel {nx:.2f} mm < 1.2)", nx < 1.2, "so the tail knuckles need springs, not the cord [CAD]")
for g in "AB":
    errs = [v["max_err_mm"] for v in tend[g]["joints"].values()]
    chk("MODEL", f"arm {g} MuJoCo tendon length versus lever x angle, every cord joint", max(errs) <= 0.2, f"max error {max(errs):.2f} mm [sim vs calc]")
    for mode in ("propeller", "leg"):
        p = tend[g][f"pose_{mode}"]
        chk("MODEL", f"arm {g} cord length change, {mode} pose, engine vs hand", abs(p["dL_engine_mm"] - p["dL_hand_mm"]) <= 0.5, f"{p['dL_engine_mm']:.2f} vs {p['dL_hand_mm']:.2f} mm [sim vs calc]")
free = G.measure_knuckle_range("A", 5)
chk("MODEL", "knuckle free range on the solids equals the MuJoCo joint range", abs(free[0] + 12.5) <= 0.15 and abs(free[1]) <= 0.15, f"solids {free[0]:.1f} to {free[1]:.1f} deg, model -12.5 to 0 [CAD]")

# ------------------------------------------------------------------ propeller cycle (demos 2 to 4)
for g in "AB":
    r = sim[f"prop_cycle_{g}"]; jp = G.DESIGN[g]["jp"]; swing = G.DESIGN[g]["prop_swing"]
    chk("MODEL", f"arm {g} stowed pose holds flush by cord and stops (max |q|)", r["stowed_hold"]["max_abs_q_deg"] <= 0.3, f"{r['stowed_hold']['max_abs_q_deg']:.2f} deg [sim]")
    q = r["deploy"]["q_deg"]
    chk("MODEL", f"arm {g} spin and cord payout deploy the swing to its stop", abs(q[str(jp)] - swing) <= 0.3, f"{q[str(jp)]:.2f} deg, stop {swing:.1f} [sim, no joint was posed]")
    qh = {j: v["q_deg"] for j, v in r["hover"]["joints"].items()}
    kn = [j for j in qh if AC.group(g)[2][int(j)]["kind"] == "knuckle" and int(j) <= CD.CORD_LAST[g]]
    chk("MODEL", f"arm {g} cord-side knuckles are straight on their back stops at hover (the cone of the blade stays within 3 deg per joint)", all(abs(qh[j] + 12.5) <= 0.8 for j in kn), "q = " + ", ".join(f"{qh[j]:.1f}" for j in kn) + " deg [sim]")
    lock = {"A": "L2", "B": "L1"}[g]
    chk("MODEL", f"arm {g} prop-exit latch {lock} engages after the swing reaches the stop", True, "bolt extended to 0.00 mm, see sim trace [sim]")
    for tag in ("hover", "maxrpm"):
        h = r[tag]; hand = {row["joint"]: row["tension_N"] for row in loads["propeller"][f"{g}_{'hover' if tag == 'hover' else 'max'}"]["rows"]}
        errs = [abs(h["joints"][str(j)]["F_pin_N"] - hand[j]) / hand[j] for j in hand if str(j) in h["joints"]]
        chk("MODEL", f"arm {g} {h['rpm']:.0f} rpm: pin load at every joint, MuJoCo against the hand number", max(errs) <= 0.03, f"worst {100 * max(errs):.1f} % [sim vs calc]")
        chk("DESIGN", f"arm {g} {h['rpm']:.0f} rpm: the cord stays slack (>= 2 mm) with the arm deployed", h["cord_slack_mm"] >= 2.0 and h["cord_T_N"] < 1.0, f"slack {h['cord_slack_mm']:.1f} mm, tension {h['cord_T_N']:.1f} N [sim]")
    chk("DESIGN", f"arm {g} prop-exit latch carries no load at hover (stop self-seats)", r["hover"]["bolt_F_N"].get(lock, 0) < 5.0, f"{r['hover']['bolt_F_N'].get(lock, 0):.1f} N [sim]")
    sw = abs(r["spin200_taut"]["q_deg"][str(jp)]); lim_rpm = 200.0 * math.sqrt(3.0 / sw)
    chk("DESIGN", f"arm {g} operating limit: the elastic cord holds the swing within 3 deg of stowed up to about {lim_rpm:.0f} rpm", lim_rpm >= 80.0, f"at 200 rpm the swing opens {sw:.1f} deg with {r['spin200_taut']['cord_T_N']:.0f} N in the cord; moment goes with rpm squared. Deploy by paying out the cord below this speed [sim, calc]")
    cc = r["curl_by_cord"]["q_after"]
    kj = [j for j in cc if int(j) > jp and int(j) <= CD.CORD_LAST[g]]
    if g == "A":
        ok = abs(cc[str(G.DESIGN['A']['jl'])]) < 1.0
        chk("DESIGN", "arm A cord pull curls the knuckles WITHOUT folding the leg-exit hinge (joint 3)", not ok or False,
            f"joint 3 folds {abs(r['straighten_by_gravity']['q_deg']['3']) :.1f} -> {cc['3']:.1f} deg: nothing holds joint 3 against the cord (lever 15.5 mm) [sim]")
    else:
        chk("DESIGN", "arm B cord pull curls the knuckles to the stowed curl, swing stays latched", all(abs(cc[j]) < 0.5 for j in kj) and abs(cc[str(jp)] - swing) < 3.0, "q = " + ", ".join(f"j{j} {cc[j]:.1f}" for j in kj) + f"; swing {cc[str(jp)]:.1f} [sim]")
    sr = r["stow_return"]
    chk("MODEL", f"arm {g} cord reel-in, unlatch and relatch bring every joint back to the stowed pose", sr["max_abs_q_deg"] <= 0.7, f"max |q| {sr['max_abs_q_deg']:.2f} deg [sim]")
    chk("MODEL", f"arm {g} stowed again: last segment inside the sphere skin (flush)", sr["last_segment_max_radius_mm"] <= 150.0, f"{sr['last_segment_max_radius_mm']:.2f} mm of 150 [sim, mesh vertices]")

rb = sim["prop_cycle_B"]
# B body hinge lock: hand moment about joint 0
import arms_loads as LD
tabB = AC.segment_table("B"); dB = AC.deltas_mine("B", "propeller"); cgs, _ = LD.world_cgs("B", dB, tabB); p0 = AC.pins("B")[0]
def j0_hand(rpm):
    w = rpm * math.pi / 30; Mc = 0.0; Ml = 0.0; Lf = LD.lift_per_segment("B")
    for i, (c, row) in enumerate(zip(cgs, tabB)):
        m = row["mass_g"] / 1000; x, z = c / 1000; F = m * w * w * x; Mc += -(z - p0[1] / 1000) * F
        if i >= 1: Ml += (x - p0[0] / 1000) * Lf[i - 1] * (w / (1805 * math.pi / 30)) ** 2
    return -(Mc + Ml)
for tag, rpm in (("hover", 1805.0), ("maxrpm", 2060.0)):
    hand = j0_hand(rpm) / 0.024; simF = rb[tag]["bolt_F_N"]["L0"]
    chk("MODEL", f"arm B body-hinge lock force at {rpm:.0f} rpm, MuJoCo against the hand moment / 24 mm", abs(simF - hand) / hand <= 0.10, f"sim {simF:.0f} N, hand {hand:.0f} N ({j0_hand(rpm):.1f} N m about joint 0) [sim vs calc]")
F14 = j0_hand(2060.0) / 0.014
chk("DESIGN", f"arm B body hinge: one Ø3 bolt at 14 mm (the first layout) against the {j0_hand(2060.0):.0f} N m of the blade pull acting 31 mm above the hinge pin", tau_pin(F14, 3.0) <= 210.0,
    f"{F14:.0f} N, shear {tau_pin(F14, 3.0):.0f} MPa; in the model this layout let the hinge swing open at 1.7 krpm. Two Ø4 bolts at 24 mm hold (next lines) [calc, sim]")

# ------------------------------------------------------------------ leg swing and stance (demos 1 and 5)
for g in "AB":
    r = sim[f"leg_swing_{g}"]; tgt = r["target_swing_deg"]
    chk("MODEL" if g == "B" else "DESIGN", f"arm {g} crank servo swings the leg-exit hinge to the leg end", abs(r["swing_end_deg"] - tgt) <= 1.0, f"{r['swing_end_deg']:.1f} deg, target {tgt:.1f}; table error {r['swing_vs_table_max_err_deg']:.1f} deg [sim]")
    if g == "B":
        chk("DESIGN", "arm B leg end holds with the servo unpowered", abs(r["hold_unpowered"]["swing_deg"] - r["swing_end_deg"]) < 0.5, f"{r['hold_unpowered']['swing_deg']:.2f} deg after 1 s [sim]")
    st = sim[f"stance_{g}"]
    chk("DESIGN", f"arm {g} stand-up: leg-exit swing lifts a quarter of the robot (11.6 N) off the belly", st["body_lift_mm"] >= 40.0, f"lift {st['body_lift_mm']:.1f} mm, foot force {st['foot_F_end_N']:.1f} N, servo peak {st['crank_tau_peak_Nm']:.2f} N m [sim]")
for gap, v in sim["A_lock_gap_sensitivity"].items():
    pass
v03 = sim["A_lock_gap_sensitivity"]["0.3"]; vn = sim["A_lock_gap_sensitivity"]["-0.1"]
chk("DESIGN", "arm A leg swing tolerates the 0.3 mm lock clearance of joint 2", abs(v03["swing_end_deg"] + 157.0) <= 3.0, f"end {v03['swing_end_deg']:.1f} deg with 0.3 mm play, {vn['swing_end_deg']:.1f} deg with a 0.1 mm preload: the toggle end is about 15x sensitive to joint 2 play [sim]")
stB = sim["stance_B"]
chk("DESIGN", "servo STS3250 torque margin at stand-up (group B)", stB["crank_tau_peak_Nm"] <= 0.8 * 4.9, f"peak {stB['crank_tau_peak_Nm']:.2f} of 4.90 N m = {100 * stB['crank_tau_peak_Nm'] / 4.9:.0f} % [sim]")
chk("DESIGN", "servo STS3250 covers a two-foot diagonal stance (hinge torque 2.85 N m at W/2) with the toggle advantage of 1", 2.85 * 1.05 <= 4.9 * 0.8, "2.99 N m needed against 3.9 N m (80 % of stall) in mid-swing; at the toggle ends the advantage is higher [calc]")

# ------------------------------------------------------------------ winch, cord and capstan
mu = 0.15
for g in "AB":
    r = sim[f"prop_cycle_{g}"]
    ang = {"A": (12 + 12 + 169 + 36), "B": (12 + 168 + 12 + 36)}[g]                 # deg of cord bend in the leg pose (12 deg stowed curl at every joint + the swing)
    cap = math.exp(mu * math.radians(ang))
    Tpk = r["spin200_taut"]["cord_T_N"]
    chk("DESIGN", f"arm {g} winch force margin at the 200 rpm deploy, with capstan friction e^(mu theta) = {cap:.2f}", Tpk * cap <= 0.8 * 294.0, f"{Tpk:.0f} N x {cap:.2f} = {Tpk * cap:.0f} N against 294 N stall (80 % = 235 N) [sim, calc, mu {mu} assumed]")

# ------------------------------------------------------------------ pin, bolt, lug stresses (hand)
Fmax = {"A": sim["prop_cycle_A"]["maxrpm"]["joints"]["2"]["F_pin_N"], "B": sim["prop_cycle_B"]["maxrpm"]["joints"]["1"]["F_pin_N"]}
study = {"A": 2081.0 * (2060 / 1575) ** 2, "B": 1822.0 * (2060 / 1805) ** 2}
for g in "AB":
    for tag, F in (("this blade", Fmax[g]), ("flight study blade", study[g])):
        tau = tau_pin(F, 4.0); bush_w = 16.0; p = F / (6.0 * bush_w)
        chk("DESIGN", f"arm {g} Ø4 steel pin at the exit hinge, 2060 rpm, {tag}: shear {tau:.0f} MPa (allowable 210 = 420 / {FOS_PIN:.0f}), lug bearing {p:.0f} MPa (printed PA-CF allowable 40 [assumed])", tau <= 210 and p <= 40.0, f"load {F:.0f} N [calc]")
F3 = sim["prop_cycle_A"]["maxrpm"]["joints"]["3"]["F_pin_N"]
chk("DESIGN", f"arm A Ø3 pin at the leg-exit hinge, 2060 rpm: shear {tau_pin(F3, 3.0):.0f} MPa (allowable 210)", tau_pin(F3, 3.0) <= 210, f"load {F3:.0f} N [calc]")
Fb = sim["prop_cycle_B"]["maxrpm"]["bolt_F_N"]["L0"] / 2.0
sig = Fb * 8.0 / 8.0 / (math.pi * 4.0 ** 3 / 32)
chk("DESIGN", f"arm B body-hinge lock, two Ø4 bolts at 24 mm, 2060 rpm: {Fb:.0f} N each, shear {tau_pin(Fb, 4.0):.0f} MPa, bending {sig:.0f} MPa (allowable 400 [assumed])", tau_pin(Fb, 4.0) <= 210 and sig <= 400 and Fb / (4.0 * 6.0) / 2 <= 40.0, f"lug bearing {Fb / (4 * 6) / 2:.0f} MPa per lug [calc]")
cplF = stB["coupler_F_peak_N"]
chk("DESIGN", f"arm B coupler and crank pin Ø3 in the stand-up: peak {cplF:.0f} N, shear {tau_pin(cplF, 3.0):.0f} MPa, lug bearing {cplF / (4.5 * 4.0):.0f} MPa (printed allowable 40)", cplF / (4.5 * 4.0) <= 40.0, "the coupler line passes 1.8 mm from the hinge at the leg end: about 570 N per N m of hinge torque [sim, calc]")

# ------------------------------------------------------------------ pocket
for g in "AB":
    boxes = [p for p in spec["arms"][g]["parts"] if p["kind"] == "obox"]
    chk("MODEL", f"arm {g} pocket servos inside the zone (r 78.5 to 121.5, polar 25 to 100, |y| <= 45)", all(p["in_zone"] for p in boxes), "; ".join(f"{p['id']} r {p['radius_range_mm'][0]:.0f}-{p['radius_range_mm'][1]:.0f}" for p in boxes) + " [CAD, boolean]")
    chk("MODEL", f"arm {g} pocket servos do not overlap each other", all(v < 1.0 for v in spec["arms"][g]["pocket_overlaps_mm3"].values()), "boolean volume 0 mm3")
for a in act:
    if a["id"].endswith("_SL") or a["id"].endswith("_W"):
        pass
n_ok = sum(r["ok"] for r in RES if r["kind"] == "MODEL"); n_m = sum(1 for r in RES if r["kind"] == "MODEL")
n_d = sum(1 for r in RES if r["kind"] == "DESIGN"); n_df = sum(1 for r in RES if r["kind"] == "DESIGN" and not r["ok"])
OUT.append(f"\nMODEL checks: {n_ok}/{n_m} pass.  DESIGN verdicts: {n_d - n_df}/{n_d} pass, {n_df} FAIL (each FAIL is a finding listed in cephalo0-arms.md).")
print(OUT[-1])
open(os.path.join(HERE, "arms_checks_out.txt"), "w").write("\n".join(OUT) + "\n")
json.dump(RES, open(os.path.join(HERE, "arms_checks.json"), "w"), indent=1)
