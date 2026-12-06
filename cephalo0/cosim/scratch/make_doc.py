"""assembles the scenario part of cephalo0-cosim.md from traces/*.json (so that every number in the tables is the one the run wrote).  python3 scratch/make_doc.py  -> prints markdown"""
import json, os, glob
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); TR = os.path.join(HERE, "traces")
def J(n):
    p = os.path.join(TR, n + ".json")
    return json.load(open(p)) if os.path.exists(p) else None
def crit_table(r, maxd=170):
    rows = ["| id | criterion | value | verdict | detail |", "|---|---|---|---|---|"]
    for c in r["criteria"]:
        v = c["value"]; v = f"{v:.4g}" if isinstance(v, float) else str(v)
        vd = "info" if c["info"] else ("pass" if c["ok"] else "FAIL")
        d = c["detail"].replace("|", "/").replace("\n", " ")
        rows.append(f"| {c['id']} | {c['text'].replace('|', '/')} | {v[:40]} | {vd} | {d[:maxd]} |")
    return "\n".join(rows)
def counts(r):
    g = [c for c in r["criteria"] if not c["info"]]; return f"{sum(1 for c in g if c['ok'])} of {len(g)}"
out = []
summary_rows = []
for nm, label in (("C1_boot", "C1 boot, self test, arm, ball-mode buses"), ("C2_standup", "C2 stand-up and sit-down through the servo bus"), ("C3_cycle_p2", "C3 full cycle (firmware + patch P2)"),
                  ("C5_timing", "C5 execution delay, jitter, link latency"), ("C6_repro", "C6 reproducibility and speed"), ("X1_circuit", "X1 circuit-level replay and speed of both back ends")):
    r = J(nm)
    if r is None: summary_rows.append(f"| {label} | not run | | |"); continue
    summary_rows.append(f"| {label} | {r['verdict']} | {counts(r)} gated criteria pass | `traces/{nm}.json` |")
c4 = {}
for f in sorted(glob.glob(os.path.join(TR, "C4_*.json"))):
    r = json.load(open(f)); c4[r["name"][3:]] = r
if c4:
    g = sum(1 for r in c4.values() if r["verdict"] == "PASS"); summary_rows.append(f"| C4 faults, {len(c4)} cases run | {g} PASS, {len(c4) - g} FAIL | see section 4.4 | `traces/C4_*.json` |")
else: summary_rows.append("| C4 faults | not run | | |")
out.append("| scenario | verdict | gated criteria | file |\n|---|---|---|---|\n" + "\n".join(summary_rows))
for nm, h in (("C1_boot", "4.1  C1 boot"), ("C2_standup", "4.2  C2 stand-up and sit-down"), ("C3_cycle_p2", "4.3  C3 full cycle"), ("C5_timing", "4.5  C5 timing"), ("C6_repro", "4.6  C6 reproducibility"), ("X1_circuit", "4.7  X1 circuit replay")):
    r = J(nm)
    out.append(f"\n### {h}\n")
    if r is None: out.append("Not run in the time box.\n"); continue
    out.append(f"Verdict {r['verdict']}, wall {r['wall_s']:.0f} s.\n\n" + crit_table(r))
    if r.get("changed"): out.append("\nCriteria and definitions changed after a result was seen (each is a separate labelled line, none turned a FAIL into a PASS):\n" + "\n".join(f"- {c}" for c in r["changed"]))
    if r.get("notes"): out.append("\nNotes:\n" + "\n".join(f"- {c}" for c in r["notes"][:12]))
    if nm == "C5_timing":
        d = r["data"]; A = d.get("A", {}); B = d.get("B", {})
        out.append("\nPart A, ESC variants (rotors 0 to 200 rpm, window 12 to 13 s):\n\n| variant | rpm A / B | iq mean A | iq std A | id std A | ESC faults | t to 192 rpm | state |\n|---|---|---|---|---|---|---|---|")
        for k in sorted(A):
            a = A[k]
            if "error" in a: out.append(f"| {k} | error | | | | | | |"); continue
            out.append(f"| {k} | {a['rpmA']:.1f} / {a['rpmB']:.1f} | {a['iq_mean_A']:.2f} | {a['iq_rms_ripple_A']:.3f} | {a['id_std_A']:.2f} | {a['esc_fault_bits']} | {a['t_reach_s']} | {a['state']} |")
        out.append("\nPart B, ring one-way delay:\n\n| delay us | retries | failed | max first-byte latency us | state |\n|---|---|---|---|---|")
        for k in sorted(B, key=float):
            b = B[k]
            if "error" in b: out.append(f"| {k} | error | | | |"); continue
            out.append(f"| {k} | {b['retry']} | {b['fail']} | {b['lat_first']} | {b['state']} |")
        _n = os.path.join(os.path.dirname(os.path.abspath(__file__)), "txt_C5NOTE.md")
        if os.path.exists(_n): out.append("\n" + open(_n).read())
    if nm == "X1_circuit":
        _n = os.path.join(os.path.dirname(os.path.abspath(__file__)), "txt_X1NOTE.md")
        if os.path.exists(_n): out.append("\n" + open(_n).read())
    if nm == "C6_repro":
        d = r["data"]; out.append("\n| run | seed | hash | sim s | wall s | sim-s per wall-s |\n|---|---|---|---|---|---|")
        for k in "ABCD":
            x = d[k]; out.append(f"| {k} | {x['seed']} | {x['hash']} | {x['sim']:.1f} | {x['wall']:.1f} | {x['sim'] / x['wall']:.3f} |")
if c4:
    out.append("\n### 4.4  C4 fault cases\n\nEvery in-flight case starts from the same forked checkpoint (nominal take-off to 0.9 m belly height, firmware + patch P2, t = 30.09 s).  The deploy-phase cases (winch_dead, crank_dead, sel_dead, no_latch, servo_silent, ring_cut_deploy) start from the armed checkpoint (BALL mode, t = 2.0 s, firmware + P2) and give CMD_PROP after the injection; their columns 1, 2, 3 mean stop in HOLD_FAULT, sequencer logs the failure, rotors stopped and servo safe; their times are seconds after CMD_PROP and their \"FSM history\" column is empty (the verdict text is in the details).  Times are seconds after the injection.  Criteria 1 detect, 2 react, 3 outcome, 4 hardware (text at the top of `scen/c4_hover_fault.py` and `scen/c4_deploy_fault.py`).\n")
    out.append("| case | verdict | 1 detect | 2 react | 3 outcome | 4 hw | faults seen (s) | FSM history | impact |\n|---|---|---|---|---|---|---|---|---|")
    for k, r in c4.items():
        cs = {c["id"]: c for c in r["criteria"]}; o = r["data"].get("obs", {})
        f = lambda i: ("pass" if cs[i]["ok"] else "FAIL") if i in cs else "-"
        fl = ", ".join(f"{a} {b:.2f}" for a, b in o.get("faults", {}).items()) or "none"
        st = " > ".join(f"{s} {t:.2f}" for t, s in o.get("states", [])[:6]) if o.get("states") else r["data"].get("final_state", "")
        td = o.get("td"); imp = f"{td['speed']:.2f} m/s, tilt {td['tilt']:.0f}" if td else "-"
        out.append(f"| {k} | {r['verdict']} | {f('1')} | {f('2')} | {f('3')} | {f('4')} | {fl} | {st} | {imp} |")
    out.append("\nDetails per case:\n")
    for k, r in c4.items():
        out.append(f"- {k}: " + " / ".join(f"[{c['id']}] {c['detail'][:230]}" for c in r["criteria"]))
print("\n".join(out))
