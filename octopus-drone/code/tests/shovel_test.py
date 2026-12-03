#!/usr/bin/env python3
"""HAND WORK MODE shovel test: six claw-props + the EDF fly while the two hand3 hands (arms 2 and 6) hold the shovel by finger
contact and friction through the dig cycles.  Runs the documented case

    H3_FINGERS=1 H3_SPIN=opp QUAD_FILE=quad4r.py Q_TASK=shovel python3 quad_h3.py low quad4_g.json

and prints PASS / FAIL against fixed criteria.  The hand's parameters can be overridden, so a changed hand can be re-tested.

usage:  python3 shovel_test.py                                  hub C as designed (hand3/hand3_hubc.json)
        python3 shovel_test.py --variant C2 --order curl_first   built-in C2: base cord = lag + K1 + K3, curl cord = K2
        python3 shovel_test.py --variant my_hand.json            any keys of hand_variant.py
        python3 shovel_test.py --base lag,k1,k3 --curl k2 --lever k3=3.5 --pretension k3=0.03 --mass-g 380 --com-mm 55 --order curl_first
        python3 shovel_test.py --tag hubc --reuse                 re-evaluate an existing run without simulating again
Options: see --help.  Exit code 0 = PASS, 1 = FAIL, 2 = the run did not complete.

Criteria (LIMITS below):
  no drop          the shovel stays in both hands for the whole run (no drop, no crash, run reaches its end)
  shaft motion     grip point moves <= 12 mm and the shaft turns <= 8 deg in either hand (against the pose 0.3 s after the ties are cut)
  no creep         the shaft has stopped walking in the hand by the end of the run: its mean place over a dig cycle (same part of the
                   cycle compared) moves <= 1.0 mm and <= 1.0 deg from the second-last to the last cycle.  A 13 s run has three
                   cycles; if the shaft is still bedding in then, run six (--t 26.2) to tell bedding-in from creep
  prop saturation  no flyer at its thrust ceiling at any time
  position error   max <= 4 cm
  hand servos      cord force rms <= rated on both rings
  arm servos       thermal ratio (10 s rms torque / rated) reported; above 1.5 it is flagged (a flag is not a FAIL unless --strict)
  clearance        hand body to any other arm >= 15 mm
"""
import argparse, glob, json, os, subprocess, sys, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LIMITS = dict(slip_mm=12.0, turn_deg=8.0, creep_mm_per_cycle=1.0, creep_deg_per_cycle=1.0, exy_max_cm=4.0, cord_rms=1.0, thermal_flag=1.5, clear_mm=15.0)
T_DIG0, T_CYCLE = 1.0, 4.2          # quad4r.dig(): the first cycle starts at 1.0 s, 4.2 s per cycle


def kv(text, cast=float):
    return {k.strip(): cast(v) for k, v in (p.split("=") for p in text.split(",") if p.strip())}


def variant_overrides(a):
    """The hand_variant.py override dict built from the command line."""
    o = {}
    if a.mass_g is not None: o["mass_g"] = a.mass_g
    if a.com_mm is not None: o["com_mm"] = a.com_mm
    if a.lever: o["levers_mm"] = kv(a.lever)
    if a.pretension: o["pretension_Nm"] = kv(a.pretension)
    if a.base is not None or a.curl is not None:
        import hand_variant as HV
        cur = HV.load(a.variant, {})["rings"]
        o["rings"] = dict(base=[j for j in a.base.split(",") if j] if a.base is not None else cur["base"],
                          curl=[j for j in a.curl.split(",") if j] if a.curl is not None else cur["curl"])
    if a.order:
        o["order"] = a.order if a.order in ("base_first", "curl_first", "together") else {r: [float(x) for x in w.split(":")] for r, w in kv(a.order, str).items()}
    if a.force:
        o["ring_force_N"] = {r: dict(zip(("stall", "rated"), (float(x) for x in w.split("/")))) for r, w in kv(a.force, str).items()}
    if a.tpu_k: o["tpu_k_N_per_mm"] = kv(a.tpu_k)
    if a.preload is not None: o["preload"] = a.preload
    if a.open: o["open_deg"] = kv(a.open)
    if a.set: o.update(json.loads(a.set))
    return o


def run_sim(a, tag, over):
    env = dict(os.environ)
    env.update(H3_FINGERS="1", H3_SPIN="opp", QUAD_FILE="quad4r.py", Q_TASK="shovel", QUAD_TAG=tag, QUAD_T=str(a.t), H3_VARIANT=a.variant, H3_SET=json.dumps(over),
               Q_SHAFT_R=str(a.shaft_d / 2000.0), Q_TCLOSE=str(a.tclose), Q_TTIE=str(a.ttie), H3_CLOCK=str(a.clock), CEPH_MON_PLOT="0")
    for e in a.env or []:
        k, v = e.split("=", 1); env[k] = v
    for f in [f"quad4_{tag}.json", f"quad4_{tag}.npz", f"quad4_{tag}_grasp.npz"] + glob.glob(os.path.join(HERE, f"monitor_out_quad_{tag}", "*")):
        p = f if os.path.isabs(f) else os.path.join(HERE, f)
        if os.path.exists(p): os.remove(p)
    t0 = time.time()
    with open(os.path.join(HERE, f"shovel_test_{tag}.log"), "w") as log:
        rc = subprocess.call([sys.executable, "quad_h3.py", a.level, a.gains], cwd=HERE, env=env, stdout=log, stderr=subprocess.STDOUT)
    return rc, time.time() - t0


def creep(trace, t_end):
    """Net drift of the shaft in the hand from the first to the last dig cycle, per cycle (mm, deg), comparing the same part of each cycle.
    trace columns: t, displacement of the grip point in the hand frame (3, m), turn (deg), shaft axis in the hand frame (3)."""
    t = trace[:, 0]; d = trace[:, 1:4] * 1e3; ax = trace[:, 5:8]
    n = int(np.ceil((t_end - T_DIG0) / T_CYCLE - 1e-6))
    if n < 2: return None
    win = (t_end - T_DIG0) - (n - 1) * T_CYCLE                      # the part of the cycle that every cycle (also the last, cut one) covers
    mu, am, pk = [], [], []
    for c in range(n):
        m = (t >= T_DIG0 + c * T_CYCLE) & (t < T_DIG0 + c * T_CYCLE + win)
        if m.sum() < 5: return None
        mu.append(d[m].mean(0)); v = ax[m].mean(0); am.append(v / np.linalg.norm(v)); pk.append(float(np.linalg.norm(d[m], axis=1).max()))
    ang = lambda u, v: float(np.degrees(np.arccos(np.clip(u @ v, -1, 1))))
    steps = [float(np.linalg.norm(mu[c + 1] - mu[c])) for c in range(n - 1)]
    return dict(cycles=n, window_s=round(float(win), 2), net_mm_per_cycle=float(np.linalg.norm(mu[-1] - mu[0])) / (n - 1), net_deg_per_cycle=ang(am[-1], am[0]) / (n - 1),
                step_mm=steps, step_deg=[ang(am[c + 1], am[c]) for c in range(n - 1)], peak_mm_per_cycle=pk, mean_mm=[[float(x) for x in v] for v in mu])


def evaluate(a, tag, V):
    res = dict(tag=tag, variant=V, limits=LIMITS, checks=[], flags=[])
    def check(name, ok, text): res["checks"].append(dict(name=name, ok=bool(ok), text=text))
    jf = os.path.join(HERE, f"quad4_{tag}.json")
    if not os.path.exists(jf):
        res["error"] = f"no result file quad4_{tag}.json: the run did not complete (see shovel_test_{tag}.log)"; return res
    J = json.load(open(jf)); r = J["result"]; Z = np.load(os.path.join(HERE, f"quad4_{tag}.npz"), allow_pickle=True)
    G = np.load(os.path.join(HERE, f"quad4_{tag}_grasp.npz")); t = Z["t"]; t_end = float(t[-1]); res["result"] = r; res["fingers"] = J.get("fingers", {})
    # 1 no drop
    ncyc = (t_end - T_DIG0) / T_CYCLE
    ok = (not r.get("drop")) and (not r.get("crash")) and t_end >= a.t - 0.1
    check("no drop", ok, f"held to {t_end:.1f} s of {a.t:g} s ({int(np.ceil(ncyc - 1e-6))} dig cycles" + ("" if abs(ncyc - round(ncyc)) < 0.02 else ", the last one cut short") + ")" + (f", DROPPED at {r['drop']:.2f} s" if r.get("drop") else "") + (f", CRASH at {r['crash']:.2f} s" if r.get("crash") else "")
          + f"; hand point to grip point max {r['tie_mm']:.1f} mm")
    # 2 shaft motion in the hand
    per = {}
    for k in G.files:
        g = G[k]; per[k.split("_")[-1]] = (float(np.linalg.norm(g[:, 1:4], axis=1).max() * 1e3), float(g[:, 4].max()))
    ptxt = ", ".join(f"hand {h}: {v[0]:.1f} mm / {v[1]:.1f} deg" for h, v in per.items())
    check("shaft slip in the hand", r["grasp_slip_mm"] <= LIMITS["slip_mm"], f"{r['grasp_slip_mm']:.1f} mm (limit {LIMITS['slip_mm']:g}); {ptxt}")
    check("shaft turn in the hand", r["grasp_turn_deg"] <= LIMITS["turn_deg"], f"{r['grasp_turn_deg']:.1f} deg (limit {LIMITS['turn_deg']:g})")
    # 3 creep
    cr = {k.split("_")[-1]: creep(G[k], t_end) for k in G.files}; res["creep"] = cr
    if any(c is None for c in cr.values()): check("no creep", False, "fewer than two dig cycles in the run: cannot be judged")
    else:
        cm = max(c["step_mm"][-1] for c in cr.values()); cd = max(c["step_deg"][-1] for c in cr.values()); nc = max(c["cycles"] for c in cr.values())
        ok = cm <= LIMITS["creep_mm_per_cycle"] and cd <= LIMITS["creep_deg_per_cycle"]
        check("no creep", ok, f"cycle mean moved {cm:.1f} mm and {cd:.1f} deg from cycle {nc - 1} to cycle {nc} (limits {LIMITS['creep_mm_per_cycle']:g} / {LIMITS['creep_deg_per_cycle']:g}); "
              + "; ".join(f"hand {h}: steps " + " ".join(f"{p:.1f}" for p in c["step_mm"]) + " mm, " + " ".join(f"{p:.1f}" for p in c["step_deg"]) + " deg; peak per cycle " + " ".join(f"{p:.1f}" for p in c["peak_mm_per_cycle"]) + " mm" for h, c in cr.items())
              + ("" if ok or nc >= 5 else "; still moving after three cycles: rerun with --t 26.2 to see whether it settles"))
    # monitor file (thermal, prop ceiling, channels over their rating)
    mon = None; mf = sorted(glob.glob(os.path.join(HERE, f"monitor_out_quad_{tag}", "*.json")))
    if mf: mon = json.load(open(mf[-1]))["worst"]; res["monitor"] = {k: dict(ratio=v["ratio"], t=v["t"], where=v["where"], over_s=v["over_s"]) for k, v in mon.items()}
    # 4 prop saturation
    pc = f"; peak flyer thrust / ceiling {mon['prop_ceil']['ratio']:.2f} ({mon['prop_ceil']['where']})" if mon and "prop_ceil" in mon else ""
    check("no prop saturation", r["sat_frac"] == 0, f"saturated {100 * r['sat_frac']:.1f} % of the run" + pc)
    # 5 position error
    check("position error max", r["exy_max"] <= LIMITS["exy_max_cm"], f"{r['exy_max']:.1f} cm (limit {LIMITS['exy_max_cm']:g}); mean {r['exy_mean']:.1f} cm, height {r['ez_max']:.1f} cm, tilt {r['tilt_max']:.1f} deg, J {r['J']:.1f}")
    # 6 hand servos
    rm = np.array([J["fingers"][h]["rms_over_rated"] for h in J["fingers"]]).max(0)
    check("hand servo cord rms <= rated", rm.max() <= LIMITS["cord_rms"], f"base ring {rm[0]:.2f}, curl ring {rm[1]:.2f} x rated (limit {LIMITS['cord_rms']:g}); peak / stall "
          + " ".join(f"{x:.2f}" for x in np.array([J['fingers'][h]['peak_over_stall'] for h in J['fingers']]).max(0)))
    # 7 arm servo thermal ratio: the monitor's worst servo, and each hand arm's worst from the 30 fps load log (10 s rms window, as the monitor)
    os.environ["CEPH_MONITOR"] = "0"
    import cephalo4 as C
    L = Z["load"] * (np.asarray(C.STALL) / np.asarray(C.RATED))[None, None, :]; n10 = int(round(10.0 / np.median(np.diff(t))))
    th = np.sqrt((L[-n10:] ** 2).sum(0) / n10) if len(L) >= n10 else np.sqrt((L ** 2).sum(0) / n10); res["thermal_end"] = th.tolist()
    hand = "; ".join(f"arm {i} worst j{int(th[i].argmax())} {th[i].max():.2f}" for i in (2, 6))
    if mon and "thermal" in mon:
        tr = mon["thermal"]["ratio"]; txt = f"{tr:.2f} x rated at {mon['thermal']['where']} (monitor, 10 s rms; flag above {LIMITS['thermal_flag']:g}); end of run: {hand}"
    else: tr = float(th.max()); txt = f"{tr:.2f} x rated (from the load log: no monitor file); {hand}"
    res["thermal"] = tr
    if tr > LIMITS["thermal_flag"]: res["flags"].append(f"arm servo thermal {txt}")
    check("arm servo thermal (reported)", (tr <= LIMITS["thermal_flag"]) or not a.strict, ("FLAG: " if tr > LIMITS["thermal_flag"] else "") + txt)
    if mon: res["over"] = [f"{k} {v['ratio']:.2f} at {v['where'] or '-'} t {v['t']:.1f} s" for k, v in sorted(mon.items(), key=lambda x: -x[1]["ratio"]) if v["ratio"] > 0.995]
    # 8 clearance (hand_clear.py: hand body as a cylinder on the wrist against the other arms, the EDF, the plate, the other hand)
    env = dict(os.environ, H3C_R=str(a.hand_r / 1000.0), H3C_L=str(a.hand_l / 1000.0))
    out = subprocess.run([sys.executable, "hand_clear.py", f"quad4_{tag}.npz"], cwd=HERE, env=env, capture_output=True, text=True).stdout
    cl = next((json.loads(l[5:]) for l in out.splitlines() if l.startswith("JSON ")), None); res["clearance"] = cl
    if cl is None: check("hand to arm clearance", False, "hand_clear.py gave no result")
    else:
        at = cl["arm"]["at"]
        check("hand to arm clearance", cl["arm"]["mm"] >= LIMITS["clear_mm"], f"{cl['arm']['mm']:.1f} mm (limit {LIMITS['clear_mm']:g}; hand {at[1]} to arm {at[2]} at {at[0]:.1f} s; envelope r {a.hand_r:g} x {a.hand_l:g} mm); "
              f"EDF {cl['edf']['mm']:.0f} mm, plate {cl['plate']['mm']:.0f} mm, hand to hand {cl['hands']['mm']:.0f} mm; flyer discs {r['clr_mm']:.0f} mm")
    return res


def main():
    p = argparse.ArgumentParser(description="Hand work mode shovel test with PASS / FAIL (see the module docstring).")
    p.add_argument("--variant", default="C", help="C (hub C as designed), C2, or a JSON file with hand_variant.py keys")
    p.add_argument("--order", help="pull order: base_first (hub C), curl_first, together, or windows of the closing time 'base=0.45:1,curl=0:0.5'")
    p.add_argument("--mass-g", type=float, help="hand mass, g"); p.add_argument("--com-mm", type=float, help="hand COM from the spigot face, mm")
    p.add_argument("--lever", help="cord levers, mm: 'lag=2.5,k1=6,k2=4,k3=3' (any subset)")
    p.add_argument("--pretension", help="spring pretensions, N m: 'lag=0.006,k1=0.02,k2=0.004,k3=0.02' (any subset)")
    p.add_argument("--base", help="joints on the BASE ring's cord: 'lag,k1,k3'"); p.add_argument("--curl", help="joints on the CURL ring's cord: 'k2'")
    p.add_argument("--force", help="cord force per finger stall/rated, N: 'base=95.5/31.9,curl=95.5/31.9'")
    p.add_argument("--tpu-k", help="TPU link stiffness, N/mm: 'base=27.5,curl=24.9'"); p.add_argument("--preload", type=float, help="hold preload / rated (0.7)")
    p.add_argument("--open", help="open pose, deg: 'lag=47,k1=35,k2=0,k3=0'"); p.add_argument("--set", help="raw JSON merged into the variant last")
    p.add_argument("--shaft-d", type=float, default=28.0, help="shovel shaft diameter, mm (28)"); p.add_argument("--t", type=float, default=13.0, help="run length, s (13 = three dig cycles)")
    p.add_argument("--tclose", type=float, default=0.5, help="fingers close in this time, s (0.5)"); p.add_argument("--ttie", type=float, default=0.7, help="hand-over ties cut at, s (0.7)")
    p.add_argument("--clock", type=float, default=45.0, help="hand clocking on the wrist, deg (45)")
    p.add_argument("--level", default="low", help="hand thrust estimate low|mid|high (the hands do not spin here)"); p.add_argument("--gains", default="quad4_g.json")
    p.add_argument("--hand-r", type=float, default=55.0, help="hand body envelope radius for the clearance check, mm (55 = the old drum, as documented)")
    p.add_argument("--hand-l", type=float, default=110.0, help="hand body envelope length, mm (110)")
    p.add_argument("--tag", help="name of the run (files quad4_<tag>.*, shovel_test_<tag>.json)"); p.add_argument("--reuse", action="store_true", help="evaluate existing files of this tag, no simulation (give the same --t and variant options as the run)")
    p.add_argument("--strict", action="store_true", help="a thermal flag counts as FAIL"); p.add_argument("--env", action="append", help="extra environment for the sim, KEY=VALUE (repeatable)")
    a = p.parse_args()
    os.chdir(HERE); sys.path.insert(0, HERE)
    import hand_variant as HV
    over = variant_overrides(a); V = HV.load(a.variant, over)
    if over and "name" not in over and set(over) - {"order"}: V["name"] += " (modified)"
    tag = a.tag or ("st_" + (V["name"] if a.variant in HV.BUILTIN else os.path.splitext(os.path.basename(a.variant))[0]))
    S = HV.summary(V)
    print(f"shovel test '{tag}': hand {V['name']}  {V['mass_g']:g} g, COM {V['com_mm']:g} mm, shaft D{a.shaft_d:g}, {a.t:g} s")
    for r in ("base", "curl"):
        print(f"  {r} ring cord: " + " + ".join(f"{j} {V['levers_mm'][j]:g} mm" for j in V["rings"][r]) + f" | travel {S[r]['travel_mm']} mm = {S[r]['spool_deg']} deg of spool | needs {S[r]['F_peak_need_N']} N of {S[r]['F_stall_N']} N stall per finger"
              f" | closes during {V['windows'][r][0]:.2f}-{V['windows'][r][0] + V['windows'][r][1]:.2f} of the closing time | joints start at " + ", ".join(f"{j} {v} N" for j, v in S[r]["start_tension_N"].items()))
    for r in ("base", "curl"):
        if S[r]["spool_deg"] > 330: print(f"  WARNING: {r} ring travel needs {S[r]['spool_deg']} deg of spool (servo 360 deg, 30 deg kept in hand)")
    if not a.reuse:
        print("  running the sim ...", flush=True); rc, wall = run_sim(a, tag, over); print(f"  sim finished in {wall:.0f} s (exit {rc}); log shovel_test_{tag}.log")
    res = evaluate(a, tag, V)
    if "error" in res:
        print("  ERROR:", res["error"]); json.dump(res, open(f"shovel_test_{tag}.json", "w"), indent=1); return 2
    for c in res["checks"]: print(f"  {'PASS' if c['ok'] else 'FAIL'}  {c['name']:30s} {c['text']}")
    if res.get("over"): print("  monitor channels at / over their rating: " + "; ".join(res["over"]))
    ok = all(c["ok"] for c in res["checks"]); res["pass"] = ok
    print(f"RESULT: {'PASS' if ok else 'FAIL'}" + (f"  ({len(res['flags'])} flag(s): " + "; ".join(f.split(' (')[0] for f in res["flags"]) + ")" if res["flags"] else "")
          + ("" if ok else "  failed: " + ", ".join(c["name"] for c in res["checks"] if not c["ok"])))
    json.dump(res, open(f"shovel_test_{tag}.json", "w"), indent=1, default=float)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
