"""Full-robot flight test for a hand3 candidate (hand-prop on arms 2 and 6): runs hand3_fly.py at the three hand thrust
levels and prints a PASS / FAIL table.

usage: python3 flight_test.py <hand mass g> <COM from the spigot mm> <thrust-ceiling scale> [options]
  --prog day|liftoff|short     program (default day)
  --levels low,mid,high        hand thrust levels to run (default all three, run as parallel processes)
  --jobs N                     processes at once (default: all levels)
  --tag NAME                   run folder runs/NAME (default m<mass>_c<com>_s<scale>)
  --reuse                      do not simulate: analyse the results already in the run folder
  --save-baseline              store this run's end state as the reference "final state" (baseline_ref.json)
  --poses FILE                 stand / flight pose file copied into each run folder (default: poses4.json beside this script)
e.g.   python3 flight_test.py 374 54.5 1.0 --tag hubc --save-baseline      (hub C as documented)
       python3 flight_test.py 395 60 0.975

The hand is passed to hand3_params.py through H3_MASS (kg), H3_COM_MM (mm) and H3_TSCALE (multiplies the full-throttle
thrust ceilings of hand3_thrust_cad.json; rotor q/T and the W/N^1.5 power constant are left alone).  Each level runs in
its own folder runs/<tag>/<level>/ (log.txt, h3fly_*.json/.npz, body4_h3d_*.npz, monitor_out_*/).

Criteria (all must hold at a level for PASS):
  complete   the run ends normally: not refused at take-off, no NaN, every skill of the program was reached, the run did
             not stop on the 120 s clock, and the robot ends as in the baseline (plate height within 20 mm, tilt within
             3 deg of the baseline's, position within 0.30 m); without a baseline: last skill reached and end tilt <= 5 deg
  tilt       largest body tilt while airborne (air blend > 0.5)                       <= 5 deg
  legs       hand thrust / its ceiling at the loaded pack voltage, in the fly legs    <= 0.95
  ceiling    time either hand is at >= 0.98 of its ceiling, whole mission             <= 0.5 s
  esc        ESC current / rating, every arm (hands 60 A, XL claw-props 45 A)         <= 1.0
  bus        lowest pack voltage                                                      >= 21 V
Thrust ratios and times are read from the 30 fps frames, as in the project notes; every leg figure (take-off, fly legs,
hover = the airborne idle, land) is the peak of the busier hand in that leg.
Poses: poses4.json beside this script is the documented stand / flight pose pair (= `CEPH_SENSES=0 python3 poses4.py`,
the poses in cephalo1-design-state.md and the ones the documented runs used).  poses4_senses.json is what a plain
`python3 poses4.py` gives today (different stand pose); pass it with --poses to see the sensitivity."""
import os, sys, json, ast, glob, shutil, argparse, subprocess, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
HANDS = (2, 6)
LIM = dict(tilt_air=5.0, leg=0.95, t_ceil=0.5, ceil_frac=0.98, esc=1.0, v_min=21.0, dz=0.020, dtilt=3.0, dxy=0.30, tilt_end=5.0)
BASE = os.path.join(HERE, "baseline_ref.json")


def programs():
    """PROGRAMS of body4h.py, read from the source (importing it would start a monitored sim session)."""
    for node in ast.walk(ast.parse(open(os.path.join(HERE, "body4h.py")).read())):
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "PROGRAMS":
            return ast.literal_eval(node.value)
    raise RuntimeError("PROGRAMS not found in body4h.py")


def launch(rd, lvl, prog, mass_g, com_mm, scale, poses, var=0, tcad=None, extra=None):
    os.makedirs(rd, exist_ok=True)
    shutil.copy(poses, os.path.join(rd, "poses4.json"))
    for f in glob.glob(os.path.join(rd, "h3fly_*")) + glob.glob(os.path.join(rd, "body4_h3d_*")): os.remove(f)
    shutil.rmtree(os.path.join(rd, f"monitor_out_{lvl}_{prog}"), ignore_errors=True)
    env = dict(os.environ, H3_MASS=repr(mass_g * 1e-3), H3_COM_MM=repr(float(com_mm)), H3_DUMP="1")
    env.setdefault("CEPH_PACKS", "2")
    env.pop("H3_TSCALE", None)
    if scale != 1.0: env["H3_TSCALE"] = repr(float(scale))
    env.pop("H3_VAR", None); env.pop("H3_TCAD", None)
    if var: env["H3_VAR"] = str(var)
    if tcad: env["H3_TCAD"] = os.path.abspath(tcad)
    env.pop("H3_BO_MM", None); env.update(extra or {})
    log = open(os.path.join(rd, "log.txt"), "w")
    return subprocess.Popen([sys.executable, os.path.join(HERE, "hand3_fly.py"), lvl, prog], cwd=rd, env=env, stdout=log, stderr=subprocess.STDOUT), log


def analyse(rd, lvl, prog, plan, base=None):
    """Numbers and the pass / fail of each criterion for one level."""
    out = dict(level=lvl, ok={}, why=[])
    logf = os.path.join(rd, "log.txt"); log = open(logf).read() if os.path.exists(logf) else ""
    fj, fz, fd = (os.path.join(rd, f) for f in (f"h3fly_{lvl}_{prog}.json", f"h3fly_{lvl}_{prog}.npz", f"body4_h3d_{lvl}_{prog}.npz"))
    if not (os.path.exists(fj) and os.path.exists(fz) and os.path.exists(fd)):
        tail = [l for l in log.strip().splitlines()[-3:]]
        out.update(crashed=True, why=["no result (run crashed): " + " | ".join(tail)[-200:]]); out["ok"] = dict(complete=False)
        return out
    R = json.load(open(fj)); Z = np.load(fz); Dm = np.load(fd, allow_pickle=False)
    t, fan, ceil, V, I, tilt, z = (Z[k] for k in ("t", "fan", "ceil", "V", "I", "tilt", "z"))
    skill, sidx, air = Dm["skill"], Dm["sidx"], Dm["air"]
    dt = float(np.median(np.diff(t)))
    ratio = fan / ceil; rh = ratio[:, list(HANDS)]; rhm = rh.max(1)
    finite = bool(np.isfinite(Dm["qpos"]).all() and np.isfinite(fan).all())
    # legs: one entry per skill of the program that was reached
    names = [c[0].replace("_", " ") for c in plan]; legs = []; nfly = 0
    for k in range(int(sidx.max()) + 1):
        m = sidx == k
        if not m.any(): continue
        nm = str(skill[m][0]); lab = nm
        if nm == "fly":
            nfly += 1; txt = plan[k][5] if k < len(plan) and len(plan[k]) > 5 else ""
            lab = "fly " + (txt.split()[0] if txt else str(nfly))
        legs.append(dict(k=k, name=nm, label=lab, t0=float(t[m][0]), t1=float(t[m][-1]), hand=float(rhm[m].max()), hand_mean=float(rh[m].mean()),
                         xl=float(np.delete(ratio[m], HANDS, axis=1).max()), airborne=float(air[m].mean())))
    out["legs"] = legs
    fly = [l for l in legs if l["name"] == "fly"]
    hov = (skill == "idle") & (air > 0.99)                           # hover = an idle skill while fully airborne
    if not hov.any(): hov = (air > 0.99) & (np.abs(np.gradient(z, t)) < 0.03)
    at = rhm >= LIM["ceil_frac"]; mid = 0.5 * (t[air > 0.5][0] + t[air > 0.5][-1]) if (air > 0.5).any() else 0.0
    mon = {}
    for f in glob.glob(os.path.join(rd, f"monitor_out_{lvl}_{prog}", "*.json")):
        mon = json.load(open(f))
    mr = mon["runs"][0] if mon.get("runs") else {}
    v_min = min(float(V.min()), mr.get("min_V", 99.0))            # the sim's battery model (frames) and the monitor's own model: the lower one
    out.update(robot_kg=R["robot_kg"], hand_T=R["hand_T"], t_end=float(t[-1]), refused=bool(R["refused"]),
               takeoff=next((l["hand"] for l in legs if l["name"] == "take off"), None), land=next((l["hand"] for l in legs if l["name"] == "land"), None),
               fly=[(l["label"], l["hand"]) for l in fly], fly_max=max([l["hand"] for l in fly], default=None),
               hover=float(rhm[hov].max()) if hov.any() else None, hover_mean=[float(x) for x in rh[hov].mean(0)] if hov.any() else None,
               hover_N=[float(x) for x in fan[hov][:, list(HANDS)].mean(0)] if hov.any() else None,
               t_ceil=float(at.sum() * dt), t_ceil_liftoff=float((at & (t < mid)).sum() * dt), t_ceil_touchdown=float((at & (t >= mid)).sum() * dt),
               hand_peak=float(rhm.max()), xl_peak=float(np.delete(ratio, HANDS, axis=1).max()),
               tilt_air=R["tilt_max_air"], tilt_max=R["tilt_max"], pack_A=max(float(I.max()), mr.get("max_pack_A", 0.0)), v_min=v_min,
               sim_pack_A=float(I.max()), sim_min_V=float(V.min()), mon_pack_A=mr.get("max_pack_A"), mon_min_V=mr.get("min_V"),
               esc_hand_A=max(R["esc_peak_A"][i] for i in HANDS), esc_xl_A=max(a for i, a in enumerate(R["esc_peak_A"]) if i not in HANDS),
               esc_over=max(R["esc_over"]), esc_over_hand=max(R["esc_over"][i] for i in HANDS), edf_ratio=R["edf_ratio_max"],
               servo_max=R["servo_max"], servo_hand=max(R["servo_hand_arms"]), soc_end=R["soc_end"], z_max=R["z_max"],
               end=dict(skill=str(skill[-1]), z=float(z[-1]), tilt=float(tilt[-1]), xy=[float(x) for x in Dm["qpos"][-1, :2]], yaw=float(Dm["yaw"][-1])),
               monitor_over=sorted([(k, round(c["ratio"], 2), c.get("where", ""), round(c.get("over_s", 0.0), 2)) for k, c in mon.get("worst", {}).items() if c["ratio"] > 1.0], key=lambda x: -x[1]))
    # ---- criteria
    why = out["why"]; ok = out["ok"]; e = out["end"]
    reached = [l["name"] for l in legs]
    c = True
    if R["refused"]: c = False; why.append("take-off refused")
    if "NaN at" in log or not finite: c = False; why.append("NaN")
    if reached != names: c = False; why.append(f"program not finished: reached {len(reached)} of {len(names)} skills (last: {reached[-1] if reached else '-'})")
    if t[-1] > 119.0: c = False; why.append("stopped on the 120 s clock")
    b = (base or {}).get(prog, {}).get(lvl)
    if b:
        dz = abs(e["z"] - b["z"]); dtl = abs(e["tilt"] - b["tilt"]); dxy = float(np.hypot(e["xy"][0] - b["xy"][0], e["xy"][1] - b["xy"][1]))
        out["end_vs_base"] = dict(dz=dz, dtilt=dtl, dxy=dxy)
        if dz > LIM["dz"] or dtl > LIM["dtilt"] or dxy > LIM["dxy"]:
            c = False; why.append(f"end state differs from the baseline: height {dz * 1e3:.0f} mm, tilt {dtl:.1f} deg, position {dxy:.2f} m")
    elif e["tilt"] > LIM["tilt_end"]:
        c = False; why.append(f"ends tilted {e['tilt']:.1f} deg")
    ok["complete"] = c
    ok["tilt"] = out["tilt_air"] is not None and out["tilt_air"] <= LIM["tilt_air"]
    if not ok["tilt"]: why.append(f"tilt in the air {out['tilt_air'] if out['tilt_air'] is not None else float('nan'):.1f} deg > {LIM['tilt_air']:.0f}")
    ok["legs"] = out["fly_max"] is None or out["fly_max"] <= LIM["leg"]
    if not ok["legs"]: why.append(f"hand thrust / ceiling {out['fly_max']:.2f} in a fly leg > {LIM['leg']}")
    ok["ceiling"] = out["t_ceil"] <= LIM["t_ceil"] + 1e-9
    if not ok["ceiling"]: why.append(f"hands at their ceiling for {out['t_ceil']:.2f} s > {LIM['t_ceil']} s")
    ok["esc"] = out["esc_over"] <= LIM["esc"]
    if not ok["esc"]: why.append(f"ESC current {out['esc_over']:.2f} x rating")
    ok["bus"] = v_min >= LIM["v_min"]
    if not ok["bus"]: why.append(f"bus {v_min:.2f} V < {LIM['v_min']:.0f} V")
    return out


def f2(x, n=2): return "  - " if x is None else f"{x:.{n}f}"


def table(res, mass_g, com_mm, scale, prog):
    L = [f"flight test: hand {mass_g:g} g, COM {com_mm:g} mm from the spigot, thrust ceiling x {scale:g}, program '{prog}'"
         + (f", robot {res[0]['robot_kg']:.2f} kg" if "robot_kg" in res[0] else "")]
    crit = ["complete", "tilt", "legs", "ceiling", "esc", "bus"]
    L.append("hand thrust / ceiling:")
    nf = max([len(r["fly"]) for r in res if not r.get("crashed")], default=0)
    hd = next(([lab for lab, _ in r["fly"]] for r in res if not r.get("crashed") and len(r["fly"]) == nf), [])
    L.append(f"  {'level':5s} {'ceil N':>6s} | {'take-off':>8s} " + " ".join(f"{h:>9s}" for h in hd) + f" {'hover':>6s} {'land':>6s} | {'t>=0.98':>8s} (lift-off + touchdown)   each column: peak of the busier hand in that leg")
    for r in res:
        if r.get("crashed"): L.append(f"  {r['level']:5s} no result"); continue
        fl = [h for _, h in r["fly"]] + [None] * nf
        L.append(f"  {r['level']:5s} {r['hand_T']:6.2f} | {f2(r['takeoff']):>8s} " + " ".join(f"{f2(fl[i]):>9s}" for i in range(nf)) + f" {f2(r['hover']):>6s} {f2(r['land']):>6s} | {r['t_ceil']:6.2f} s ({r['t_ceil_liftoff']:.2f} + {r['t_ceil_touchdown']:.2f})")
    L.append("flight and power:")
    L.append(f"  {'level':5s} {'tilt air':>8s} {'tilt max':>8s} | {'pack A':>6s} {'min V':>6s} | {'ESC hand A':>10s} {'ESC XL A':>9s} {'x rating':>8s} | {'XL / ceil':>9s} {'EDF / ceil':>10s} | end state")
    for r in res:
        if r.get("crashed"): continue
        e = r["end"]; vb = r.get("end_vs_base")
        L.append(f"  {r['level']:5s} {f2(r['tilt_air'], 1):>8s} {r['tilt_max']:8.1f} | {r['pack_A']:6.0f} {r['v_min']:6.2f} | {r['esc_hand_A']:10.1f} {r['esc_xl_A']:9.1f} {r['esc_over']:8.2f} | {r['xl_peak']:9.2f} {r['edf_ratio']:10.2f} | "
                 f"{e['skill']} at {r['t_end']:.1f} s, plate {e['z'] * 1e3:.0f} mm, tilt {e['tilt']:.1f} deg" + (f" (baseline: {vb['dz'] * 1e3:+.0f} mm / {vb['dtilt']:.1f} deg / {vb['dxy']:.2f} m)" if vb else ""))
    L.append("result:")
    L.append(f"  {'level':5s} " + " ".join(f"{c:>8s}" for c in crit) + " | RESULT")
    for r in res:
        p = all(r["ok"].get(c, False) for c in crit)
        L.append(f"  {r['level']:5s} " + " ".join(f"{('ok' if r['ok'].get(c, False) else 'FAIL'):>8s}" for c in crit) + f" | {'PASS' if p else 'FAIL'}" + ("" if p else ": " + "; ".join(r["why"])))
    allp = all(all(r["ok"].get(c, False) for c in crit) for r in res)
    L.append(f"OVERALL: {'PASS' if allp else 'FAIL'}  (levels: " + ", ".join(f"{r['level']} {'pass' if all(r['ok'].get(c, False) for c in crit) else 'FAIL'}" for r in res) + ")")
    over = {r["level"]: r.get("monitor_over") for r in res if r.get("monitor_over")}
    if over:
        L.append("overload monitor, channels over their rating (not part of the PASS / FAIL):")
        for lv, o in over.items(): L.append(f"  {lv:5s} " + ", ".join(f"{k} {ra:.2f}" + (f" ({w})" if w else "") for k, ra, w, s in o))
    return "\n".join(L), allp


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("mass_g", type=float); ap.add_argument("com_mm", type=float); ap.add_argument("scale", type=float, nargs="?", default=1.0)
    ap.add_argument("--prog", default="day"); ap.add_argument("--levels", default="low,mid,high"); ap.add_argument("--jobs", type=int, default=0)
    ap.add_argument("--tag", default=None); ap.add_argument("--reuse", action="store_true"); ap.add_argument("--save-baseline", action="store_true")
    ap.add_argument("--poses", default=os.path.join(HERE, "poses4.json"))
    a = ap.parse_args()
    levels = [l for l in a.levels.split(",") if l]
    tag = a.tag or f"m{a.mass_g:g}_c{a.com_mm:g}_s{a.scale:g}"
    root = os.path.join(HERE, "runs", tag); plan = programs()[a.prog]
    if not a.reuse:
        t0 = time.time(); todo = list(levels); run = []; jobs = a.jobs or len(levels)
        while todo or run:
            while todo and len(run) < jobs:
                l = todo.pop(0); run.append((l,) + launch(os.path.join(root, l), l, a.prog, a.mass_g, a.com_mm, a.scale, a.poses))
            time.sleep(1.0)
            for it in list(run):
                if it[1].poll() is not None:
                    it[2].close(); run.remove(it); print(f"  {it[0]} finished after {time.time() - t0:.0f} s (exit {it[1].returncode})", flush=True)
    base = json.load(open(BASE)) if os.path.exists(BASE) and not a.save_baseline else None
    res = [analyse(os.path.join(root, l), l, a.prog, plan, base) for l in levels]
    txt, allp = table(res, a.mass_g, a.com_mm, a.scale, a.prog)
    print(txt)
    os.makedirs(root, exist_ok=True)
    open(os.path.join(root, f"summary_{a.prog}.txt"), "w").write(txt + "\n")
    json.dump(dict(mass_g=a.mass_g, com_mm=a.com_mm, scale=a.scale, prog=a.prog, limits=LIM, overall=bool(allp), levels=res), open(os.path.join(root, f"summary_{a.prog}.json"), "w"), indent=1)
    if a.save_baseline:
        B = json.load(open(BASE)) if os.path.exists(BASE) else {}
        B.setdefault(a.prog, {}).update({r["level"]: dict(r["end"], t_end=r["t_end"], hand=dict(mass_g=a.mass_g, com_mm=a.com_mm, scale=a.scale)) for r in res if not r.get("crashed")})
        json.dump(B, open(BASE, "w"), indent=1); print(f"baseline end states saved: {BASE}")
    sys.exit(0 if allp else 1)


if __name__ == "__main__":
    main()
