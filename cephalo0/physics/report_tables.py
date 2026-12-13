"""stage 6: markdown tables for cephalo0-physics.md, built from the result files (make_note.py calls these).   python3 report_tables.py  prints all of them"""
import os, json, glob
PHYS = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(PHYS, "out")
def J(*p):
    f = os.path.join(OUT, *p)
    return json.load(open(f)) if os.path.exists(f) else None
def f(x, n=2, pct=False, none="-"):
    if x is None: return none
    return (f"{100 * x:.0f} %" if pct else f"{x:.{n}f}")

def t_aero():
    d = J("aero_sens.json")
    if not d: return "(not run)"
    L = ["| case | hover rpm A / B (static, free air) | torque N m, % of 3.6 | hover time min | thrust margin at the limit | closed loop, first variant of the cross-feed (KGYRO_CMD 0, gains 0.5 / 0.2; run for three cases only): lift, tilt at lift, drift 3 s, hold rms x / y m, torque max, mean rpm A / B | closed loop, DELIVERED controller (KGYRO_CMD 1, cross-feed from the commanded speeds, gains 0.5 / 0.2): same quantities |", "|---|---|---|---|---|---|---|"]
    def conv(dd):
        h = dd["hover_last8"]
        return dict(lifted=dd["lifted"], t_lift_s=dd["t_lift_s"], tilt_lift_deg=dd["tilt_max_lift_deg"], drift3_m=dd["drift_3s_m"], hold8_x_rms=h["x_rms"], hold8_y_rms=h["y_rms"], hold8_tilt_deg=h["tilt_max_deg"], torque_max_Nm=h["torque_max"], rpm_A=h["rpm_A"], rpm_B=h["rpm_B"])
    for k, r in d.items():
        c = r.get("closed_loop")
        if k == "nominal" and J("ctl", "prop", "S4_takeoff_cup.json"): c = conv(J("ctl", "prop", "S4_takeoff_cup.json"))
        cl = "static only" if not c else (f"{'lifted' if c['lifted'] else 'NO LIFT'} at {f(c['t_lift_s'], 1)} s, tilt at lift {f(c['tilt_lift_deg'], 1)} deg, {f(c['drift3_m'])} m, hold {f(c['hold8_x_rms'])} / {f(c['hold8_y_rms'])}, tilt max {f(c['hold8_tilt_deg'], 1)} deg, {f(c['torque_max_Nm'])}, {c['rpm_A']:.0f} / {c['rpm_B']:.0f}")
        c2 = r.get("closed_loop_cmd")
        if k == "nominal" and J("ctl", "cmdnom", "S4_takeoff_cup.json"): c2 = conv(J("ctl", "cmdnom", "S4_takeoff_cup.json"))
        cl2 = "not run" if not c2 else (f"{'lifted' if c2['lifted'] else 'NO LIFT'} at {f(c2['t_lift_s'], 1)} s, {f(c2['tilt_lift_deg'], 1)} deg, {f(c2['drift3_m'])} m, hold {f(c2['hold8_x_rms'])} / {f(c2['hold8_y_rms'])}, tilt max {f(c2['hold8_tilt_deg'], 1)} deg, {f(c2['torque_max_Nm'])}, {c2['rpm_A']:.0f} / {c2['rpm_B']:.0f}")
        L.append(f"| {k} | {r['rpm_A']:.0f} / {r['rpm_B']:.0f} | {r['tau_Nm']:.2f}, {100 * r['torque_frac']:.0f} % | {r['hover_min']:.2f} | {100 * r['thrust_margin']:.0f} % | {cl} | {cl2} |")
    return "\n".join(L)

def t_thrust():
    t = J("thrust_table.json")
    if not t: return "(not run)"
    L = ["| rotor A rpm | rotor B rpm | A alone T N / Q N m | B alone T N / Q N m | pair: T_A, T_B N | pair total T N, +-5 % band | pair Q_A = Q_B N m |", "|---|---|---|---|---|---|---|"]
    for x in t:
        T = x["pair"]["T_total"]
        L.append(f"| {x['rpm_A']:.0f} | {x['rpm_B']:.0f} | {x['A_alone']['T']:.2f} / {x['A_alone']['Q']:.2f} | {x['B_alone']['T']:.2f} / {x['B_alone']['Q']:.2f} | {x['pair']['T_A']:.2f}, {x['pair']['T_B']:.2f} | {T:.1f} ({0.95 * T:.1f} to {1.05 * T:.1f}) | {x['pair']['Q_A']:.2f} |")
    return "\n".join(L)

def t_headroom():
    d = J("torque_headroom.json")
    if not d: return "(not run)"
    L = ["| option | mass kg | hover rpm A / B | torque N m | limit N m | % of limit | thrust margin at the limit | speed margin to the limit (both rotors) | 80 % rule | 30 % margin rule |", "|---|---|---|---|---|---|---|---|---|---|"]
    for r in d:
        L.append(f"| {r['label']} | {r['mass_kg']:.2f} | {r['rpm_A']:.0f} / {r['rpm_B']:.0f} | {r['tau_A']:.2f} | {r['limit_Nm']:.2f} | {100 * r['frac_of_limit']:.0f} % | {100 * r['thrust_margin']:.0f} % | {100 * (r['speed_scale_at_limit'] - 1):.1f} % | {'ok' if r['pass_80pct'] else 'over'} | {'ok' if r['pass_margin30'] else 'short'} |")
    return "\n".join(L)

def t_gains_cmd():
    """the three gain sets with the delivered cross-feed (KGYRO_CMD 1): out/ctl/refcmd (v2 gains), midcmd (0.35 / 0.14), cmdnom (0.5 / 0.2, delivered)"""
    d = J("ctl_summary.json"); tl = J("ctl_tally.json")
    if not d: return "(not run)"
    sets = [("refcmd", "0.25 / 0.1, clamp 0.06 (v2)"), ("midcmd", "0.35 / 0.14, clamp 0.23"), ("cmdnom", "**0.5 / 0.2, clamp 0.23 (delivered)**")]
    sets = [x for x in sets if x[0] in d]
    def g(n, *k):
        v = d[n]
        for kk in k:
            if v is None or kk not in v: return None
            v = v[kk]
        return v
    def two(a): return "-" if a is None else f"{a[0]:.2f} / {a[1]:.2f}"
    rows = [
        ("cup take-off: lift s, tilt at lift deg, drift 3 s m", lambda n: f"{g(n,'takeoff','t_lift'):.1f}, {g(n,'takeoff','tilt_lift'):.1f}, {g(n,'takeoff','drift3'):.2f}"),
        ("take-off hold, last 8 s rms x / y m (H1: 0.15)", lambda n: two(g(n, 'takeoff', 'hold8_rms'))),
        ("hold 10 s rms x / y m, tilt deg, stage", lambda n: f"{two(g(n,'hold','rms'))}, {g(n,'hold','tilt'):.1f}, {100*g(n,'hold','stage'):.0f} %"),
        ("tap: tilt deg, excursion m, back within 0.1 m s", lambda n: f"{g(n,'tap','tilt'):.1f}, {g(n,'tap','excursion'):.2f}, {g(n,'tap','t_back'):.2f}"),
        ("yaw 90 deg: time s, tilt deg, excursion m", lambda n: f"{g(n,'yaw','t_reach'):.2f}, {g(n,'yaw','tilt'):.1f}, {g(n,'yaw','excursion'):.2f}"),
        ("draught 1 m/s: tilt deg, excursion m, end m", lambda n: f"{g(n,'draught_1.0','tilt'):.1f}, {g(n,'draught_1.0','excursion'):.2f}, {g(n,'draught_1.0','xy_end'):.2f}"),
        ("CG 1 mm: rms x / y m, xy max m", lambda n: f"{two(g(n,'cg_1mm','rms'))}, {g(n,'cg_1mm','xy_max'):.2f}"),
        ("CG 2 mm: rms x / y m, xy max m, tilt deg", lambda n: f"{two(g(n,'cg_2mm','rms'))}, {g(n,'cg_2mm','xy_max'):.2f}, {g(n,'cg_2mm','tilt'):.1f}"),
        ("CG 3 mm: xy max m, tilt deg, stage", lambda n: f"{g(n,'cg_3mm','xy_max'):.1f}, {g(n,'cg_3mm','tilt'):.1f}, {100*g(n,'cg_3mm','stage'):.0f} %"),
        ("landing flat floor: touch-down m/s, tilt deg, slide m", lambda n: f"{g(n,'landing','vz'):.3f}, {g(n,'landing','tilt'):.1f}, {g(n,'landing','slide'):.3f}"),
    ]
    L = ["| case | " + " | ".join(lab for _, lab in sets) + " |", "|---|" + "---|" * len(sets)]
    for lab, fn in rows:
        L.append(f"| {lab} | " + " | ".join(fn(n) if g(n, 'takeoff') is not None else "-" for n, _ in sets) + " |")
    if tl:
        L.append("| written checks passed (of 11) | " + " | ".join(f"{tl[n]['n_pass']} of {tl[n]['n']}" if n in tl else "-" for n, _ in sets) + " |")
        L.append("| written checks failed | " + " | ".join("; ".join(x["label"].split(" ")[0] + " " + x["file"].replace("S4_", "").replace(".json", "") for x in tl[n]["fails"]) if n in tl else "-" for n, _ in sets) + " |")
    return "\n".join(L)

def t_hover_start():
    """hold 10 s from the nominal hover snapshot with one aero perturbation switched on at t = 0 (lane8f.sh): out/ctl/sh_*/S4_hold.json"""
    names = [("slope_p20", "lift slope +20 %"), ("slope_m20", "lift slope -20 %"), ("cd0_p20", "cd0 +20 %"), ("cd0_m20", "cd0 -20 %"), ("inc_p3", "incidence +3 deg"), ("inc_m3", "incidence -3 deg"), ("kappa_x0.7", "wake factor x 0.7"), ("kappa_x1.3", "wake factor x 1.3")]
    L = ["| aero case (hover start, no take-off) | hold 10 s: xy rms m (x / y), tilt max deg, stage max, torque max N m | verdict (H1 as written: rms below 0.15 m, tilt below 6 deg, stage below 80 %, torque below 3.6 N m) |", "|---|---|---|"]
    any_ = False
    for k, lab in names:
        h = J("ctl", "sh_" + k, "S4_hold.json")
        if not h: continue
        any_ = True; st = h["stats"]
        ok = all(c["ok"] for c in h.get("checks", [])) if h.get("checks") else None
        L.append(f"| {lab} | {f(st.get('x_rms'), 3)} / {f(st.get('y_rms'), 3)}, {f(st.get('tilt_max_deg'), 1)}, {f(st.get('steer_frac_max'), pct=True)}, {f(st.get('torque_max'), 2)} | {'PASS' if ok else 'FAIL' if ok is not None else '-'} |")
    return "\n".join(L) if any_ else "(not run)"

def t_sets():
    d = J("ctl_summary.json")
    return d

def t_seeds():
    L = []
    for kind, title in (("takeoff", "cup take-off"), ("land_bare", "landing, flat floor"), ("land_cup", "landing on the launch cup (hover point 0.19 m off the cup centre)")):
        d = J("ctl", "final_seeds", f"S4_seeds_{kind}.json")
        if not d: L.append(f"{title}: not run"); continue
        L.append(f"**{title}**, {len(d['rows'])} seeds.")
        L.append("")
        keys = list(d["spread"].keys())
        L.append("| seed | " + " | ".join(keys) + " |"); L.append("|---|" + "---|" * len(keys))
        for r in d["rows"]: L.append(f"| {r['seed']} | " + " | ".join(f(r.get(k), 3) for k in keys) + " |")
        L.append("| mean +- std (min, max) | " + " | ".join(f"{d['spread'][k]['mean']:.3f} +- {d['spread'][k]['std']:.3f} ({d['spread'][k]['min']:.3f}, {d['spread'][k]['max']:.3f})" for k in keys) + " |")
        L.append("")
    return "\n".join(L)

def t_f34():
    L = []
    d = J("ctl", "final_s7", "S7_f4_seeds.json")
    if d:
        keys = list(d["spread"].keys())
        L += ["**F4 BMS cut-off at hover (all power gone), 5 seeds**", "", "| seed | " + " | ".join(keys) + " |", "|---|" + "---|" * len(keys)]
        for r in d["rows"]: L.append(f"| {r['seed']} | " + " | ".join(f(r.get(k), 2) for k in keys) + " |")
        L.append("| mean +- std (min, max) | " + " | ".join(f"{d['spread'][k]['mean']:.2f} +- {d['spread'][k]['std']:.2f} ({d['spread'][k]['min']:.2f}, {d['spread'][k]['max']:.2f})" for k in keys) + " |"); L.append("")
    d = J("ctl", "final_s7", "S7_f3_seeds.json")
    if d:
        for g in "AB":
            keys = list(d["spread"][g].keys())
            L += [f"**F3 ESC {g} loses all torque for 1 s at hover (then returns), 5 seeds**", "", "| seed | " + " | ".join(keys) + " |", "|---|" + "---|" * len(keys)]
            for r in d["rows"][g]: L.append(f"| {r['seed']} | " + " | ".join(f(r.get(k), 2) for k in keys) + " |")
            L.append("| mean +- std (min, max) | " + " | ".join(f"{d['spread'][g][k]['mean']:.2f} +- {d['spread'][g][k]['std']:.2f} ({d['spread'][g][k]['min']:.2f}, {d['spread'][g][k]['max']:.2f})" for k in keys) + " |"); L.append("")
    return "\n".join(L) if L else "(not run)"

POL_OK = "pin peak after impact below 2.1 kN (the F4a limit), tilt at impact below 15 deg, final tilt below 30 deg"
def pol_ok(r): return r["hit"] and r["pin_peak_after_impact_N"] < 2100.0 and r["tilt_at_impact_deg"] < 15.0 and r["end_tilt_deg"] < 30.0

def t_policies():
    L = []
    hdr = "| policy | failed ESC | detected after s | body yaw rate peak rad/s | tilt peak deg | fall s | impact speed m/s (down) | tilt at impact deg | blade strike N | pin peak after impact N | rotor rpm A / B at impact | drift m | final tilt deg |"
    def row(r):
        return f"| {r['policy']}: {r['desc']} | {r['failed']} | {f(r['t_detect_s'], 3)} | {f(r['yaw_rate_peak_rad_s'], 1)} | {f(r['tilt_peak_deg'], 1)} | {f(r['fall_time_s'], 2)} | {f(r['impact_speed_m_s'], 2)} | {f(r['tilt_at_impact_deg'], 1)} | {f(r['blade_strike_peak_N'], 0)} | {f(r['pin_peak_after_impact_N'], 0)} | {r['rpm_A_at_impact']:.0f} / {r['rpm_B_at_impact']:.0f} | {f(r['drift_m'], 2)} | {f(r['end_tilt_deg'], 1)} |"
    d = J("ctl", "final_pol", "S7_policies.json")
    if d:
        L += ["**ESC loss that stays, hover at 1.0 m, seed 1**", "", hdr, "|" + "---|" * 13]
        for k, r in d.items():
            if "_s" not in k: L.append(row(r))
        L.append("")
        groups = {}
        for k, r in d.items(): groups.setdefault((r["policy"], r["failed"]), []).append(r)
        if any(len(v) > 1 for v in groups.values()):
            L += [f"**Same, all seeds (5 where run).** Survivable = {POL_OK}. Values are min to max over the seeds.", "", "| policy | failed ESC | seeds | survivable | yaw rate peak rad/s | tilt peak deg | impact speed m/s (down) | tilt at impact deg | blade strike N | pin peak after impact N | final tilt deg |", "|" + "---|" * 11]
            def mm(v, n=1): return f"{min(v):.{n}f} to {max(v):.{n}f}"
            for (pol, g), rs in sorted(groups.items(), key=lambda kv: (kv[0][1], kv[0][0])):
                ok = sum(1 for r in rs if pol_ok(r))
                L.append(f"| {pol}: {rs[0]['desc']} | {g} | {len(rs)} | {ok} of {len(rs)} | {mm([r['yaw_rate_peak_rad_s'] for r in rs])} | {mm([r['tilt_peak_deg'] for r in rs])} | {mm([r['impact_speed_m_s'] for r in rs], 2)} | {mm([r['tilt_at_impact_deg'] for r in rs])} | {mm([r['blade_strike_peak_N'] for r in rs], 0)} | {mm([r['pin_peak_after_impact_N'] for r in rs], 0)} | {mm([r['end_tilt_deg'] for r in rs])} |")
            L.append("")
    d = J("ctl", "final_pol", "S7_policies_lat0.2.json")
    if d:
        L += [f"**Policy a with a delay: the policy starts 0.2 s after the detection (the dwell of the spec rule 4 on top of the 0.09 to 0.10 s of detection), 1.0 m, 5 seeds.** Survivable = {POL_OK}.", "", "| policy | failed ESC | seeds | survivable | yaw rate peak rad/s | tilt peak deg | impact speed m/s (down) | tilt at impact deg | blade strike N | pin peak after impact N | final tilt deg |", "|" + "---|" * 11]
        groups = {}
        for k, r in d.items(): groups.setdefault((r["policy"], r["failed"]), []).append(r)
        def mm(v, n=1): return f"{min(v):.{n}f} to {max(v):.{n}f}"
        for (pol, g), rs in sorted(groups.items(), key=lambda kv: kv[0][1]):
            ok = sum(1 for r in rs if pol_ok(r))
            L.append(f"| {pol}: {rs[0]['desc']} (0.2 s late) | {g} | {len(rs)} | {ok} of {len(rs)} | {mm([r['yaw_rate_peak_rad_s'] for r in rs])} | {mm([r['tilt_peak_deg'] for r in rs])} | {mm([r['impact_speed_m_s'] for r in rs], 2)} | {mm([r['tilt_at_impact_deg'] for r in rs])} | {mm([r['blade_strike_peak_N'] for r in rs], 0)} | {mm([r['pin_peak_after_impact_N'] for r in rs], 0)} | {mm([r['end_tilt_deg'] for r in rs])} |")
        L.append("")
    d = J("ctl", "final_pol", "S7_policies_z0.5.json")
    if d:
        L += ["**ESC loss that stays, hover at 0.5 m (first-flight height limit), seed 1**", "", hdr, "|" + "---|" * 13]
        for k, r in d.items(): L.append(row(r))
        L.append("")
    return "\n".join(L) if L else "(not run)"

def t_sweeps():
    L = ["| sweep | hold: xy rms m, tilt max deg, stage max | tap: tilt max deg, excursion m, back within 0.1 m at s |", "|---|---|---|"]
    for n, lab in (("cmdnom", "nominal sensors"), ("sw_imu2", "IMU noise x2 (gyro and accel)"), ("sw_flow2", "flow delay x2 (80 ms)"), ("sw_rdrop", "range dropout 10 % of samples + 0.3 s every 2 s"), ("sw_all", "all three together (IMU x2, flow delay x2, range dropout)"), ("sw_imu4", "IMU noise x4"), ("sw_flow4", "flow delay x4 (160 ms)")):
        h = J("ctl", n, "S4_hold.json"); t = J("ctl", n, "S4_impulse.json")
        if not h and not t: continue
        hs = (h or {}).get("stats", {}); ts = (t or {}).get("stats", {})
        a = f"{f(hs.get('x_rms'))} / {f(hs.get('y_rms'))}, {f(hs.get('tilt_max_deg'), 1)}, {f(hs.get('steer_frac_max'), pct=True)}" if hs else "-"
        b = f"{f(ts.get('tilt_max_deg'), 1)}, {f(ts.get('xy_max'), 2)}, {f((t or {}).get('t_back'), 2, none='never (8 s)')}" + (" **FAIL (tilt 15 deg limit)**" if ts.get('tilt_max_deg', 0) >= 15.0 else " PASS") if ts else "-"
        L.append(f"| {lab} | {a} | {b} |")
    return "\n".join(L)

if __name__ == "__main__":
    for n in ("t_aero", "t_thrust", "t_headroom", "t_gains_cmd", "t_hover_start", "t_seeds", "t_f34", "t_policies", "t_sweeps"):
        print("=====", n); print(globals()[n]()); print()
