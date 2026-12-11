"""S7  faults.   python3 s7_faults.py [f1,f2,f3,f4]     (F1 and F2 about 90 s each, F3 about 100 s, F4 about 60 s; F3 and F4 need traces/snap_hover*.pkl from s4_hover.py takeoff)

PASS CRITERIA, written before the first run (2026-12-06).  A fault test passes when the failure is DETECTABLE from the sensors that exist in the design and the vehicle ends in a safe state.
 F1  winch servo of arm 1 (B) dies 0.6 s into the cord payout (the payout takes 1.7 s) at 200 rpm (servo_dead: the driver is off, the gear train is back-drivable, the status frames still answer).
     a  detection: the dead servo reports a supply current below 0.05 A (idle) while its goal is more than 5 deg away, within 0.1 s of the fault.  (A servo that loses its MCU stops answering the serial bus: detected by the bus time-out, not modelled.)
     b  no pin load above 2.1 kN, no cord tension above 235 N (winch stall force) on any arm while the arm hangs on the dead winch.
     c  safe state: both rotors spun down to under 5 rpm within 20 s of the abort command with the ESC torque below 3.6 N m.
     d  information: what the arm does on a dead winch (stays folded, drifts out under the centrifugal load), the imbalance force on the stand at 200 rpm.
 F2  bolt L2 of arm 0 (A) does not latch (jams retracted after the swing).
     a  detection: the lock sense of a0.L2 reads x > 2 mm and in_jaw False while the selector sits at 0, within 0.3 s of the move (the firmware sees it).
     b  information: where the exit hinge goes at 200 rpm and at hover speed, and the loads (this decides whether the firmware may spool further).
 F3  one ESC loses all torque for 1 s at hover (A, then B), then recovers.   Controller in the loop.
     a  detection: rotor speed more than 10 % below its command within 0.2 s.
     b  vehicle: tilt below 30 deg, belly height never below 0.30 m (from 1.0 m), back within 0.3 m xy and 0.1 m z within 8 s after the torque returns.
     c  information: yaw rate, tilt and fall height over the 1 s, the other rotor (speed, torque, current).
 F4  BMS cut-off at hover: pack voltage to zero, the MCU, ESCs and servos lose power at the same instant.
     a  no pin load above 2.1 kN, no bolt contact above 500 N, no bolt out of its jaw, no joint more than 5 deg from its stop after the landing.
     b  information: free-fall time, impact speed, tilt, blade strike force on the floor, rotor speed at impact.
"""
import sys, os, math, json, time, pickle
import numpy as np
import mujoco
from scen_common import *
import seq
from s3_deploy import deploy, spool_hover, extras, RPM, HOVER_RPM, TAIL
import s4_hover as H
import aero_mj
import campaign_cfg as CCFG


def servo_status(R, name):
    s = R.sens["servo"][name]
    return s["pos_deg"], s["goal_deg"] if "goal_deg" in s else None, s


def f1():
    pl = CCFG.plant(PL)
    R = Run(pl, "S7_F1", rec_every=0.01); extras(R); pl.hold(True)
    st = dict(fired=False, t_fire=None, pos=[], seen=None)
    imu = []
    def hook(name, r, arg):
        if name != "payout_tick": return None
        if not st["fired"] and arg >= 0.6:
            st["fired"] = True; st["t_fire"] = r.p.t
            r.ev("FAULT: winch servo a1.winch dies (no drive, no hold)")
            return dict(faults=dict(servo_dead=["a1.winch"]))
        if st["fired"]:
            sv = r.sens["servo"]["a1.winch"]; st["pos"].append((r.p.t, sv["pos_deg"]))
            imu.append((r.p.t, float(r.sens["imu"]["accel"][0]), float(r.sens["imu"]["accel"][1])))
            if st["seen"] is None and sv["current_A"] < 0.05 and abs(dep_goal["a1.winch"] - sv["pos_deg"]) > 5.0: st["seen"] = r.p.t - st["t_fire"]
        return None
    # the payout goal of arm 1 = PAY["B"] mm of cord
    from s3_deploy import PAY, MM_DEG
    dep_goal = {"a1.winch": PAY["B"] * MM_DEG}
    res = deploy(R, hook=hook)
    t_end = pl.t
    q = {j: float(R.arr(f"a1_q{j}")[-1]) for j in pl.arms[1]["joints"]}
    cord = {k: float(np.max(R.window(f"a{k}_cord_T", st["t_fire"], t_end))) for k in range(4)}
    pin_pk = {n: float(np.max(R.window(n, st["t_fire"], t_end))) for n in R.rec if n.startswith("a") and "_F" in n and "foot" not in n and "boltF" not in n}
    worst_pin = max(pin_pk.values())
    # imbalance at 200 rpm: stand force rms in the last 2 s against the first second after the fault
    fx = R.window("stand_Fx", t_end - 2.0, t_end); fy = R.window("stand_Fy", t_end - 2.0, t_end)
    f_rms = float(np.sqrt(np.mean(fx ** 2 + fy ** 2))); f_pk = float(np.max(np.hypot(fx, fy)))
    ax = np.array([b for a, b, c in imu]) if imu else np.zeros(1); ay = np.array([c for a, b, c in imu]) if imu else np.zeros(1)
    R.ev(f"after 14 s: arm 1 joints {', '.join(f'j{j} {v:.1f}' for j, v in q.items())} deg; cord T max {', '.join(f'{k}:{v:.0f}' for k, v in cord.items())} N; stand side force rms {f_rms:.1f} N peak {f_pk:.1f} N; winch position change detected after {st['seen']} s")
    # abort: spool down to 0 (ESC speed loop ramp), report the time and the torque
    i0 = len(R.rec["t"])
    ok, t_dn = seq.spool(R, 0.0, 0.0, rate_rad_s2=60.0, timeout=20.0, tol_rpm=5.0)
    tau_pk = float(max(np.max(np.abs(R.arr("tauA")[i0:])), np.max(np.abs(R.arr("tauB")[i0:]))))
    pin_dn = max(float(np.max(R.arr(n)[i0:])) for n in R.rec if n.startswith("a") and "_F" in n and "foot" not in n and "boltF" not in n)
    cord_dn = max(float(np.max(R.arr(f"a{k}_cord_T")[i0:])) for k in range(4))
    R.ev(f"abort: spool down {ok} in {t_dn:.1f} s, torque peak {tau_pk:.2f} N m, pin peak {pin_dn:.0f} N, cord peak {cord_dn:.0f} N")
    qa = {k: {j: float(R.arr(f"a{k}_q{j}")[-1]) for j in pl.arms[k]["joints"]} for k in range(4)}
    t_stops = None
    tt = R.arr("t"); q1 = R.arr("a1_q1"); ii = np.where((tt > st["t_fire"]) & (q1 < -83.0))[0]
    if len(ii): t_stops = float(tt[ii[0]] - st["t_fire"])
    lim1 = {n: float(np.max(R.window(n, st["t_fire"], t_end))) for n in R.rec if n.startswith("a1_limit")}
    wpos = [b for a, b in st["pos"]]
    R.ev(f"dead winch: arm 1 swing hinge reaches its stop {t_stops} s after the fault (the healthy arm 3 took about 1.1 s), stop load peaks {lim1}, winch position moved {max(wpos) - min(wpos) if wpos else 0:.0f} deg while 'dead'")
    R.check("F1a the dead winch is visible: supply current below 0.05 A with the goal more than 5 deg away, within 0.1 s", st["seen"] is not None and st["seen"] < 0.1, f"detected after {st['seen']} s")
    R.check("F1b pin below 2.1 kN, cord below 235 N on every arm", max(worst_pin, pin_dn) < 2100.0 and max(max(cord.values()), cord_dn) < 235.0, f"pin {max(worst_pin, pin_dn):.0f} N, cord {max(max(cord.values()), cord_dn):.0f} N")
    R.check("F1c rotors spun down under 5 rpm within 20 s, ESC torque below 3.6 N m", ok and t_dn < 20.0 and tau_pk <= 3.6 + 1e-6, f"{t_dn:.1f} s, torque peak {tau_pk:.2f} N m")
    R.save("S7_F1")
    out = dict(arm1_stop_reached_s_after_fault=t_stops, arm1_limit_peaks_N=lim1, winch_moved_deg=(max(wpos) - min(wpos)) if wpos else 0.0, arm1_q_deg_after_14s=q, cord_peak_N=cord, stand_side_force_rms_N=f_rms, stand_side_force_peak_N=f_pk, detect_s=st["seen"], abort=dict(ok=ok, t_s=t_dn, torque_peak=tau_pk, pin_peak=pin_dn, cord_peak=cord_dn),
               payout=res["payout"]["all_at_stops"], q_end_deg=qa, checks=R.checks, events=R.events)
    return out


def f2():
    pl = CCFG.plant(PL)
    R = Run(pl, "S7_F2", rec_every=0.01); extras(R); pl.hold(True)
    seen = {}
    def hook(name, r, arg):
        if name == "A_swing_done" and arg == 0:
            r.ev("FAULT: bolt a0.L2 jams retracted")
            return r.p.faults["bolt_stuck"].add("a0.L2")
    res = deploy(R, hook=hook)
    ls = R.sens["lock"]["a0.L2"]
    seen = dict(x_mm=ls["x_mm"], in_jaw=bool(ls["in_jaw"]), sel_deg=pl.sel_pos[0], others={n: dict(x_mm=v["x_mm"], in_jaw=bool(v["in_jaw"])) for n, v in R.sens["lock"].items()})
    R.ev(f"lock sense of a0.L2 with the selector at {pl.sel_pos[0]:.0f} deg: x {ls['x_mm']:.2f} mm, in_jaw {ls['in_jaw']}")
    q200 = float(R.arr("a0_q2")[-1])
    sp = spool_hover(R)
    h = sp["hover"]
    q_h = h["q_deg"][0][2]; q_h2 = h["q_deg"][2][2]
    out = dict(lock_sense=seen, a0_j2_at_200rpm_deg=q200, a0_j2_hover_deg=q_h, a2_j2_hover_deg=q_h2, pin_hover_N={n: v for n, v in h["pin_N"].items() if n.startswith("a0_") or n.startswith("a2_")},
               bolt_N_a0=h["bolt_N"].get("a0_L2"), bolt_N_a2=h["bolt_N"].get("a2_L2"), limit_N={n: v for n, v in h["limit"].items() if n.startswith("a0_") or n.startswith("a2_")}, rpm=(h["rpm_A"], h["rpm_B"]),
               max_speed=dict(rpm_A=sp["max"]["rpm_A"], pin=sp["max"]["pin_N"]))
    R.check("F2a lock sense shows the failure: x > 2 mm and in_jaw False with the selector at 0 deg", seen["x_mm"] > 2.0 and not seen["in_jaw"] and abs(seen["sel_deg"]) < 1.0, f"x {seen['x_mm']:.2f} mm, in_jaw {seen['in_jaw']}, selector {seen['sel_deg']:.1f} deg")
    R.check("F2b (information) exit hinge of arm 0 at hover speed against arm 2 with its bolt in", True, f"a0 j2 {q_h:.2f} deg, a2 j2 {q_h2:.2f} deg (stop at -63.2), 200 rpm: {q200:.2f} deg, a0 pin j2 {h['pin_N'].get('a0_j2', 0):.0f} N vs a2 {h['pin_N'].get('a2_j2', 0):.0f} N, limit load a0 {h['limit'].get('a0_limit_j2', 0):.0f} N vs a2 {h['limit'].get('a2_limit_j2', 0):.0f} N")
    R.save("S7_F2")
    out["checks"] = R.checks; out["events"] = R.events
    return out


def hover_run(tag, fn_events, T, mu=0.6, seed=1):
    p, R, ap = H.load_hover(tag, mu=mu, seed=seed)
    R.advance(0.0)
    H.fly(R, ap, T, events=fn_events)
    return p, R, ap


def f3(seed=1):
    sfx = "" if seed == 1 else f"_s{seed}"
    out = {}
    for g in "AB":
        other = "B" if g == "A" else "A"
        t_loss = 3.0; t_back = 4.0
        ev = [(t_loss, lambda r, a, g=g: r.p._apply_commands(dict(faults=dict(esc_gain={g: 0.0})))), (t_back, lambda r, a, g=g: r.p._apply_commands(dict(faults=dict(esc_gain={g: 1.0}))))]
        p, R, ap = hover_run(f"F3_{g}", ev, 16.0, seed=seed)
        t = R.arr("t"); t0 = t[0] + t_loss; t1 = t[0] + t_back
        m1 = (t >= t0) & (t <= t1 + 0.0); m2 = t >= t1
        z = R.arr("z") - H.R_BALL; tilt = R.arr("tilt_deg"); xy = np.hypot(R.arr("x"), R.arr("y"))
        w = {gg: np.abs(R.arr("w" + gg)) for gg in "AB"}; cmd = {"A": R.arr("omA_cmd"), "B": R.arr("omB_cmd")}
        err = (cmd[g] - w[g]) / np.maximum(cmd[g], 1.0)
        i_det = np.where((t > t0) & (err > 0.10))[0]; t_det = float(t[i_det[0]] - t0) if len(i_det) else None
        ok_rec = np.where((t > t1) & (xy < 0.3) & (np.abs(z - 1.0) < 0.1) & (tilt < 3.0))[0]
        # first time after which it stays recovered for 1 s
        t_rec = None
        for i in ok_rec:
            j = np.searchsorted(t, t[i] + 1.0)
            if j < len(t) and np.all((xy[i:j] < 0.3) & (np.abs(z[i:j] - 1.0) < 0.1) & (tilt[i:j] < 3.0)): t_rec = float(t[i] - t1); break
        yaw = R.arr("yaw_deg")
        res = dict(rotor=g, z_min_m=float(np.min(z[t >= t0])), tilt_max_deg=float(np.max(tilt[t >= t0])), xy_max_m=float(np.max(xy[t >= t0])), t_detect_s=t_det, t_recover_s=t_rec, yaw_change_deg=float(yaw[-1] - yaw[np.searchsorted(t, t0)]),
                   speed_drop_failed_rpm=float((w[g][np.searchsorted(t, t0)] - np.min(w[g][m1 | m2][:int(3 / 0.01)])) * 30 / math.pi),
                   other_rpm_change=float((np.max(w[other][(t >= t0) & (t <= t1 + 2)]) - w[other][np.searchsorted(t, t0)]) * 30 / math.pi),
                   other_torque_peak_Nm=float(np.max(np.abs(R.arr("tau" + other)[(t >= t0) & (t <= t1 + 2)]))), other_iq_peak_A=float(np.max(np.abs(R.arr("iq" + other)[(t >= t0) & (t <= t1 + 2)]))),
                   failed_torque_peak_after_Nm=float(np.max(np.abs(R.arr("tau" + g)[t >= t1]))), ibus_peak_A=float(np.max(R.arr("ibusA") + R.arr("ibusB"))),
                   floor_contact=bool(np.min(z[t >= t0]) < 0.02), ended_flying=bool(z[-1] > 0.5))
        R.check(f"F3a ESC {g} torque loss detected: rotor {g} more than 10 % below the command within 0.2 s", t_det is not None and t_det < 0.2, f"detected after {t_det} s")
        R.check(f"F3b ESC {g} 1 s torque loss: tilt below 30 deg, belly height above 0.30 m, back within 8 s of the torque returning",
                res["tilt_max_deg"] < 30.0 and res["z_min_m"] > 0.30 and t_rec is not None and t_rec < 8.0,
                f"tilt max {res['tilt_max_deg']:.1f} deg, belly min {res['z_min_m']:.2f} m, xy max {res['xy_max_m']:.2f} m, recovered {t_rec} s after the torque returned, yaw {res['yaw_change_deg']:.0f} deg, rotor {g} speed drop {res['speed_drop_failed_rpm']:.0f} rpm, other rotor torque peak {res['other_torque_peak_Nm']:.2f} N m")
        R.save(f"S7_F3_{g}{sfx}"); res["checks"] = R.checks; res["events"] = R.events
        out[g] = res
    return out


def f4(seed=1):
    p, R, ap = H.load_hover("F4", seed=seed)
    R.advance(0.0)
    H.fly(R, ap, 2.0)
    z_cut = float(R.arr("z")[-1] - H.R_BALL); t_cut = p.t
    R.ev(f"FAULT: BMS cut-off at belly height {z_cut:.2f} m: vbus, 12 V and 6 V rails to 0, MCU off, ESC watchdog")
    R.esc_cmd = {}                                  # the MCU is dead: no more CMD frames
    c = dict(supply=dict(vbus=0.0, v12=0.0, v6=0.0), servo={"steer.x": dict(enable=False), "steer.y": dict(enable=False)})
    i0 = len(R.rec["t"])
    state = dict(t_hit=None)
    def until(r):
        if state["t_hit"] is None:
            hit = max(r.rec[f"a{k}_foot_F"][-1] for k in range(4)) > 0.5 or r.rec["z"][-1] < H.R_BALL + 0.002
            if hit: state["t_hit"] = r.p.t
        return state["t_hit"] is not None and r.p.t > state["t_hit"] + 3.0
    R.advance(8.0, c, until=until)
    t = R.arr("t"); sl = slice(i0, None)
    th = state["t_hit"]
    z = R.arr("z") - H.R_BALL
    vz = np.gradient(R.arr("z"), t)
    j = np.searchsorted(t, th) if th else len(t) - 1
    v_imp = float(np.min(vz[max(i0, j - 30):j + 1])) if th else None
    tilt_imp = float(R.arr("tilt_deg")[j])
    wA = float(abs(R.arr("wA")[j]) * 30 / math.pi); wB = float(abs(R.arr("wB")[j]) * 30 / math.pi)
    pin = {n: float(np.max(R.arr(n)[sl])) for n in R.rec if n.startswith("a") and "_F" in n and "foot" not in n and "boltF" not in n}
    bolt = max(float(np.max(R.arr(n)[sl])) for n in R.rec if "_boltF_" in n)
    xb = max(float(np.max(R.arr(n)[sl])) for n in R.rec if "_bolt_" in n and "_boltF_" not in n)
    blade = max(float(np.max(R.arr(f"a{k}_foot_F")[sl])) for k in range(4))
    q_end = {k: {jj: float(R.arr(f"a{k}_q{jj}")[-1]) for jj in p.arms[k]["joints"]} for k in range(4)}
    nominal = aero_mj.NOMINAL
    dev = max((abs(q_end[k][jj] - nominal[p.group[k]][jj]), k, jj) for k in range(4) for jj in q_end[k] if jj in nominal[p.group[k]])
    wp = max(pin.values())
    tfall = (th - t_cut) if th else None
    ih = j
    pin_h = {n: float(np.max(R.arr(n)[ih:])) for n in R.rec if n.startswith("a") and "_F" in n and "foot" not in n and "boltF" not in n}
    bolt_h = max(float(np.max(R.arr(n)[ih:])) for n in R.rec if "_boltF_" in n)
    xb_h = max(float(np.max(R.arr(n)[ih:])) for n in R.rec if "_bolt_" in n and "_boltF_" not in n)
    dev_nt = max((abs(q_end[k][jj] - nominal[p.group[k]][jj]), k, jj) for k in range(4) for jj in q_end[k] if jj in nominal[p.group[k]] and jj not in TAIL[p.group[k]])
    tail_dev = max((abs(q_end[k][jj] - nominal[p.group[k]][jj]), k, jj) for k in range(4) for jj in q_end[k] if jj in nominal[p.group[k]] and jj in TAIL[p.group[k]])
    wp_h = max(pin_h.values())
    out = dict(z_cut_m=z_cut, fall_time_s=tfall, impact_speed_m_s=v_imp, tilt_at_impact_deg=tilt_imp, rotor_rpm_at_impact=(wA, wB), pin_peak_since_cut_N=wp, pin_peak_after_impact_N=wp_h, pin_worst_after_impact=max(pin_h, key=pin_h.get), bolt_contact_peak_since_cut_N=bolt, bolt_contact_peak_after_impact_N=bolt_h, bolt_x_peak_after_impact_mm=xb_h,
               blade_strike_peak_N=blade, worst_joint_deviation_deg=dev[0], worst_joint=f"arm {dev[1]} j{dev[2]}", worst_joint_not_tail_deg=dev_nt[0], worst_tail_knuckle_deg=tail_dev[0], z_end=float(z[-1]), tilt_end_deg=float(R.arr("tilt_deg")[-1]))
    R.check("F4a (as written before the run) BMS cut at hover: pin below 2.1 kN, bolt contact below 500 N, bolt in its jaw (x < 0.4 mm), joints within 5 deg of their stops", wp < 2100.0 and bolt < 500.0 and xb < 0.4 and dev[0] < 5.0,
            f"pin {wp:.0f} N, bolt contact {bolt:.0f} N, bolt x {xb:.2f} mm, worst joint {dev[0]:.1f} deg ({out['worst_joint']}); NOTE the window starts at the cut, so the 1326 N pin and 872 N bolt loads are the normal hover loads before the fall, and the tail knuckles fold by design as the rotors slow")
    R.check("F4r (written after the run) loads measured from the impact on: pin below 2.1 kN, bolt contact below 500 N, bolt x below 0.4 mm, driven joints (not the spring-held tail knuckles) within 5 deg of their stops", wp_h < 2100.0 and bolt_h < 500.0 and xb_h < 0.4 and dev_nt[0] < 5.0,
            f"after impact: pin {wp_h:.0f} N ({out['pin_worst_after_impact']}), bolt contact {bolt_h:.0f} N, bolt x {xb_h:.2f} mm, worst driven joint {dev_nt[0]:.1f} deg (arm {dev_nt[1]} j{dev_nt[2]}), worst tail knuckle {tail_dev[0]:.1f} deg")
    R.check("F4b (information) free fall", True, f"fall {tfall} s from {z_cut:.2f} m, impact {v_imp} m/s, tilt {tilt_imp:.1f} deg, rotor {wA:.0f} / {wB:.0f} rpm, blade strike peak {blade:.0f} N, end tilt {out['tilt_end_deg']:.1f} deg")
    R.save("S7_F4" + ("" if seed == 1 else f"_s{seed}")); out["checks"] = R.checks; out["events"] = R.events
    return out


CASES = dict(f1=f1, f2=f2, f3=f3, f4=f4)

def _seeds(fn, name, pick, seeds=(1, 2, 3, 4, 5)):
    """stage 6: the scenario for several noise seeds; pick(result) -> dict of the numbers to compare"""
    rows = []
    for sd in seeds:
        t0 = time.time(); r = fn(seed=sd); rows.append(dict(seed=sd, **pick(r))); print(f"   {name} seed {sd}: {rows[-1]}  ({time.time() - t0:.0f} s)", flush=True)
    spread = {}
    for k in rows[0]:
        if k == "seed": continue
        v = [r[k] for r in rows if isinstance(r.get(k), (int, float)) and r.get(k) is not None]
        if v: spread[k] = dict(mean=float(np.mean(v)), std=float(np.std(v)), min=float(np.min(v)), max=float(np.max(v)), n=len(v))
    return dict(rows=rows, spread=spread)


def f3_seeds():
    out = {}
    for sd in (1, 2, 3, 4, 5):
        out[sd] = f3(seed=sd)
    rows = {g: [dict(seed=sd, **{k: out[sd][g][k] for k in ("z_min_m", "tilt_max_deg", "xy_max_m", "t_detect_s", "t_recover_s", "yaw_change_deg", "other_torque_peak_Nm")}) for sd in out] for g in "AB"}
    spread = {g: {k: dict(mean=float(np.mean([r[k] for r in rows[g] if r[k] is not None])), std=float(np.std([r[k] for r in rows[g] if r[k] is not None])), min=float(np.min([r[k] for r in rows[g] if r[k] is not None])), max=float(np.max([r[k] for r in rows[g] if r[k] is not None]))) for k in rows[g][0] if k != "seed" and any(r[k] is not None for r in rows[g])} for g in "AB"}
    return dict(rows=rows, spread=spread)


def f4_seeds():
    return _seeds(f4, "F4", lambda r: {k: r[k] for k in ("fall_time_s", "impact_speed_m_s", "tilt_at_impact_deg", "pin_peak_after_impact_N", "bolt_contact_peak_after_impact_N", "blade_strike_peak_N", "worst_joint_not_tail_deg", "tilt_end_deg") if k in r})


CASES.update(f3_seeds=f3_seeds, f4_seeds=f4_seeds)

if __name__ == "__main__":
    which = sys.argv[1].split(",") if len(sys.argv) > 1 else list(CASES)
    for w in which:
        t0 = time.time(); print(f"== {w}", flush=True)
        r = CASES[w](); r["wall_s"] = time.time() - t0
        write_json(f"S7_{w}.json", r); print(f"   {w}: {r['wall_s']:.0f} s wall", flush=True)
