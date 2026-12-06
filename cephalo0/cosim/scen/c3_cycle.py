"""C3  full cycle: deploy to propeller mode by the firmware sequencer, take-off from the launch cup, hover 10 s, tap, draught, land, spin-down, park, retract to ball mode.
     python3 scen/c3_cycle.py       BACKGROUND JOB, about 12 to 16 min wall (aero on: about 5 s wall per sim s).  Log: traces/C3_cycle.log

COMMAND SCRIPT (written before the run, 2026-12-06).  5.26 kg robot (extra 0.25 kg), launch cup (physics/pads.py cup), floor mu 0.6, SoC 0.90, seed 1, ESC firmware on the PM motor model,
pack sag model, BMS, servo buses, ring, CAN, sensor link, all real firmware.  Only these operator events are given, everything else is the firmware's own sequencing:
  t = 1.5 s     CMD_ARM
  t = 2.0 s     CMD_PROP                           (deploy sequence; FSM goes to PROP_READY by itself)
  PROP_READY +1.0 s    CMD_TAKEOFF                 (spool, lift-off, climb to the firmware hover height)
  H0 = first time the belly is above 0.90 m
  H0 + 10 s     tap: body velocity +0.15 m/s (x), body rates (-0.4, +0.6, 0) rad/s [as physics S4 H2]
  H0 + 20 s     draught 0.3 m/s along +x switched on  [physics S4 H3]
  H0 + 28 s     draught off, CMD_LAND               (PROP_LAND, TOUCHDOWN, SPINDOWN, PARK by the firmware)
  PROP_READY (parked) +2 s   CMD_STOW               (STOW_PROP -> BALL)
CRITERIA (fixed before the run)
  C3-1  deploy: PROP_READY within 60 s of CMD_PROP, no fault, both pins out, lock bits read 'prop' for all arms (by the harness definition of the bits)
  C3-2  take-off: spool and lift: PROP_FLY and belly above 0.9 m within 25 s of CMD_TAKEOFF  [physics H0]
  C3-3  tilt below 12 deg during the lift and drift below 0.5 m in the first 3 s of flight  [H0]
  C3-4  hover 10 s at 1.0 m: horizontal rms below 0.15 m, tilt max below 6 deg, stage servos below 80 percent of travel, rotor torque below 3.6 N m, bus current below 80 A  [H1]
  C3-5  tap: peak tilt below 15 deg, back within 0.1 m inside 8 s  [H2]
  C3-6  draught 0.3 m/s: tilt below 20 deg, excursion below 1.5 m, stage below 90 percent  [H3]
  C3-7  landing: touch-down speed below 0.5 m/s, tilt below 10 deg, slide below 0.3 m, no foot contact above 20 N  [L1]
  C3-8  spin-down and park: FSM PROP_READY again within 60 s of touch-down, rotors stopped, pins in
  C3-9  retract: BALL within 60 s of CMD_STOW, all four arms within 0.5 deg of stowed, stow lock bits set  [S6 criterion; physics S6 FAILS it at 0.87 deg]
  C3-10 pack: minimum terminal voltage in flight above 27 V (no BATT_CRIT), no BMS trip, no brown-out of an ESC or rotor board (no reset)
  C3-11 no fault active at any time except as listed in the notes; firmware control loop count rate within 2 percent of 500 Hz during hover, max gap below 4 ms
  C3-12 hover rotor speeds within 10 percent of physics S3 hover (A 1744 rpm, B 2045 rpm at its hover mass)  (info)
"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flight_common import *

CR = [("C3-1", "deploy to PROP_READY < 60 s, pins out, prop lock bits", 0), ("C3-2", "take-off: belly > 0.9 m within 25 s of CMD_TAKEOFF", 0), ("C3-3", "lift tilt < 12 deg, drift < 0.5 m in 3 s", 0),
      ("C3-4", "hover 10 s: rms < 0.15 m, tilt < 6, stage < 80 %, torque < 3.6, bus < 80 A", 0), ("C3-5", "tap: tilt < 15, back within 0.1 m in 8 s", 0), ("C3-6", "draught 0.3: tilt < 20, excursion < 1.5, stage < 90 %", 0),
      ("C3-7", "landing: v < 0.5, tilt < 10, slide < 0.3, foot < 20 N", 0), ("C3-8", "spin-down and park: PROP_READY < 60 s, stopped, pins in", 0), ("C3-9", "retract: BALL < 60 s, arms within 0.5 deg, stow bits", 0),
      ("C3-10", "pack > 27 V, no BMS trip, no board reset", 0), ("C3-11", "no unlisted fault, control loop 500 Hz +-2 %, gap < 4 ms", 0), ("C3-12", "hover rpm within 10 % of S3 (info)", 1)]

def main(tag="C3_cycle", seed=1, soc0=0.9, **wkw):
    S = Scn(tag, "full cycle", CR)
    w = make_world(seed=seed, soc0=soc0, **wkw)
    w.run(1.5); w.operator("CMD_ARM"); w.run(0.5)
    w.operator("CMD_PROP"); t_prop = w.t_us * 1e-6
    ok, dt = run_phase(w, S, "deploy", lambda w: w.fstate() in (fw.SI["PROP_READY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 60.0)
    lm = w.lock_bits(); pins = (w.sens["rotor"]["A"]["pin_in"], w.sens["rotor"]["B"]["pin_in"])
    prop_ok = all(((lm[r] >> 1) & 1) and ((lm[r] >> 4) & 1) for r in (0, 1))
    S.check("C3-1", dt, hz(w) == "PROP_READY" and dt < 60 and not any(pins) and prop_ok and w.fl.info()[0] == 0, f"state {hz(w)}, lock bits {lm}, pin_in {pins} (False = pin out), faults {w.fl.info()[0]:.0f}")
    if hz(w) != "PROP_READY":
        S.note("deploy failed: later phases skipped"); w.save(tag); S.write(); return S
    w.run(1.0); w.operator("CMD_TAKEOFF"); t_to = w.t_us * 1e-6
    ok_s, _ = run_phase(w, S, "spool", lambda w: w.fstate() in (fw.SI["PROP_FLY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"], fw.SI["SPINDOWN"]), 40.0)
    ok_l, _ = run_phase(w, S, "lift", lambda w: w.truth()["pos"][2] - R_BALL > 0.90 or w.fstate() != fw.SI["PROP_FLY"], 25.0)
    t_h0 = w.t_us * 1e-6; reached = (w.truth()["pos"][2] - R_BALL > 0.90) and hz(w) == "PROP_FLY"
    S.check("C3-2", t_h0 - t_to, reached and (t_h0 - t_to) < 25.0, f"state {hz(w)}, belly {w.truth()['pos'][2]-R_BALL:.2f} m after {t_h0 - t_to:.1f} s")
    A = w.array(); C = w.cols(); col = lambda n: A[:, C.index(n)]; t = col("t")
    if not reached:
        S.note("hover height not reached: later phases skipped"); w.save(tag); S.write(); return S
    i_lift = int(np.argmax((t > t_to) & (col("z") - R_BALL > 0.05))); t_lift = t[i_lift]; ox, oy = col("x")[i_lift], col("y")[i_lift]
    sl = (t >= t_lift - 0.5) & (t <= t_h0); tilt_lift = float(np.max(col("tilt_deg")[sl]))
    s3 = (t >= t_lift) & (t <= t_lift + 3.0); drift = float(np.max(np.hypot(col("x")[s3] - ox, col("y")[s3] - oy)))
    S.data.update(t_lift_s=float(t_lift - t_to), tilt_lift_deg=tilt_lift, drift_3s_m=drift)
    S.check("C3-3", tilt_lift, tilt_lift < 12.0 and drift < 0.5, f"lift-off at {t_lift - t_to:.1f} s after CMD_TAKEOFF, drift {drift:.2f} m")
    # hover, tap, draught, land by the script
    ev = {}
    w.run(10.0)
    ev["tap"] = w.t_us * 1e-6; w.p.kick(dv=(0.15, 0, 0), dw_body=(-0.4, 0.6, 0.0)); w.events.append((ev["tap"], "tap"))
    w.run(10.0)
    ev["draught"] = w.t_us * 1e-6; w.p.wind = np.array([0.3, 0.0, 0.0]); w.events.append((ev["draught"], "draught 0.3 m/s on"))
    w.run(8.0)
    ev["land"] = w.t_us * 1e-6; w.p.wind = np.zeros(3); w.operator("CMD_LAND")
    st_before = hz(w)
    td = dict(t=None)
    def detect(w):
        if td["t"] is None and w.k % 25 == 0 and w.p.d.ncon > 0:
            p = w.p
            for i in range(p.d.ncon):
                c = p.d.contact[i]
                if (p.floor_geom in (c.geom1, c.geom2) or (p.pad_geom >= 0 and p.pad_geom in (c.geom1, c.geom2))) and (c.geom1 in p.ball_geoms or c.geom2 in p.ball_geoms):
                    tr = p.truth(); R = tr["R"]
                    td.update(t=w.t_us * 1e-6, vz=float(tr["v_world"][2]), tilt=math.degrees(math.acos(max(-1, min(1, R[2, 2])))), x=float(tr["pos"][0]), y=float(tr["pos"][1])); break
    ok_ld, _ = run_phase_cb(w, S, "land->spindown", lambda w: w.fstate() in (fw.SI["SPINDOWN"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 40.0, detect)
    t_td_state = w.t_us * 1e-6
    ok_pk, _ = run_phase(w, S, "park", lambda w: w.fstate() in (fw.SI["PROP_READY"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 60.0)
    w.run(2.0)
    A = w.array(); t = A[:, 0]; col = lambda n: A[:, C.index(n)]
    # ---- hover window metrics
    def win(a, b): return (t >= a) & (t <= b)
    h = win(t_h0, ev["tap"]); xs = col("x")[h] - ox; ys = col("y")[h] - oy
    rms = float(np.sqrt(np.mean(xs ** 2 + ys ** 2))); tmax = float(np.max(col("tilt_deg")[h]))
    stage = float(max(np.max(np.abs(col("steerx")[h])), np.max(np.abs(col("steery")[h]))) / STAGE_MAX_DEG); tq = float(max(np.max(np.abs(col("tqA")[h])), np.max(np.abs(col("tqB")[h])))); ib = float(np.max(col("ibusA")[h] + col("ibusB")[h]))
    S.data["hover"] = dict(rms_m=rms, tilt_max=tmax, stage_frac=stage, torque_max=tq, ibus_max=ib, rpmA=float(np.mean(np.abs(col("wA")[h])) * 30 / math.pi), rpmB=float(np.mean(np.abs(col("wB")[h])) * 30 / math.pi), z_mean=float(np.mean(col("z")[h]) - R_BALL))
    S.check("C3-4", rms, rms < 0.15 and tmax < 6.0 and stage < 0.8 and tq < 3.6 and ib < 80.0, f"rms {rms:.3f} m, tilt {tmax:.1f}, stage {100*stage:.0f} %, torque {tq:.2f}, bus {ib:.1f} A, z {S.data['hover']['z_mean']:.2f}")
    h2 = win(ev["tap"], ev["draught"]); xy2 = np.hypot(col("x")[h2] - ox, col("y")[h2] - oy); tt2 = t[h2]
    back = np.where((xy2 < 0.1) & (tt2 > ev["tap"] + 0.5))[0]; t_back = float(tt2[back[0]] - ev["tap"]) if len(back) else None
    tp = float(np.max(col("tilt_deg")[h2])); S.data["tap"] = dict(tilt_peak=tp, t_back=t_back, excursion=float(np.max(xy2)))
    S.check("C3-5", tp, tp < 15.0 and t_back is not None and t_back < 8.0, f"peak tilt {tp:.1f}, back within 0.1 m at {t_back}, excursion {np.max(xy2):.2f} m")
    h3 = win(ev["draught"], ev["land"]); xy3 = np.hypot(col("x")[h3] - ox, col("y")[h3] - oy); tl3 = float(np.max(col("tilt_deg")[h3]))
    st3 = float(max(np.max(np.abs(col("steerx")[h3])), np.max(np.abs(col("steery")[h3]))) / STAGE_MAX_DEG); S.data["draught"] = dict(tilt=tl3, excursion=float(np.max(xy3)), stage=st3)
    S.check("C3-6", tl3, tl3 < 20.0 and np.max(xy3) < 1.5 and st3 < 0.9, f"tilt {tl3:.1f}, excursion {np.max(xy3):.2f} m, stage {100*st3:.0f} %")
    foot = float(max(np.max(col(f"foot{k}")[win(ev['land'], t[-1])]) for k in range(4)))
    if td["t"] is not None:
        xe = A[np.searchsorted(t, td["t"] + 4.0).clip(0, len(t) - 1), C.index("x")]; ye = A[np.searchsorted(t, td["t"] + 4.0).clip(0, len(t) - 1), C.index("y")]
        slide = math.hypot(xe - td["x"], ye - td["y"]); S.data["touchdown"] = dict(td, slide=slide, foot_peak=foot)
        S.check("C3-7", abs(td["vz"]), abs(td["vz"]) < 0.5 and td["tilt"] < 10.0 and slide < 0.3 and foot < 20.0, f"v {td['vz']:.2f} m/s, tilt {td['tilt']:.1f}, slide {slide:.2f} m, foot peak {foot:.1f} N, at {td['t'] - ev['land']:.1f} s after CMD_LAND")
    else: S.check("C3-7", None, False, "no touch-down detected")
    pins = (w.sens["rotor"]["A"]["pin_in"], w.sens["rotor"]["B"]["pin_in"]); wA, wB = w.truth()["wA"], w.truth()["wB"]
    S.check("C3-8", w.t_us * 1e-6 - t_td_state, hz(w) == "PROP_READY" and all(pins) and abs(wA) < 1 and abs(wB) < 1, f"state {hz(w)}, pins in {pins}, w {wA:.2f} {wB:.2f}")
    # ---- retract
    if hz(w) == "PROP_READY":
        w.operator("CMD_STOW"); t_st = w.t_us * 1e-6
        ok_b, dtb = run_phase(w, S, "stow", lambda w: w.fstate() in (fw.SI["BALL"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 60.0)
        w.run(1.0)
        sw = [w.swing_deg(k) for k in range(4)]; lm = w.lock_bits(); j1 = [math.degrees(w.p.d.qpos[w.p.q_adr(f"a{k}_j1")]) for k in (1, 3)]
        worst = max(abs(sw[0]), abs(sw[2]), abs(sw[1]), abs(sw[3]), abs(j1[0]), abs(j1[1]))
        S.data["stow_end"] = dict(swing=sw, j1=j1, lock=lm, worst_deg=worst)
        S.check("C3-9", worst, hz(w) == "BALL" and dtb < 60.0 and worst < 0.5 and all((lm[r] & 9) == 9 for r in (0, 1)), f"state {hz(w)}, A j2 {[round(sw[0],2), round(sw[2],2)]}, B j0 {[round(sw[1],2), round(sw[3],2)]} j1 {[round(x,2) for x in j1]}, lock {lm}")
    else: S.check("C3-9", None, False, f"not parked: state {hz(w)}")
    A = w.array(); t = A[:, 0]; col = lambda n: A[:, C.index(n)]
    fl = (t >= t_lift) & (t <= ev["land"] + 20.0)
    vmin = float(np.min(col("v_pack")[fl])); imax = float(np.max(col("i_pack")[fl])); resets = list(w.esc_resets)
    E_wh = float(np.sum(col("v_pack")[fl] * col("i_pack")[fl]) * 0.010 / 3600.0)
    S.data["pack"] = dict(vmin=vmin, imax=imax, soc_end=float(w.pack.soc), esc_resets=resets, energy_flight_Wh=E_wh, bms_open=bool(not w.pack.closed))
    S.check("C3-10", vmin, vmin > 27.0 and w.pack.closed and resets == [0, 0], f"Vmin {vmin:.2f} V, Imax {imax:.1f} A, SoC end {w.pack.soc:.3f}, ESC resets {resets}, energy {E_wh:.2f} Wh")
    hv = win(t_h0, ev["tap"]); nc = col("n_ctrl")[hv]; rate = float((nc[-1] - nc[0]) / (t[hv][-1] - t[hv][0])); gap = w.fl.telemetry()[13]
    fa = col("fault_active"); flt = sorted(set(int(v) for v in fa if v)); S.data["control"] = dict(rate_hz=rate, max_gap_us=gap, fault_masks=flt)
    names = lambda m: [fw.FAULTS[i] for i in range(19) if m >> i & 1]
    S.check("C3-11", rate, abs(rate - 500.0) < 10.0 and gap < 4000 and not flt, f"rate {rate:.1f} Hz, max gap {gap} us, fault masks {[names(m) for m in flt]}")
    S.data["hover_rpm_vs_S3"] = dict(A=S.data["hover"]["rpmA"], B=S.data["hover"]["rpmB"], S3=(1744.2, 2045.4))
    S.check("C3-12", S.data["hover"]["rpmA"], abs(S.data["hover"]["rpmA"] / 1744.2 - 1) < 0.10 and abs(S.data["hover"]["rpmB"] / 2045.4 - 1) < 0.10, f"A {S.data['hover']['rpmA']:.0f} B {S.data['hover']['rpmB']:.0f} rpm")
    S.data["ring"] = [dict(n=len(l.transactions()), fail=sum(1 for x in l.transactions() if not x["ok"]), load=l.load(w.t_us), bad=l.tr[0].bad + l.tr[1].bad) for l in w.ring]
    S.data["can"] = [dict(frames=c.stats["frames"], load=c.load(w.t_us), bus_off=c.stats["bus_off"], overflow=c.stats["overflow"], lat_max=max(c.stats["lat"][0] + c.stats["lat"][1])) for c in w.can]
    S.data["events"] = w.events[:40]; S.data["script"] = ev; S.data["wall_s_per_sim_s"] = w.wall / (w.t_us * 1e-6); S.data["trace_hash"] = w.trace_hash()
    w.save(tag); S.write(); return S

def run_phase_cb(w, S, name, until, timeout, cb):
    t0 = w.t_us * 1e-6; ok = w.run(timeout, until=until, on_step=cb); dt = w.t_us * 1e-6 - t0
    msg = f"[{w.t_us*1e-6:7.2f}] phase {name}: {'ok' if ok else 'TIMEOUT'} after {dt:.2f} s, state {hz(w)}, wall {w.wall:.0f} s"; print(msg, flush=True); S.notes.append(msg)
    S.data.setdefault("marks", {})[name] = dict(t=w.t_us * 1e-6, ok=bool(ok), dt=dt, state=hz(w)); return ok, dt

if __name__ == "__main__":
    tag = os.environ.get("FWTAG", "p2")          # firmware build: "" = frozen snapshot, p2 = snapshot + patches/p2_range_flow_judged_in_height_control.diff (take-off from the ground needs it, see disagreement D4)
    main(tag="C3_cycle" + ("_" + tag if tag else ""), fw_tag=tag)
