"""S7 F3 policies: one ESC loses all torque at hover and stays dead.  What can the flight firmware do within the detection time?   python3 s7_policy.py [a,b,c1,c2,c3,d] [A|B] [height]

Stage 5: ESC torque lost for 1 s at hover, controller left running (policy d): the vehicle fell from 1 m, the body spun to 70 rad/s, tilt 20 deg.
Setup: the hover state that the take-off of the study leaves (traces/<outdir>/snap_hover*.pkl), controller in the loop for 3 s, then the fault (esc_gain 0 on the failed ESC) and it stays.
Detection (firmware): the rotor speed is more than 10 % below its command (as the 0.2 s rule of controller_spec.md; here it triggers when the speed is below 0.9 command); the policy starts one CAN frame (2 ms) later.
Policies (only ESC modes of hw_interface.json: 0 coast, 1 speed with torque limit, 2 brake):
  a   cut both rotors (mode 0 on both): the vehicle falls on coasting rotors, no body torque.
  b   brake the healthy rotor (mode 2, speed to zero, torque limit 3.6 N m); the failed ESC stays dead.
  b2  brake the healthy rotor gently: torque limit 1.0 N m.
  c1  healthy rotor at a fixed torque of 1.0 N m (speed mode with a far speed command and torque limit 1.0).
  c2  healthy rotor at a fixed torque of 2.0 N m.
  c3  healthy rotor holds the torque of the failed one: 0 (= policy a except that the speed loop stays armed): coast of the healthy rotor with the stage alive.
  d   do nothing: the controller keeps commanding speeds (stage 5 behaviour).
  e   (not in the ESC command set: needs a torque mode) healthy rotor torque proportional to the body yaw rate, to hold the body yaw rate at zero: tau = -K r (limit 3.6 N m).
Measured: body yaw rate peak, tilt peak, belly height and speed at first ground contact, impact tilt, blade strike peak force, pin load peak after impact, bolt contact, drift.
"""
import sys, os, math, json, time
import numpy as np
import mujoco
from scen_common import *
import s4_hover as H
import aero_mj

POL = {"a": "cut both", "b": "brake healthy 3.6 N m", "b2": "brake healthy 1.0 N m", "c1": "healthy fixed 1.0 N m", "c2": "healthy fixed 2.0 N m", "c3": "healthy coast, loop armed", "d": "do nothing", "e": "healthy torque from body yaw rate (needs a torque mode)"}


def run(pol, g="A", z0=1.0, T=7.0, t_loss=3.0, seed=1, latency=0.002, tag=""):
    other = "B" if g == "A" else "A"
    p, R, ap = H.load_hover(f"F3pol_{pol}_{g}", seed=seed)
    R.extra["wz"] = lambda pp, s: float(s["truth"]["w_body"][2]); R.extra["wx"] = lambda pp, s: float(s["truth"]["w_body"][0]); R.extra["wy"] = lambda pp, s: float(s["truth"]["w_body"][1])
    R.advance(0.0)
    st = dict(t_fault=None, t_det=None, applied=False, t_hit=None, v_hit=None, tilt_hit=None, z_hit=None)
    t_base = p.t
    ap.cmd = dict(pos=(0.0, 0.0), z=z0, psi=0.0, land=False)       # hover height before the fault (first-flight height limit study)
    def tick(r):
        t = r.p.t - t_base
        if st["t_fault"] is None and t >= t_loss:
            st["t_fault"] = r.p.t; r.ev(f"FAULT: ESC {g} loses all torque")
            r.p._apply_commands(dict(faults=dict(esc_gain={g: 0.0})))
        c = ap.tick(r)                                    # the flight controller runs as before (it also writes r.esc_cmd)
        if st["t_fault"] is not None and st["t_det"] is None:
            w = abs(r.sens["rotor"][g]["omega"]); cmd = ap.out[0] if g == "A" else ap.out[1]
            if w < 0.9 * cmd: st["t_det"] = r.p.t; r.ev(f"detected: rotor {g} {w * 30 / math.pi:.0f} rpm, command {cmd * 30 / math.pi:.0f} rpm ({r.p.t - st['t_fault']:.3f} s after the fault)")
        if st["t_det"] is not None and r.p.t >= st["t_det"] + latency and pol != "d":
            if pol == "a": r.esc_cmd = {gg: dict(mode=0, omega_cmd=0.0, torque_limit=0.0, arm=True) for gg in "AB"}
            elif pol in ("b", "b2"): r.esc_cmd = {other: dict(mode=2, omega_cmd=0.0, torque_limit=3.6 if pol == "b" else 1.0, arm=True), g: dict(mode=0, omega_cmd=0.0, torque_limit=0.0, arm=True)}
            elif pol in ("c1", "c2"):
                tq = 1.0 if pol == "c1" else 2.0
                r.esc_cmd = {other: dict(mode=1, omega_cmd=300.0, torque_limit=tq, arm=True), g: dict(mode=0, omega_cmd=0.0, torque_limit=0.0, arm=True)}
            elif pol == "c3": r.esc_cmd = {other: dict(mode=1, omega_cmd=0.0, torque_limit=0.0, arm=True), g: dict(mode=0, omega_cmd=0.0, torque_limit=0.0, arm=True)}
            elif pol == "e":
                wz = float(r.sens["truth"]["w_body"][2]); spin = 1.0 if other == "A" else -1.0
                # body torque = -(tauA + tauB).  wz > 0 needs a negative body torque, i.e. a positive total motor torque: braking the rotor that turns -z (B) or driving the one that turns +z (A).
                tq = max(-3.6, min(3.6, 0.5 * wz)); r.p.esc_torque_override[other] = tq; r.p.esc_torque_override[g] = 0.0
                r.esc_cmd = {}
            if st["applied"] is False: st["applied"] = True; r.ev(f"policy {pol} applied: {POL[pol]}")
        if st["t_hit"] is None and st["t_fault"] is not None:
            hit = max(r.rec[f"a{k}_foot_F"][-1] for k in range(4)) > 0.5 or r.rec["z"][-1] < H.R_BALL + 0.002
            if hit: st["t_hit"] = r.p.t; st["z_hit"] = float(r.rec["z"][-1] - H.R_BALL); st["v_hit"] = float(-r.rec["vz"][-2]); st["tilt_hit"] = float(r.rec["tilt_deg"][-1])   # downward speed in the record BEFORE the one that shows the contact (10 ms earlier); stage 6 first version took the contact record itself: sign and size wrong
        return c
    R.advance(T, tick=tick, until=lambda r: st["t_hit"] is not None and r.p.t > st["t_hit"] + 2.0)
    t = R.arr("t"); tf = st["t_fault"]; m = t >= tf
    wz = R.arr("wz"); z = R.arr("z") - H.R_BALL; tilt = R.arr("tilt_deg")
    i_hit = np.searchsorted(t, st["t_hit"]) if st["t_hit"] else len(t) - 1
    vz = np.gradient(R.arr("z"), t)
    pin = {n: float(np.max(R.arr(n)[i_hit:])) for n in R.rec if n.startswith("a") and "_F" in n and "foot" not in n and "boltF" not in n}
    blade = float(max(np.max(R.arr(f"a{k}_foot_F")[i_hit:]) for k in range(4)))
    bolt = max([float(np.max(R.arr(n)[i_hit:])) for n in R.rec if "_boltF_" in n] or [0.0])
    res = dict(policy=pol, desc=POL[pol], failed=g, t_detect_s=(st["t_det"] - tf) if st["t_det"] else None, yaw_rate_peak_rad_s=float(np.max(np.abs(wz[m]))), yaw_rate_at_impact=float(wz[i_hit]), tilt_peak_deg=float(np.max(tilt[m])),
               tilt_at_impact_deg=st["tilt_hit"], fall_time_s=(st["t_hit"] - tf) if st["t_hit"] else None, impact_speed_m_s=st["v_hit"], z_start=float(z[np.searchsorted(t, tf)]),
               rpm_A_at_impact=float(abs(R.arr("wA")[i_hit]) * 30 / math.pi), rpm_B_at_impact=float(abs(R.arr("wB")[i_hit]) * 30 / math.pi), blade_strike_peak_N=blade, pin_peak_after_impact_N=max(pin.values()), bolt_contact_after_impact_N=bolt,
               drift_m=float(np.hypot(R.arr("x")[i_hit] - R.arr("x")[np.searchsorted(t, tf)], R.arr("y")[i_hit] - R.arr("y")[np.searchsorted(t, tf)])), end_tilt_deg=float(tilt[-1]), z_end=float(z[-1]), hit=bool(st["t_hit"]))
    R.check(f"F3pol {pol} (ESC {g}): detected within 0.2 s", res["t_detect_s"] is not None and res["t_detect_s"] < 0.2, f"{res['t_detect_s']}")
    R.check(f"F3pol {pol} (ESC {g}) outcome (information)", True, f"yaw rate peak {res['yaw_rate_peak_rad_s']:.1f} rad/s, tilt peak {res['tilt_peak_deg']:.1f} deg, fall {res['fall_time_s']} s, impact {res['impact_speed_m_s']} m/s at tilt {res['tilt_at_impact_deg']}, blade strike {blade:.0f} N, pin after impact {max(pin.values()):.0f} N, drift {res['drift_m']:.2f} m")
    R.save(f"S7_F3pol_{pol}_{g}{tag}")
    res["checks"] = R.checks; res["events"] = R.events
    return res


if __name__ == "__main__":
    pols = sys.argv[1].split(",") if len(sys.argv) > 1 else ["a", "b", "b2", "c1", "c2", "c3", "d", "e"]
    gs = sys.argv[2].split(",") if len(sys.argv) > 2 else ["A", "B"]
    z0 = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0                                 # hover height (m) when the fault happens; the snapshot is at 1.0 m
    seeds = [int(x) for x in sys.argv[4].split(",")] if len(sys.argv) > 4 else [1]
    lat = float(sys.argv[5]) if len(sys.argv) > 5 else 0.002                              # delay from detection to the policy (s); 0.2 = the dwell of the spec rule 4 on top of the detection
    FN = f"S7_policies{('_z%g' % z0) if z0 != 1.0 else ''}{('_lat%g' % lat) if lat != 0.002 else ''}.json"
    out = {}
    import scen_common as SC
    _fn = os.path.join(SC.OUT, FN.replace(".json", SC._TAG + ".json"))
    if os.path.exists(_fn): out = json.load(open(_fn))          # several calls (one per rotor) add to the same file
    for g in gs:
        for pol in pols:
            for sd in seeds:
                tg = (f"_z{z0:g}" if z0 != 1.0 else "") + (f"_s{sd}" if len(seeds) > 1 or sd != 1 else "")
                t0 = time.time(); print(f"== policy {pol} ESC {g} z0 {z0} seed {sd}", flush=True)
                out[f"{pol}_{g}{tg}"] = run(pol, g, z0=z0, seed=sd, t_loss=3.0 if z0 >= 1.0 else 5.0, tag=tg + (f"_lat{lat:g}" if lat != 0.002 else ""), latency=lat); print(f"   {time.time() - t0:.0f} s wall", flush=True)
                write_json(FN, out)
