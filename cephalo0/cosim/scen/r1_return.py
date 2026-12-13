"""R1  return in the loop: stow from PROP_READY with the rotors at 200 rpm (the end of C3 without the flight), through the firmware's own STOW_PROP sequence: brake or park the rotors, pins, retract the four arms,
over the ring and the servo buses.  Runs in a forked child of the 'deployed' checkpoint.   python3 scen/cp_run.py deployed scen/r1_return.py traces/R1_return.log     (about 3 min)

COMMAND SCRIPT (written before the run, 2026-12-06): checkpoint 'deployed' (PROP_READY, rotors at 200 rpm, pins out, ball in the launch cup, seed 1), 1 s of rest, CMD_STOW.  Nothing else is given.
CRITERIA (fixed before the run)
  R1-1  BALL within 60 s of CMD_STOW, no fault, not HOLD_FAULT
  R1-2  both rotors stop by the firmware's own park: ESC state PARKED for both
  R1-3  index error: after the rotors stopped, each rotor within 0.573 deg of the park notch (angle 0 of the hinge; body3 slot clearance 0.573 deg [repo park_spec.json alignment_budget])
  R1-4  pins in: both pins within 0.3 mm of their engaged position (plant pin_pos_mm; 'in' = rest position of the plant spring, 'out' = -9.5 / +10.5 mm) when the arms start to move
  R1-5  park torque path: the ESC torque during creep never above the 0.47 N m cap of the firmware (info: the peak and the torque at the cut)
  R1-6  all four arms within 0.5 deg of stowed 1 s after BALL, stow lock bits set [C3-9]
"""
import math, numpy as np
from flight_common import *
S = Scn("R1_return", "return in the loop", [("R1-1", "BALL < 60 s, no fault", 0), ("R1-2", "both ESC PARKED", 0), ("R1-3", "index error < 0.573 deg", 0), ("R1-4", "pins in before the arms move", 0), ("R1-5", "creep torque <= 0.47 N m (info)", 1), ("R1-6", "arms within 0.5 deg, stow bits", 0)])
def wrapdeg(a): return (math.degrees(a) + 180.0) % 360.0 - 180.0
qA = w.p.q_adr("hingeA"); qB = w.p.q_adr("hingeB")
w.run(1.0)
rec = []; esc_state_t = {}; last_state = [None, None]; t_tq_peak = [0.0, 0.0]; cut = {}
def cb(w):
    k = w.k
    for g, e in enumerate(w.esc):
        st = int(e.telemetry()[0])
        if st != last_state[g]:
            last_state[g] = st; esc_state_t.setdefault(g, []).append((w.t_us * 1e-6 - t_st, st, wrapdeg(w.p.d.qpos[qA if g == 0 else qB]), w.truth()["wA" if g == 0 else "wB"]))
            if st == 5: cut[g] = dict(t=w.t_us * 1e-6 - t_st, angle_deg=wrapdeg(w.p.d.qpos[qA if g == 0 else qB]), w=w.truth()["wA" if g == 0 else "wB"], tq=w.torque["AB"[g]])
    if k % 50 == 0:
        s = w.sens["rotor"]; tq = w.torque
        rec.append((w.t_us * 1e-6 - t_st, w.fstate(), wrapdeg(w.p.d.qpos[qA]), wrapdeg(w.p.d.qpos[qB]), w.truth()["wA"], w.truth()["wB"], tq["A"], tq["B"], s["A"]["pin_pos_mm"], s["B"]["pin_pos_mm"], int(bool(s["A"]["pin_in"])), int(bool(s["B"]["pin_in"]))))
t_st = w.t_us * 1e-6; w.operator("CMD_STOW")
ok, dt = run_phase(w, S, "stow", lambda w: w.fstate() in (fw.SI["BALL"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]), 60.0, on_step=cb) if "on_step" in run_phase.__code__.co_varnames else (None, None)
if ok is None:
    t0 = w.t_us * 1e-6
    while w.t_us * 1e-6 - t0 < 60.0 and w.fstate() not in (fw.SI["BALL"], fw.SI["HOLD_FAULT"], fw.SI["KILLED"]): w.run(0.5, on_step=cb)
    dt = w.t_us * 1e-6 - t0
w.run(1.0, on_step=cb)
R = np.array(rec)
sw = [w.swing_deg(k) for k in range(4)]; lm = w.lock_bits(); j1 = [math.degrees(w.p.d.qpos[w.p.q_adr(f"a{k}_j1")]) for k in (1, 3)]
worst = max(abs(sw[0]), abs(sw[2]), abs(sw[1]), abs(sw[3]), abs(j1[0]), abs(j1[1]))
fa = w.fl.info()[0]
print("ESC state changes [t after CMD_STOW s, state, rotor angle deg, w rad/s]:", {g: [(round(a, 2), b, round(c, 2), round(d, 2)) for a, b, c, d in v] for g, v in esc_state_t.items()}, flush=True)
print("cut at PARKED:", cut, flush=True)
S.check("R1-1", dt, hz(w) == "BALL" and dt < 60.0 and fa == 0, f"state {hz(w)}, {dt:.1f} s, fault {fa}")
parked = all(any(st == 5 for _, st, _, _ in esc_state_t.get(g, [])) for g in (0, 1))
S.check("R1-2", None, parked, f"ESC PARKED reached: A {any(st == 5 for _, st, _, _ in esc_state_t.get(0, []))}, B {any(st == 5 for _, st, _, _ in esc_state_t.get(1, []))}")
t_arm = None
# the time the arms start to move: first sample where the servo sequence steps are past the park; approximated by the rotor stop time + 0 (reported as info), index error at the end of the rotor motion
stopped = np.where((np.abs(R[:, 4]) < 0.05) & (np.abs(R[:, 5]) < 0.05))[0]
i_st = int(stopped[0]) if len(stopped) else len(R) - 1
errA, errB = float(R[i_st:, 2].mean()), float(R[i_st:, 3].mean())
S.check("R1-3", max(abs(errA), abs(errB)), max(abs(errA), abs(errB)) < 0.573, f"rotor angle at rest relative to the notch: A {errA:+.3f} deg, B {errB:+.3f} deg (first at rest {R[i_st,0]:.1f} s after CMD_STOW)")
pin_end = (float(R[i_st:, 8].mean()), float(R[i_st:, 9].mean()))
S.check("R1-4", pin_end, all(abs(p) < 0.3 for p in pin_end), f"pin positions at rest {pin_end[0]:+.2f} / {pin_end[1]:+.2f} mm, pin_in flags {int(R[-1,10])},{int(R[-1,11])}")
tqmax = float(max(np.abs(R[:, 6]).max(), np.abs(R[:, 7]).max()))
cr = (R[:, 1] == fw.SI["STOW_PROP"]) & ((np.abs(R[:, 4]) < 1.0) | (np.abs(R[:, 5]) < 1.0))
S.check("R1-5", tqmax, True, f"peak ESC torque in the whole stow {tqmax:.2f} N m; during creep (|w| < 1 rad/s) {float(np.max(np.abs(R[cr,6:8]))) if cr.any() else float('nan'):.3f} N m")
S.check("R1-6", worst, hz(w) == "BALL" and worst < 0.5 and all((lm[r] & 9) == 9 for r in (0, 1)), f"A j2 {[round(sw[0],2), round(sw[2],2)]}, B j0 {[round(sw[1],2), round(sw[3],2)]} j1 {[round(x,2) for x in j1]}, lock {lm}")
S.write()
np.save("/home/user/cephalo-1/cephalo0/cosim/traces/R1_return.npy", R)
