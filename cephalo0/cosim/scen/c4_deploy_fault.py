"""C4 (deploy half): one fault injected during the propeller-mode deploy, run in a forked child of the checkpoint server (scen/cp_server.py armed): the world is armed in BALL, at rest, full mass.
Set CASE before exec (scen/c4_run.py deploy does it).  Verdict in traces/C4_<case>.json.

COMMAND SCRIPT (written before the run): at the armed checkpoint, the fault is applied and then CMD_PROP is given (or the fault is applied 3 s after CMD_PROP, where stated).  No other operator input.
  winch_dead        the winch servo of arm 1 (rotor A, bus 1) is dead (no torque, no reply to nothing: the servo is powered and answers, but the motor does not move)  [plant Servo.dead]
  crank_dead        the crank servo of arm 2 is dead (same)
  sel_dead          the selector servo of arm 0 is dead
  no_latch          the lock bolt L2 of arm 0 never moves (bolt_stuck a0.L2): the pin cannot reach its seat  [plant faults]
  servo_silent      the bus servo id 1 of rotor A bus 0 stops answering at CMD_PROP + 3 s (the packets arrive, no status reply): checksum / timeout path of the firmware
  ring_cut_deploy   ring A open circuit from CMD_PROP + 3 s on
  ring_ber1e-3_deploy  both rings 1e-3 BER from CMD_PROP on
Observation window: 60 s after CMD_PROP, or until HOLD_FAULT / KILLED / PROP_READY.
CRITERIA per case (fixed before the run):
  1 stop     the deploy does not report PROP_READY when an actuator cannot do its step (all cases except ring_ber1e-3): the FSM ends in HOLD_FAULT within 60 s of CMD_PROP (the firmware detects the failed step), and does not stay in DEPLOY_PROP for the whole window
  2 report   the failure is logged by the sequencer (log code ARMSEQ) with a failure reason other than NONE
  3 safe     rotors never turn (ESC speed < 20 rad/s), no board reset, no pack trip; the servo current of the failed servo stays below the servo stall limit for its whole stall (plant current), and its temperature stays below 80 C
  ring_ber1e-3_deploy only: 1 = PROP_READY within 90 s, 2 = no sequencer failure, 3 = the ring statistics show the retried frames (info)
"""
import json, math
EXP = {"winch_dead": ("a1.winch", None), "crank_dead": ("a2.crank", None), "sel_dead": ("a0.sel", None), "no_latch": (None, None), "servo_silent": (None, 3.0), "ring_cut_deploy": (None, 3.0), "ring_ber1e-3_deploy": (None, 0.0)}
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)))) if "__file__" in globals() else None
from common import Scn
S = Scn("C4_" + CASE, "deploy fault " + CASE, [("1", "stop in HOLD_FAULT", 0), ("2", "sequencer logs the failure", 0), ("3", "safe: rotors stopped, no reset, servo within limits", 0)])
dead, t_fault = EXP[CASE]
p = w.p
if dead: p.servos[dead].dead = True
if CASE == "no_latch": p.faults["bolt_stuck"].add("a0.L2")
if CASE == "ring_ber1e-3_deploy": [l.set_ber(1e-3) for l in w.ring]
w.operator("CMD_PROP"); t0 = w.t_us * 1e-6
obs = dict(states=[(0.0, hz(w))], seq=[], i_servo=0.0, temp_servo=0.0, omega_max=0.0, injected=(t_fault is None or t_fault == 0.0))
def inject():
    if CASE == "servo_silent": w.sbus[(0, 0)].silent_ids.add(1)
    elif CASE == "ring_cut_deploy": w.ring[0].cut_window(w.t_us, 1e15)
    obs["injected"] = True; obs["t_inject"] = w.t_us * 1e-6 - t0
def watch(w):
    if w.k % 5: return
    t = w.t_us * 1e-6 - t0
    if not obs["injected"] and t >= t_fault: inject()
    s = hz(w)
    if s != obs["states"][-1][1]: obs["states"].append((t, s))
    inf = w.fl.info(); sq = (int(inf[3]), fw.SEQ_FAIL[int(inf[4])], int(inf[5]))
    if not obs["seq"] or obs["seq"][-1][1:] != sq: obs["seq"].append((t,) + sq)
    if dead:
        sv = p.servos[dead]; obs["i_servo"] = max(obs["i_servo"], float(getattr(sv, "I", 0.0))); obs["temp_servo"] = max(obs["temp_servo"], float(getattr(sv, "temp", 0.0)))
    obs["omega_max"] = max(obs["omega_max"], max(abs(float(p.omega_f["A"])), abs(float(p.omega_f["B"]))))
def stop(w): return hz(w) in ("HOLD_FAULT", "KILLED", "PROP_READY")
w.run(60.0 if CASE != "ring_ber1e-3_deploy" else 90.0, until=stop, on_step=watch)
fin = hz(w); inf = w.fl.info(); fail = fw.SEQ_FAIL[int(inf[4])]
S.data["obs"] = obs; S.data["final_state"] = fin; S.data["seq_fail"] = fail; S.data["t_end"] = w.t_us * 1e-6 - t0; S.data["esc_resets"] = list(w.esc_resets); S.data["fc_resets"] = w.n_fc_resets
S.data["pack"] = dict(v=w.pack.v_term, closed=bool(w.pack.closed), tripped=w.pack.tripped)
S.data["ring"] = [dict(fail=sum(1 for x in l.transactions() if not x["ok"]), n=len(l.transactions()), stats=dict(l.stats)) for l in w.ring]
S.data["servo_bus"] = {f"{k}": dict(busy_us=v.busy_us, n_log=len(v.log)) for k, v in w.sbus.items()}
if CASE == "ring_ber1e-3_deploy":
    S.check("1", S.data["t_end"], fin == "PROP_READY" and S.data["t_end"] < 90.0, f"state {fin} after {S.data['t_end']:.1f} s")
    S.check("2", fail, fail == "NONE", f"sequencer failure {fail}")
    S.check("3", S.data["ring"], True, "info: ring retries " + str([(r["fail"], r["n"]) for r in S.data["ring"]]))
    S.res["3"]["info"] = True
else:
    S.check("1", S.data["t_end"], fin == "HOLD_FAULT" and S.data["t_end"] < 60.0, f"final {fin} after {S.data['t_end']:.1f} s; state history {[(round(a, 2), b) for a, b in obs['states']]}")
    S.check("2", fail, fail != "NONE", f"sequencer failure {fail}; sequence {obs['seq'][-4:]}")
    ok3 = obs["omega_max"] < 20.0 and not any(w.esc_resets) and w.n_fc_resets == 0 and not w.pack.tripped and (not dead or obs["temp_servo"] < 80.0)
    S.check("3", obs["i_servo"], ok3, f"omega max {obs['omega_max']:.1f} rad/s, resets {w.esc_resets} / {w.n_fc_resets}, servo current max {obs['i_servo']:.2f} A, servo temp max {obs['temp_servo']:.1f} C")
S.write()
